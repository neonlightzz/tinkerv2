// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 NeonLightzz
// Settings menu, channel scanner and on-screen texts for the whole-picture mode.
//
// The menu lies over the live picture. The video writer leaves the menu's rectangle out, so nothing
// flickers, and the menu is painted in small slices between captured lines, so the picture keeps running.

enum { STD_AUTO, STD_PAL, STD_NTSC };
static struct {
    volatile int wide;       // 0 = 4:3, 1 = 16:9 (full screen width)
    volatile int std;        // STD_*

    volatile int status;
} g_set = { 0, STD_AUTO, 1 };
static const char *g_cfg_path = NULL;
static int g_cfg_first = 0;              // no settings file yet
static int g_cfg_saved[7];

static void cfg_pack(int *v) {
    v[0] = g_chan_idx; v[1] = g_set.wide; v[2] = g_set.std; v[3] = g_color_mode;
    v[4] = g_freq_off; v[5] = g_set.status; v[6] = 0;
}

static void cfg_load(void) {
    FILE *f = g_cfg_path ? fopen(g_cfg_path, "r") : NULL;
    if (!f) { g_cfg_first = g_cfg_path != NULL; g_cfg_saved[0] = -1; return; }
    char k[24], v[24];
    while (fscanf(f, " %23[^= \n] = %23s", k, v) == 2) {
        int n = atoi(v);
        if (!strcmp(k, "channel")) {
            for (int i = 0; i < NUM_CHANNELS; i++)
                if (!strcmp(v, CHANNELS[i].name) && CHANNELS[i].freq_mhz <= RX_MAX_MHZ) g_chan_idx = i;
        } else if (!strcmp(k, "wide")) g_set.wide = n != 0;
        else if (!strcmp(k, "video")) g_set.std = n < 0 || n > 2 ? 0 : n;
        else if (!strcmp(k, "colour")) g_color_mode = n != 0;
        else if (!strcmp(k, "fine")) g_freq_off = n < -5 ? -5 : (n > 5 ? 5 : n);
        else if (!strcmp(k, "status")) g_set.status = n != 0;
    }
    fclose(f);
    cfg_pack(g_cfg_saved);
}

static void cfg_save(void) {             // only when something changed: this is flash storage
    int now[7];
    cfg_pack(now);
    if (!g_cfg_path || !memcmp(now, g_cfg_saved, sizeof(now))) return;
    char tmp[160];
    snprintf(tmp, sizeof(tmp), "%s.new", g_cfg_path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    int ok = fprintf(f, "channel=%s\nwide=%d\nvideo=%d\ncolour=%d\nfine=%d\nstatus=%d\n",
                     CHANNELS[g_chan_idx].name, g_set.wide, g_set.std, g_color_mode, g_freq_off, g_set.status) > 0;
    if (fclose(f) != 0) ok = 0;
    if (ok && rename(tmp, g_cfg_path) == 0) memcpy(g_cfg_saved, now, sizeof(now));
    else unlink(tmp);
}

// Written by the button thread, read by the main thread.
enum { SCR_NONE, SCR_MENU, SCR_SCAN };
enum { MI_BAND, MI_CHAN, MI_SCAN, MI_VIEW, MI_STD, MI_COLOR, MI_FINE, MI_STATUS, MI_EXIT, MI_N };
static volatile int g_scr = SCR_NONE, g_mi = MI_BAND;
static volatile int g_osd_ver = 1;
static char g_toast[40];
static volatile int64_t g_toast_until = 0;
static volatile int64_t g_back_until = 0;

static int64_t osd_us(void) { return (int64_t)(now_ms() * 1000.0); }
static void osd_touch(void) { __sync_fetch_and_add(&g_osd_ver, 1); }
static void toast(const char *s, int ms) {
    snprintf(g_toast, sizeof(g_toast), "%s", s);
    g_toast_until = osd_us() + ms * 1000LL;
    osd_touch();
}

typedef struct { int16_t level; uint8_t done, pct; int16_t off; } scan_ch_t;   // level in 1/10 dB, pct of slots with video sync, off = carrier offset in 1/100 MHz
static scan_ch_t g_sc[NUM_CHANNELS];
static volatile int g_sc_on = 0;
static int g_sc_order[NUM_CHANNELS], g_sc_n, g_sc_i, g_sc_phase, g_sc_sent;
static int64_t g_sc_t;
static volatile int g_sc_sel = 0, g_sc_back = 0;
static int g_sc_floor = 0;

static void scan_begin(void) {
    memset(g_sc, 0, sizeof(g_sc));
    g_sc_n = 0;
    for (int i = 0; i < NUM_CHANNELS; i++)
        if (CHANNELS[i].freq_mhz <= RX_MAX_MHZ) g_sc_order[g_sc_n++] = i;
    for (int i = 1; i < g_sc_n; i++)      // low to high frequency
        for (int j = i; j > 0 && CHANNELS[g_sc_order[j]].freq_mhz < CHANNELS[g_sc_order[j - 1]].freq_mhz; j--) {
            int t = g_sc_order[j]; g_sc_order[j] = g_sc_order[j - 1]; g_sc_order[j - 1] = t;
        }
    g_sc_back = g_chan_idx;
    g_sc_i = 0; g_sc_phase = 0;
    g_sc_sel = g_chan_idx;
    g_scr = SCR_SCAN;
    g_sc_on = 1;
    osd_touch();
}

// A VTX is received on several neighbouring channels. Take the one its carrier sits closest to.
static int scan_best(void) {
    int best = -1, top = 0;
    for (int i = 0; i < NUM_CHANNELS; i++) if (g_sc[i].done && g_sc[i].pct > top) top = g_sc[i].pct;
    if (top < 15) return -1;
    for (int i = 0; i < NUM_CHANNELS; i++) {
        if (!g_sc[i].done || g_sc[i].pct * 10 < top * 7) continue;
        int d = best < 0 ? -1 : abs(g_sc[i].off) - abs(g_sc[best].off);
        if (best < 0 || d < -30 || (d <= 30 && g_sc[i].pct > g_sc[best].pct)) best = i;
    }
    return best;
}

static void scan_finish(int cancelled) {
    int b = scan_best();
    g_sc_on = 0;
    if (cancelled || b < 0) {
        g_chan_idx = g_sc_back; g_sc_sel = g_sc_back;
        if (!cancelled) toast("NO ANALOG VIDEO FOUND", 4000);
    } else {
        char t[40];
        g_chan_idx = b; g_sc_sel = b;
        snprintf(t, sizeof(t), "FOUND %s %d MHZ", CHANNELS[b].name, CHANNELS[b].freq_mhz);
        toast(t, 4000);
    }
    g_retune_now = 1;
    if (cancelled) g_scr = SCR_MENU;
    osd_touch();
}

static void chan_step(int d) {
    int b = g_chan_idx / 8, c = g_chan_idx % 8;
    do c = (c + d + 8) % 8; while (CHANNELS[b * 8 + c].freq_mhz > RX_MAX_MHZ);
    g_chan_idx = b * 8 + c;
}
static void band_step(int d) {
    int b = (g_chan_idx / 8 + d + 6) % 6, c = g_chan_idx % 8;
    while (CHANNELS[b * 8 + c].freq_mhz > RX_MAX_MHZ) c--;
    g_chan_idx = b * 8 + c;
}
static void chan_toast(void) {
    char t[40];
    snprintf(t, sizeof(t), "%s  %d MHZ", CHANNELS[g_chan_idx].name, CHANNELS[g_chan_idx].freq_mhz);
    toast(t, 2500);
}

static void menu_change(int d, int enter) {
    switch (g_mi) {
    case MI_BAND:   band_step(d); break;
    case MI_CHAN:   chan_step(d); break;
    case MI_SCAN:   if (enter) scan_begin(); break;
    case MI_VIEW:   g_set.wide = !g_set.wide; break;
    case MI_STD:    g_set.std = (g_set.std + d + 3) % 3; break;
    case MI_COLOR:  g_color_mode = !g_color_mode; break;
    case MI_FINE:   g_freq_off += d; if (g_freq_off > 5) g_freq_off = 5; if (g_freq_off < -5) g_freq_off = -5; g_retune_now = 1; break;
    case MI_STATUS: g_set.status = !g_set.status; break;
    case MI_EXIT:   if (enter) g_quit = 1; break;
    }
}

static void osd_key(int code) {
    int up = code == KEY_GOGGLES_UP, dn = code == KEY_GOGGLES_DOWN, ok = code == KEY_GOGGLES_CENTER;
    int lf = code == KEY_GOGGLES_LEFT, rt = code == KEY_GOGGLES_RIGHT, bk = code == KEY_GOGGLES_BACK;
    if (!(up || dn || ok || lf || rt || bk)) return;
    if (g_scr == SCR_SCAN) {
        if (g_sc_on) { if (bk) g_sc_on = 2; return; }       // 2 = stop, handled by the main thread
        int b = g_sc_sel / 8, c = g_sc_sel % 8;
        if (up) b = (b + 5) % 6;
        if (dn) b = (b + 1) % 6;
        if (lf) c = (c + 7) % 8;
        if (rt) c = (c + 1) % 8;
        if (up || dn || lf || rt) {
            while (CHANNELS[b * 8 + c].freq_mhz > RX_MAX_MHZ) c = lf ? c - 1 : (rt ? 0 : c - 1);
            g_sc_sel = b * 8 + c;
            g_chan_idx = g_sc_sel;                           // the picture behind follows the cursor
        }
        if (ok) { g_scr = SCR_NONE; chan_toast(); cfg_save(); }
        if (bk) g_scr = SCR_MENU;
        osd_touch();
        return;
    }
    if (g_scr == SCR_MENU) {
        if (up) g_mi = (g_mi + MI_N - 1) % MI_N;
        else if (dn) g_mi = (g_mi + 1) % MI_N;
        else if (bk) { g_scr = SCR_NONE; cfg_save(); }
        else if (ok && g_mi != MI_SCAN && g_mi != MI_EXIT) { g_scr = SCR_NONE; cfg_save(); toast("SAVED", 1500); }
        else menu_change(lf ? -1 : 1, ok);
        osd_touch();
        return;
    }
    if (ok) { g_scr = SCR_MENU; osd_touch(); }
    else if (up || dn) { chan_step(up ? 1 : -1); chan_toast(); }
    else if (lf || rt) { band_step(rt ? 1 : -1); chan_toast(); }
    else if (bk) {
        int64_t t = osd_us();
        if (t < g_back_until) g_quit = 1;
        else { g_back_until = t + 3000000; toast("PRESS BACK AGAIN TO EXIT", 3000); }
    }
}

static const char *g_test_keys = NULL;   // -keys: button test without buttons. UDLRCB, '.' = wait 1 s
static void *test_key_thread(void *arg) {
    (void)arg;
    for (const char *p = g_test_keys; *p && !g_quit; p++) {
        int c = *p == 'U' ? KEY_GOGGLES_UP : *p == 'D' ? KEY_GOGGLES_DOWN : *p == 'L' ? KEY_GOGGLES_LEFT :
                *p == 'R' ? KEY_GOGGLES_RIGHT : *p == 'C' ? KEY_GOGGLES_CENTER : *p == 'B' ? KEY_GOGGLES_BACK : 0;
        if (c) osd_key(c);
        for (int i = 0; i < (c ? 4 : 10) && !g_quit; i++) usleep(100000);
    }
    return NULL;
}

// Positions are relative to the picture's left edge and multiples of 16, so the video writer can go round them.
typedef struct { int x, y, w, h; } rect_t;
#define PAN_X 64
#define PAN_Y 88
#define PAN_W 624
#define ROW_H 50
#define PAN_H (ROW_H * (MI_N + 1) + 24)
#define STR_X 32
#define STR_Y 24
#define STR_W 448
#define STR_H 40
#define C_BG   0xFF0C1016u
#define C_SEL  0xFF1C5A86u
#define C_HEAD 0xFF38D4FFu
#define C_TXT  0xFFE6E6E6u
#define C_DIM  0xFF8899AAu
#define C_OK   0xFF55FF88u
#define C_WARN 0xFFFFAA33u

static int g_vx0 = VIEW_X0, g_vw = VIEW_W;           // picture position and width now in use
static uint32_t *g_fb_a = NULL;                      // identifies the two screen buffers
static int g_buf_ver[2] = { -1, -1 }, g_buf_lay[2] = { -1, -1 };
static rect_t g_r_pan, g_r_str;                      // rectangles left out by the video writer (h = 0: none)
static int g_l_ver, g_l_scr, g_l_strip, g_l_lay;     // what the picture being drawn uses
static int g_osd_step = 0;
static volatile int g_osd_video = 0;                 // 0 none, 1 weak, 2 good
static char g_l_text[40];

static int osd_layout(void) { return g_set.wide | g_set.status << 1 | g_ntsc << 2; }

static void hud_static(uint32_t *fb) {               // everything outside the picture
    fill_rect(fb, 0, 0, g_vx0, FB_H, 0xFF0A0C10);
    fill_rect(fb, g_vx0 + g_vw, 0, FB_W - (g_vx0 + g_vw), FB_H, 0xFF0A0C10);
    if (g_vx0 < 170 || !g_set.status) return;
    int rx = g_vx0 + g_vw + 10;
    for (int y = 0; y < FB_H; y++) {
        fb[(size_t)y * FB_W + g_vx0 - 1] = 0xFF303844;
        fb[(size_t)y * FB_W + g_vx0 + g_vw] = 0xFF303844;
    }
    draw_text(fb, 14, 28, "TINKER V2", 2, C_HEAD);
    draw_text(fb, 14, 52, "ANALOG FPV", 2, C_DIM);
    draw_text(fb, rx, 28, "BUTTONS", 2, C_HEAD);
    draw_text(fb, rx, 76, "UP/DN CHANNEL", 2, 0xFFDDDDDD);
    draw_text(fb, rx, 108, "L/R   BAND", 2, 0xFFDDDDDD);
    draw_text(fb, rx, 140, "OK    MENU", 2, 0xFFDDDDDD);
    draw_text(fb, rx, 172, "BACK 2X EXIT", 2, 0xFFFF7766);
}

static void hud_dynamic(uint32_t *fb) {              // side texts, once a second
    if (g_vx0 < 170 || !g_set.status) return;
    char b[32];
    const channel_t *c = &CHANNELS[g_chan_idx];
    fill_rect(fb, 10, 104, 164, 30, 0xFF0A0C10);
    draw_text(fb, 14, 106, c->name, 4, 0xFFFFFFFF);
    snprintf(b, sizeof(b), "%d", c->freq_mhz);
    hud_line(fb, 14, 150, b, 0xFFFFFFFF);
    hud_line(fb, 14, 176, g_ntsc ? "MHZ NTSC" : "MHZ PAL", C_DIM);
    snprintf(b, sizeof(b), "FPS %2.0f", g_fps_disp);
    hud_line(fb, 14, 220, b, 0xFFFFFF55);
    int v = g_osd_video;
    hud_line(fb, 14, 250, v == 2 ? "VIDEO GOOD" : v == 1 ? "VIDEO WEAK" : "NO VIDEO", v == 2 ? C_OK : v == 1 ? C_WARN : 0xFFFF5555);
    snprintf(b, sizeof(b), "LEVEL %4.0f", g_last_rms);
    hud_line(fb, 14, 280, b, 0xFFCCCCCC);
}

// Called at the start of every picture: fixes position, size and texts for this one.
static int g_no_prev = 0;                            // pictures for which the previous one must not be copied from
static void osd_latch(disp_ctx_t *dc) {
    int64_t t = osd_us();
    static int64_t t_sec;
    int strip = 0;
    if (t < g_toast_until) strip = 1;
    else if (g_toast_until) { g_toast_until = 0; osd_touch(); }
    if (!strip && g_set.wide && g_set.status) {      // no side panels in 16:9: small text line instead
        strip = 2;
        if (t - t_sec > 1000000) { t_sec = t; osd_touch(); }
    }
    rect_t op = g_r_pan, os = g_r_str;
    int lay = osd_layout();
    g_l_ver = g_osd_ver; g_l_scr = g_scr; g_l_strip = strip;
    if (strip == 1) memcpy(g_l_text, g_toast, sizeof(g_l_text));
    else if (strip == 2)
        snprintf(g_l_text, sizeof(g_l_text), "%s %d %s %.0f FPS%s", CHANNELS[g_chan_idx].name, CHANNELS[g_chan_idx].freq_mhz,
                 g_ntsc ? "NTSC" : "PAL", g_fps_disp, g_osd_video == 0 ? " NO VIDEO" : g_osd_video == 1 ? " WEAK" : "");
    g_l_lay = lay;
    g_vx0 = (lay & 1) ? 0 : VIEW_X0;
    g_vw = (lay & 1) ? FB_W : VIEW_W;
    memset(&g_r_pan, 0, sizeof(g_r_pan)); memset(&g_r_str, 0, sizeof(g_r_str));
    if (g_l_scr) g_r_pan = (rect_t){ g_vx0 + PAN_X, PAN_Y, PAN_W, PAN_H };
    if (strip)   g_r_str = (rect_t){ g_vx0 + STR_X, STR_Y, STR_W, STR_H };
    if (memcmp(&op, &g_r_pan, sizeof(op)) || memcmp(&os, &g_r_str, sizeof(os))) g_no_prev = 2;
    int i = dc->fb != g_fb_a;
    if (g_buf_lay[i] != lay) {
        hud_static(dc->fb);
        g_buf_lay[i] = lay; g_buf_ver[i] = -1; g_no_prev = 2;
        g_t_hud_force = 2;
    }
    g_osd_step = 0;
}

static void menu_row(uint32_t *fb, int i, int y) {
    static const char *lab[MI_N] = { "BAND", "CHANNEL", "SCAN CHANNELS", "PICTURE", "VIDEO", "COLOUR", "FINE TUNE", "STATUS TEXT", "EXIT ANALOG FPV" };
    static const char *bn[6] = { "A", "B", "E", "F  FATSHARK", "R  RACEBAND", "L  LOWBAND" };
    int x = g_r_pan.x, sel = i == g_mi;
    char v[32] = "";
    const channel_t *c = &CHANNELS[g_chan_idx];
    switch (i) {
    case MI_BAND:   snprintf(v, sizeof(v), "%s", bn[g_chan_idx / 8]); break;
    case MI_CHAN:   snprintf(v, sizeof(v), "%d  %d MHZ", g_chan_idx % 8 + 1, c->freq_mhz); break;
    case MI_VIEW:   snprintf(v, sizeof(v), "%s", g_set.wide ? "16:9" : "4:3"); break;
    case MI_STD:    if (g_set.std == STD_AUTO) snprintf(v, sizeof(v), "AUTO  %s", g_ntsc ? "NTSC" : "PAL");
                    else snprintf(v, sizeof(v), "%s", g_set.std == STD_PAL ? "PAL" : "NTSC");
                    break;
    case MI_COLOR:  snprintf(v, sizeof(v), "%s", g_color_mode ? "ON" : "OFF"); break;
    case MI_FINE:   snprintf(v, sizeof(v), "%d MHZ", g_freq_off); break;
    case MI_STATUS: snprintf(v, sizeof(v), "%s", g_set.status ? "ON" : "OFF"); break;
    }
    fill_rect(fb, x, y, PAN_W, ROW_H, sel ? C_SEL : C_BG);
    draw_text(fb, x + 24, y + 15, lab[i], 3, sel ? 0xFFFFFFFF : C_TXT);
    draw_text(fb, x + 330, y + 15, v, 3, sel ? 0xFFFFFFFF : C_HEAD);
}

static void scan_row(uint32_t *fb, int b, int y) {
    static const char bn[7] = "ABEFRL";
    int x = g_r_pan.x;
    char t[4] = { bn[b], 0 };
    fill_rect(fb, x, y, PAN_W, 68, C_BG);
    draw_text(fb, x + 20, y + 22, t, 3, C_HEAD);
    for (int c = 0; c < 8; c++) {
        int i = b * 8 + c, cx = x + 56 + c * 68;
        const scan_ch_t *s = &g_sc[i];
        int cur = g_sc_on ? (g_sc_i < g_sc_n && g_sc_order[g_sc_i] == i) : g_sc_sel == i;
        fill_rect(fb, cx, y + 4, 62, 60, cur ? C_SEL : 0xFF1A212B);
        if (CHANNELS[i].freq_mhz > RX_MAX_MHZ) { draw_text(fb, cx + 25, y + 26, "-", 2, C_DIM); continue; }
        char n[8];
        snprintf(n, sizeof(n), "%d", c + 1);
        draw_text(fb, cx + 6, y + 10, n, 2, 0xFFFFFFFF);
        if (!s->done) continue;
        int h = (s->level - g_sc_floor) * 44 / 300;       // 30 dB over the noise = full bar
        if (h < 2) h = 2;
        if (h > 44) h = 44;
        fill_rect(fb, cx + 34, y + 58 - h, 20, h, s->pct >= 15 ? C_OK : C_DIM);
    }
}

// Paints one slice (~0.1 ms) of menu or text line; returns 1 when all of it is on the screen buffer.
static int osd_draw_slice(uint32_t *fb) {
    int i = fb != g_fb_a;
    if (g_buf_ver[i] == g_l_ver) return 1;
    int s = g_osd_step++;
    if (s == 0) {
        if (g_l_strip) {
            fill_rect(fb, g_r_str.x, g_r_str.y, STR_W, STR_H, C_BG);
            draw_text(fb, g_r_str.x + 10, g_r_str.y + 12, g_l_text, 2, 0xFFFFFFFF);
        }
        return 0;
    }
    int x = g_r_pan.x, y = g_r_pan.y;
    if (g_l_scr == SCR_MENU) {
        if (s == 1) {
            fill_rect(fb, x, y, PAN_W, ROW_H, 0xFF182430);
            draw_text(fb, x + 24, y + 15, "TINKER V2  ANALOG FPV", 3, C_HEAD);
            return 0;
        }
        if (s < 2 + MI_N) { menu_row(fb, s - 2, y + ROW_H * (s - 1)); return 0; }
        if (s == 2 + MI_N) {
            fill_rect(fb, x, y + ROW_H * (MI_N + 1), PAN_W, 24, 0xFF182430);
            draw_text(fb, x + 24, y + ROW_H * (MI_N + 1) + 5, "UP/DN SELECT   L/R CHANGE   OK SAVE", 2, C_DIM);
            return 0;
        }
    } else if (g_l_scr == SCR_SCAN) {
        if (s == 1) {
            char t[40];
            if (g_sc_on) snprintf(t, sizeof(t), "SCANNING  %d/%d", g_sc_i + 1 > g_sc_n ? g_sc_n : g_sc_i + 1, g_sc_n);
            else snprintf(t, sizeof(t), "%s  %d MHZ", CHANNELS[g_sc_sel].name, CHANNELS[g_sc_sel].freq_mhz);
            fill_rect(fb, x, y, PAN_W, ROW_H, 0xFF182430);
            draw_text(fb, x + 24, y + 15, t, 3, C_HEAD);
            return 0;
        }
        if (s < 8) { scan_row(fb, s - 2, y + ROW_H + (s - 2) * 68); return 0; }
        if (s == 8) {
            int y0 = y + ROW_H + 6 * 68;
            fill_rect(fb, x, y0, PAN_W, PAN_Y + PAN_H - y0, 0xFF182430);
            draw_text(fb, x + 24, y0 + 12, g_sc_on ? "GREEN: VIDEO FOUND     BACK: STOP" : "GREEN: VIDEO FOUND     OK: WATCH     BACK: MENU", 2, C_DIM);
            return 0;
        }
    }
    g_buf_ver[i] = g_l_ver;
    return 1;
}
