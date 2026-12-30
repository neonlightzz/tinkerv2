// SPDX-License-Identifier: GPL-3.0-only
// Copyright (c) 2026 NeonLightzz
// Fast mode (-F): follow the DMA ring on its 1 ms grid, PLL-lock to PAL lines, copy and decode only
// the wanted odd frame lines (field 1 -> even rows, field 2 -> odd rows), push the LCD in V-blanking.
#include "fast_int.h"

#define FW_N       1060       // 976-line + 96 samples of history + render tail
#define FW_PRE     96         // samples copied before the predicted line start
#define FW_IN      (FW_N + 1)
#define L_NOM_Q16  64424509LL                  // 983.04 samples/line in Q16
#define SC_INC32   1239729657u                 // PAL subcarrier phase per sample
#define SC_INC32_NTSC 1000913455u              // NTSC subcarrier phase per sample
#define BAM_135    24576
#define FRAME_LINES 625
#define DOOMED_US  110

// PAL and NTSC differ in line period, frame length, where the active window sits and
// whether there is a V-axis switch. All of it is data, so one loop serves both.
typedef struct {
    const char *name;
    int frame_lines;
    double line_samples;
    int v_a, v_b, v_span;            // frame lines carrying the two field V-syncs
    int f1_a, f1_b, f1_row0;         // field 1 active lines, row = fl - f1_row0
    int f2_a, f2_b, f2_row0;         // field 2 active lines
    int pair_a, pair_b, pair_c, pair_d;
    int img_h;                       // visible rows after bob interleave
    int ntsc;
} geo_t;

// PAL: 625 lines, 64 us = 983.04 samples. NTSC: 525 lines, 63.5556 us = 976.2133 samples at 15.36 MSPS.
// The default NTSC window starts at line 42, because the display push can overrun the first lines. -native uses all 240.
static const geo_t GEO_PAL  = { "PAL",  625, 983.04, 3, 313, 310, 25, 311, 25, 339, 625, 338, 23, 337, 24, 336, 288, 0 };
static const geo_t GEO_NTSC = { "NTSC", 525, 976.213333333333, 3, 263, 260, 42, 261, 43, 304, 523, 304, 0, 0, 0, 0, 220, 1 };
static const geo_t GEO_NTSC_NATIVE = { "NTSC", 525, 976.213333333333, 3, 263, 260,
                                       22, 261, 22, 285, 524, 285, 0, 0, 0, 0, 240, 1 };

static inline int64_t now_us64(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

// DMA shadow ring (-shadow, 10 MHz path only): the DMAC copies each finished 1 ms slot into cached memory, so a line
// costs ~5 us instead of 29-57 us. Four slots: one can fill while another is decoded.
#define SH_SLOTS       4
#define SH_SPLIT       0x6000u   // 24 KB: bytes guaranteed written at the 0x6000 marker
#define SH_DMAC_BASE   0xF040C000UL
#define SH_RING_PHYS   0xFAD76780UL
#define SH_CH          2
#define SH_CB          (0x100u + SH_CH * 0x100u)
#define SH_R_CHEN      0x018
#define SH_R_CFGL      0x020
#define SH_R_CFGH      0x024
#define SH_R_LLP       0x028
#define SH_R_INTSTATUS 0x088
#define SH_R_INTCLEAR  0x098
#define SH_R_INTSIG    0x090
#define SH_R_INTENA    0x080

static struct {
    int on;
    const uint8_t *ring;
    int sub;                     // bytes per 1 ms subframe
    uint8_t *base;
    uint32_t base_phys;
    uint8_t *lli;
    uint32_t lli_phys;
    int memfd;
    volatile uint32_t *reg;
    int active;
    int active_r;
    int64_t a_active;
    int phase;                    // 0 idle, 1 first half in flight, 2 final in flight
    int split;                    // this slot is being filled as two halves
    int want1, want_full, pending2;
    int64_t a1, af;
    int r1, rf;
    int64_t t1, tf, t_lat;
    long lat_n, two, full;
    double lat_sum;
    int64_t ready[SH_SLOTS];     // logical subframe index held by each slot
    int64_t rmax;
    long starts, dones, errs, busy;
    long ver_ok, ver_bad, fallback, hits, direct;
} g_sh;

static inline uint32_t sh_rd(uint32_t off) { return g_sh.reg[off / 4]; }
static inline void sh_wr(uint32_t off, uint32_t v) { g_sh.reg[off / 4] = v; }
static inline void sh_put64(uint8_t *p, int off, uint32_t lo) {
    *(uint32_t *)(p + off) = lo;
    *(uint32_t *)(p + off + 4) = 0;
}

static void sh_build(uint32_t src, uint32_t dst, uint32_t bytes) {
    int n = (int)(bytes / 4096);
    uint8_t *l = g_sh.lli;
    for (int i = 0; i < n; i++) {
        uint8_t *e = l + i * 64;
        memset(e, 0, 64);
        sh_put64(e, 0x00, src + (uint32_t)i * 4096);
        sh_put64(e, 0x08, dst + (uint32_t)i * 4096);
        *(uint32_t *)(e + 0x10) = 4096 / 4 - 1;
        *(uint32_t *)(e + 0x20) = (1u << 18) | (1u << 14) | (2u << 11) | (2u << 8);
        uint32_t next = (i == n - 1) ? 0 : (g_sh.lli_phys + (uint32_t)(i + 1) * 64);
        sh_put64(e, 0x18, next);
        *(uint32_t *)(e + 0x24) = (1u << 31) | ((i == n - 1) ? (1u << 30) : 0u);
    }
    __sync_synchronize();
}

static void sh_stop(void) {
    uint32_t c = sh_rd(SH_R_CHEN);
    for (int i = 0; i < 20 && (c & (1u << SH_CH)); i++) {
        sh_wr(SH_R_CHEN, (c & ~(1u << SH_CH)) | (1u << (SH_CH + 8)));
        usleep(50);
        c = sh_rd(SH_R_CHEN);
    }
    sh_wr(SH_CB + SH_R_INTCLEAR, 0xFFFFFFFFu);
    sh_wr(SH_CB + SH_R_INTENA, 0);
    sh_wr(SH_CB + SH_R_INTSIG, 0);
}

static void sh_abort(void) {
    if (g_sh.active) { sh_stop(); g_sh.active = 0; }
    g_sh.phase = 0;
    g_sh.want1 = g_sh.want_full = g_sh.pending2 = 0;
    for (int i = 0; i < SH_SLOTS; i++) g_sh.ready[i] = -1;
    g_sh.rmax = -1;
}

static void sh_program(uint32_t src, uint32_t dst, uint32_t bytes, int64_t a, int r,
                       int phase, int first, int64_t t_lat) {
    int slot = (int)(a & (SH_SLOTS - 1));
    if (first) g_sh.ready[slot] = -1;   // never let a lagging reader see a refill
    sh_build(src, dst, bytes);
    // dir=1 both cleans and invalidates. Sync only the LLI range; on the first
    // transfer of a slot also invalidate that slot (not the whole shadow).
    uint32_t loff = g_sh.lli_phys - g_sh.base_phys;
    uint32_t lsz = (uint32_t)((bytes / 4096) * 64);
    if (g_shadow_sync_ext) {
        g_shadow_sync_ext(g_shadow_sync_mem, 1, loff, lsz);
        if (first)
            g_shadow_sync_ext(g_shadow_sync_mem, 1,
                              (uint32_t)slot * (uint32_t)g_sh.sub, (uint32_t)g_sh.sub);
    } else if (g_shadow_sync) g_shadow_sync(g_shadow_sync_mem, 1);
    else syscall(0xf0002, g_sh.lli, g_sh.lli + lsz, 0);
    sh_stop();
    sh_wr(SH_CB + SH_R_CFGL, 0x3 | (0x3 << 2));
    sh_wr(SH_CB + SH_R_CFGH, 0);
    sh_wr(SH_CB + SH_R_LLP, g_sh.lli_phys);
    sh_wr(SH_CB + SH_R_LLP + 4, 0);
    __sync_synchronize();
    uint32_t c = sh_rd(SH_R_CHEN);
    sh_wr(SH_R_CHEN, c | (1u << SH_CH) | (1u << (SH_CH + 8)));
    g_sh.active = 1;
    g_sh.active_r = r;
    g_sh.a_active = a;
    g_sh.phase = phase;
    g_sh.t_lat = t_lat;
    g_sh.split = (phase == 1) || (phase == 2 && bytes != (uint32_t)g_sh.sub);
    g_sh.starts++;
}

// Called when a slot's 0x6000 marker is seen: the first 24 KB are now written.
static void sh_request_half1(int64_t a, int r, int64_t t_lat) {
    if (!g_sh.on || !g_sh_split) return;
    g_sh.want1 = 1;
    g_sh.a1 = a;
    g_sh.r1 = r;
    g_sh.t1 = t_lat;
}

// Called when the slot is complete. If the first half is in hand, queue half 2;
// otherwise fall back to a full-slot copy (still correct, just not faster).
static void sh_complete(int64_t a, int r, int64_t t_lat) {
    if (!g_sh.on) return;
    if (g_sh.phase == 1 && g_sh.a_active == a && g_sh.active_r == r) {
        g_sh.pending2 = 1;
        return;
    }
    if (g_sh.phase == 2 && g_sh.active) { g_sh.busy++; return; }
    g_sh.want1 = 0;
    g_sh.want_full = 1;
    g_sh.af = a;
    g_sh.rf = r;
    g_sh.tf = t_lat;
}

static void sh_poll(void) {
    if (!g_sh.on) return;
    if (!g_sh.active) {
        // Older queued work first: finish the previous slot (full or half 2),
        // then start the newer slot's first half. One transfer at a time.
        if (g_sh.want_full) {
            int64_t a = g_sh.af; int r = g_sh.rf;
            g_sh.want_full = 0;
            sh_program(SH_RING_PHYS + (uint32_t)r * (uint32_t)g_sh.sub,
                       g_sh.base_phys + (uint32_t)(a & (SH_SLOTS - 1)) * (uint32_t)g_sh.sub,
                       (uint32_t)g_sh.sub, a, r, 2, 1, g_sh.tf);
        } else if (g_sh.pending2) {
            int64_t a = g_sh.a_active; int r = g_sh.active_r;
            g_sh.pending2 = 0;
            sh_program(SH_RING_PHYS + (uint32_t)r * (uint32_t)g_sh.sub + SH_SPLIT,
                       g_sh.base_phys + (uint32_t)(a & (SH_SLOTS - 1)) * (uint32_t)g_sh.sub + SH_SPLIT,
                       (uint32_t)g_sh.sub - SH_SPLIT, a, r, 2, 0, g_sh.t_lat);
        } else if (g_sh.want1) {
            int64_t a = g_sh.a1; int r = g_sh.r1;
            g_sh.want1 = 0;
            sh_program(SH_RING_PHYS + (uint32_t)r * (uint32_t)g_sh.sub,
                       g_sh.base_phys + (uint32_t)(a & (SH_SLOTS - 1)) * (uint32_t)g_sh.sub,
                       SH_SPLIT, a, r, 1, 1, g_sh.t1);
        }
        return;
    }
    uint32_t st = sh_rd(SH_CB + SH_R_INTSTATUS);
    int done = 0, err = 0;
    if (st & 2u) done = 1;
    else if (st & ~3u) err = 1;
    else if (!(sh_rd(SH_R_CHEN) & (1u << SH_CH))) done = 1;
    if (!done && !err) return;
    sh_wr(SH_CB + SH_R_INTCLEAR, 0xFFFFFFFFu);
    sh_stop();
    if (err) {
        g_sh.errs++;
        g_sh.active = 0;
        g_sh.phase = 0;
        g_sh.pending2 = 0;
        g_sh.want_full = 0;
        return;
    }
    if (g_sh.phase == 1) {
        g_sh.active = 0;   // first half done; half 2 (if complete) starts next poll
        return;
    }
    int64_t a = g_sh.a_active;
    int slot = (int)(a & (SH_SLOTS - 1));
    uint8_t *dst = g_sh.base + (size_t)slot * (size_t)g_sh.sub;
    g_sh.ready[slot] = a;
    if (a > g_sh.rmax) g_sh.rmax = a;
    g_sh.dones++;
    if (g_sh.split) g_sh.two++; else g_sh.full++;
    if (g_sh.lat_n < 1000000) {
        g_sh.lat_sum += (double)(now_us64() - g_sh.t_lat);
        g_sh.lat_n++;
    }
    // The source ring slot stays intact for ~2 ms after the copy starts.
    // Spot-check the first ~200 copies: cached shadow must equal the ring.
    if (g_sh.dones < 200 && g_sh.ring) {
        const uint8_t *rs = g_sh.ring + (size_t)g_sh.active_r * (size_t)g_sh.sub;
        int ok = 1;
        for (int k = 0; k < 512; k += 8)
            if (dst[k] != rs[k]) { ok = 0; break; }
        if (ok) g_sh.ver_ok++; else g_sh.ver_bad++;
    }
    g_sh.active = 0;
    g_sh.phase = 0;
}

static void shadow_init(const uint8_t *ring_virt, int sub, uint8_t *base,
                        uint32_t base_phys) {
    memset(&g_sh, 0, sizeof(g_sh));
    g_sh.ring = ring_virt;
    g_sh.sub = sub;
    g_sh.base = base;
    g_sh.base_phys = base_phys;
    g_sh.lli = base + (size_t)SH_SLOTS * (size_t)sub;
    g_sh.lli_phys = base_phys + (uint32_t)SH_SLOTS * (uint32_t)sub;
    for (int i = 0; i < SH_SLOTS; i++) g_sh.ready[i] = -1;
    g_sh.rmax = -1;
    g_sh.memfd = open("/dev/mem", O_RDWR | O_SYNC);
    if (g_sh.memfd < 0) { perror("shadow: /dev/mem"); return; }
    g_sh.reg = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED,
                    g_sh.memfd, SH_DMAC_BASE);
    if (g_sh.reg == MAP_FAILED) { perror("shadow: mmap dmac"); g_sh.reg = NULL; return; }
    sh_stop();
    // Mechanism self-test: DMAC a known pattern between two shadow slots.
    {
        uint8_t *s2 = base + 2 * sub, *s3 = base + 3 * sub;
        for (int i = 0; i < sub; i++) s2[i] = (uint8_t)(i * 13 + i / 7);
        memset(s3, 0, sub);
        sh_build(base_phys + 2 * (uint32_t)sub, base_phys + 3 * (uint32_t)sub, (uint32_t)sub);
        if (g_shadow_sync) g_shadow_sync(g_shadow_sync_mem, 1);
        sh_wr(SH_CB + SH_R_CFGL, 0x3 | (0x3 << 2));
        sh_wr(SH_CB + SH_R_CFGH, 0);
        sh_wr(SH_CB + SH_R_LLP, g_sh.lli_phys);
        sh_wr(SH_CB + SH_R_LLP + 4, 0);
        __sync_synchronize();
        uint32_t c = sh_rd(SH_R_CHEN);
        sh_wr(SH_R_CHEN, c | (1u << SH_CH) | (1u << (SH_CH + 8)));
        int done = 0, bad = 0;
        for (int t = 0; t < 100; t++) {
            usleep(200);
            uint32_t st = sh_rd(SH_CB + SH_R_INTSTATUS);
            if (st & 2u) { done = 1; break; }
            if (st & ~3u) { bad = 1; break; }
            if (!(sh_rd(SH_R_CHEN) & (1u << SH_CH))) { done = 1; break; }
        }
        sh_wr(SH_CB + SH_R_INTCLEAR, 0xFFFFFFFFu);
        sh_stop();
        if (g_shadow_sync) g_shadow_sync(g_shadow_sync_mem, 2);
        int match = 1;
        for (int i = 0; i < sub; i++) if (s3[i] != s2[i]) { match = 0; break; }
        printf("SHADOW selftest dma=%s verify=%s\n", bad ? "ERR" : (done ? "OK" : "HANG"),
               match ? "OK" : "FAIL");
        // Prove decoding straight from the cached slot gives identical FM.
        {
            const int fn = 1040;
            static int16_t fa[1200], fb[1200];
            static uint8_t tmpb[12000];
            size_t bytes = (size_t)fn * (sub == SUB_SIZE_10 ? 4u : 8u);
            memcpy(tmpb, s3, bytes + 256);
            if (sub == SUB_SIZE_10) {
                fi_fm_1x((const int16_t *)s3, fa, fn);
                fi_fm_1x((const int16_t *)tmpb, fb, fn);
            } else {
                fi_fm_2x((const int16_t *)s3, fa, fn);
                fi_fm_2x((const int16_t *)tmpb, fb, fn);
            }
            printf("SHADOW fm direct=%s\n", memcmp(fa, fb, (size_t)fn * 2) == 0 ? "OK" : "FAIL");
        }
    }
    g_sh.on = 1;
    printf("SHADOW dma ch%d on: sub=%d lli_phys=0x%08x compver=%08x\n",
           SH_CH, sub, g_sh.lli_phys, sh_rd(0x008));
    fflush(stdout);
}

// The DMA writes 1 ms slots on a fixed grid, but pauses ~3 ms every ~20 ms and resumes at slot 0.
// Slot starts are stamped on that grid, a = round((t - t_ref) / 1 ms), so sample indices survive pauses.
// The start marker is a word 0x6000 bytes in: slot 0's first 0x5A00 bytes are also rewritten when idle.
#define TRK_MARK_OFF 0x6000u

typedef struct {
    int64_t a;
    int64_t t;
    uint32_t mark, first, last0;
    int complete;
    int inv_done;
} slot_t;

typedef struct {
    const uint8_t *ring;
    const volatile uint32_t *r32;
    int bps;
    uint32_t sub_bytes;
    int delta_us;
    size_t mark_w[3], first_w[3], last_w[3];
    slot_t sl[3];
    int64_t t_ref;
    int have_ref;
    int64_t t_last_poll, t_last_start;
    int64_t a_cmax;
    long starts, ambiguous, partial, jumps, offgrid;
    int64_t pend_ts;
    int ph3;                 // (slot number - ring slot) mod 3, fixed while the DMA is gapless; -1 unknown
    long recovered;
} trk_t;

static void trk_reset(trk_t *t) {
    t->delta_us = (int)((uint64_t)TRK_MARK_OFF * 1000u / t->sub_bytes);
    for (int i = 0; i < 3; i++) {
        t->mark_w[i] = SUB_START_W[i] + TRK_MARK_OFF / 4;
        t->first_w[i] = SUB_START_W[i];
        t->last_w[i] = SUB_END_W[i];
        t->sl[i].a = -1;
        t->sl[i].complete = 0;
        t->sl[i].inv_done = 0;
        t->sl[i].mark = t->r32[t->mark_w[i]];
    }
    t->have_ref = 0;
    t->pend_ts = 0;
    t->ph3 = -1;
    t->a_cmax = -1;
    t->t_last_poll = now_us64();
    t->t_last_start = t->t_last_poll;
    if (g_sh.on) {
        g_sh.rmax = -1;
        for (int i = 0; i < SH_SLOTS; i++) g_sh.ready[i] = -1;
    }
}

static inline int trk_find(const trk_t *t, int64_t a) {
    for (int r = 0; r < 3; r++)
        if (t->sl[r].complete && t->sl[r].a == a) return r;
    return -1;
}

static int g_where;                       // what the main thread was doing (late-poll statistics)
static long g_lp_n[8]; static int64_t g_lp_max[8], g_lp_sum[8];
static void trk_poll(trk_t *t) {
    dtcm_gapless_poke();
    sh_poll();
    int64_t now = now_us64();
    int64_t lo = t->t_last_poll - t->delta_us - 160, hi = now - t->delta_us + 160;
    int64_t gap = now - t->t_last_poll;
    if (gap > 250) { g_lp_n[g_where]++; g_lp_sum[g_where] += gap; if (gap > g_lp_max[g_where]) g_lp_max[g_where] = gap; }
    g_where = 0;
    t->t_last_poll = now;
    for (int r = 0; r < 3; r++) {
        uint32_t v = t->r32[t->mark_w[r]];
        slot_t *s = &t->sl[r];
        if (v != s->mark) {
            s->mark = v;
            s->first = t->r32[t->first_w[r]];
            s->last0 = t->r32[t->last_w[r]];
            s->complete = 0;
            s->inv_done = 0;
            s->a = -1;
            t->starts++;
            t->t_last_start = now;
            g_last_cycle_tick = (uint32_t)(now / 1000);
            if (!t->have_ref) {
                if (gap < 300) {
                    t->t_ref = now - t->delta_us - 1000000;
                    t->have_ref = 1;
                } else {
                    continue;
                }
            }
            int64_t a = -1;
            if (gap < 300) {
                int64_t ts = now - t->delta_us;
                int64_t kk = (ts - t->t_ref + 500) / 1000;
                int64_t err = ts - (t->t_ref + kk * 1000);
                if (err > 200 || err < -200) {
                    // A single off-grid start is a spurious write; a second one on the same new grid is a real jump.
                    int64_t dp = t->pend_ts ? (ts - t->pend_ts) % 1000 : 999;
                    if (dp < 0) dp += 1000;
                    if (t->pend_ts && ts - t->pend_ts >= 800 && ts - t->pend_ts < 20000 && (dp <= 200 || dp >= 800)) {
                        t->t_ref += err;
                        t->jumps++;
                        if (g_sh.on) sh_abort();
                        t->pend_ts = 0;
                        for (int q = 0; q < 3; q++) if (q != r) { t->sl[q].a = -1; t->sl[q].complete = 0; t->sl[q].inv_done = 0; }
                        t->a_cmax = -1;
                        kk = (ts - t->t_ref + 500) / 1000;
                    } else {
                        if (!t->pend_ts || ts - t->pend_ts >= 800) t->pend_ts = ts;
                        t->offgrid++;
                        continue;
                    }
                } else {
                    t->pend_ts = 0;
                }
                a = kk;
            } else {
                int64_t k0 = (lo - t->t_ref + 999) / 1000, k1 = (hi - t->t_ref) / 1000;
                if (k0 == k1) a = k0;
                else if (k1 > k0) {
                    int64_t prev = t->sl[(r + 2) % 3].a;
                    if (prev >= k0 - 1 && prev + 1 <= k1 && prev + 1 >= k0) a = prev + 1;
                }
            }
            if (gap >= 300 && t->ph3 >= 0 && g_gl_state == 1) {
                // Gapless DMA: after a late poll the slot number still follows from the ring position.
                int64_t k = (hi - t->t_ref) / 1000;
                while ((k - r - t->ph3) % 3 != 0) k--;
                if (k != a) t->recovered++;
                a = k;
            } else if (a >= 0 && gap < 300) {
                t->ph3 = (int)(((a - r) % 3 + 3) % 3);
            }
            if (a < 0) { t->ambiguous++; continue; }
            s->a = a;
            s->t = t->t_ref + a * 1000;
            if (gap < 300) {
                int64_t err = (now - t->delta_us) - s->t;
                t->t_ref += err / 16;
            }
            // The 0x6000 marker means the first 24 KB of this slot are written:
            // start the first half now so the shadow is ready earlier.
            if (g_sh.on) sh_request_half1(s->a, r, s->t + 400);
        } else if (!s->complete && s->a >= 0 && now >= s->t + 1030) {
            // A start seen late has read the new last word already; then the next slot's start proves completion.
            if (t->r32[t->last_w[r]] != s->last0 || t->sl[(r + 1) % 3].a == s->a + 1 ||
                (g_gl_state == 1 && t->ph3 >= 0 && now >= s->t + 1200)) {
                s->complete = 1;
                if (s->a > t->a_cmax) t->a_cmax = s->a;
                if (g_sh.on) sh_complete(s->a, r, s->t + 400);
                if (g_kmod_fd >= 0) {
                    ioctl(g_kmod_fd, KMOD_IOC_INV(t->sub_bytes), g_kmod_off + (uint32_t)r * t->sub_bytes);
                    s->inv_done = 1;
                    g_kmod_inv_cnt++;
                }
                if (g_dtcm_aad0) {
                    const uint32_t *sq = g_kmod_ring
                        ? (const uint32_t *)(g_kmod_ring + (uint32_t)r * t->sub_bytes)
                        : (const uint32_t *)(t->ring + (uint32_t)r * t->sub_bytes);
                    dtcm_gapless_on_slot(sq, now);
                }
            } else if (now > s->t + 1500) {
                s->a = -1;
                t->partial++;
            }
        }
    }
    dtcm_gapless_poke();
}

// the first word is rewritten the instant a slot restarts
static inline int trk_intact(const trk_t *t, int r) {
    if (r < 0) return 1;   // shadow copy: data is stable, no ring-overwrite race
    return t->r32[t->first_w[r]] == t->sl[r].first && t->r32[t->mark_w[r]] == t->sl[r].mark;
}

// No PLD here: it is ignored on this Device mapping (measured).
static inline void trk_prefetch_unused(const trk_t *t, int64_t s, int n) {
    int64_t a0 = s / DECIM_SAMPLES, a1 = (s + n - 1) / DECIM_SAMPLES;
    int q0 = trk_find(t, a0);
    if (q0 < 0) return;
    if (a1 != a0 && trk_find(t, a1) < 0) return;
    const uint8_t *p = t->ring + (uint32_t)q0 * t->sub_bytes +
                       (uint32_t)(s - a0 * DECIM_SAMPLES) * (uint32_t)t->bps;
    uint32_t bytes = (uint32_t)n * (uint32_t)t->bps;
    for (uint32_t i = 0; i < bytes; i += 64) {
        __asm__ volatile("pld [%0]" ::"r"(p + i));
    }
}

// Three words per slot are markers, not I/Q. Replace that sample with its neighbour, or it can break a sync.
static const int g_marker_repair = 0;
static void fix_slot_markers(uint8_t *dst, uint32_t first_byte, uint32_t bytes) {
    if (!g_marker_repair) return;
    const uint32_t off[3] = { 0u, SH_SPLIT, (uint32_t)g_sub - 4u };
    for (int i = 0; i < 3; i++) {
        uint32_t m = off[i];
        if (m < first_byte || m + 4 > first_byte + bytes) continue;
        uint32_t d = m - first_byte;
        if (d >= 4) memcpy(dst + d, dst + d - 4, 4);
        else if (bytes >= 8) memcpy(dst + d, dst + d + 4, 4);
    }
}

static inline int window_has_marker(uint32_t off, uint32_t bytes) {
    if (!g_marker_repair) return 0;
    const uint32_t m[3] = { 0u, SH_SPLIT, (uint32_t)g_sub - 4u };
    for (int i = 0; i < 3; i++)
        if (m[i] + 4 > off && m[i] < off + bytes) return 1;
    return 0;
}

static const int16_t *trk_copy(const trk_t *t, int64_t s, int n, uint8_t *dst, int *r0, int *r1) {
    int64_t a0 = s / DECIM_SAMPLES, a1 = (s + n - 1) / DECIM_SAMPLES;
    const uint8_t *base;
    int q0, q1, use_sh = 0;
    if (g_sh.on) {
        int i0 = (int)(a0 & (SH_SLOTS - 1)), i1 = (int)(a1 & (SH_SLOTS - 1));
        if (g_sh.ready[i0] == a0 && g_sh.ready[i1] == a1) {
            base = g_sh.base;
            q0 = i0;
            q1 = i1;
            *r0 = *r1 = -1;
            use_sh = 1;
            g_sh.hits++;
        } else {
            g_sh.fallback++;   // slot still filling: fall back to the live ring
        }
    }
    if (!use_sh) {
        q0 = trk_find(t, a0);
        q1 = (a1 == a0) ? q0 : trk_find(t, a1);
        *r0 = q0;
        *r1 = q1;
        if (q0 < 0 || q1 < 0) return NULL;
        if (g_kmod_ring && t->sl[q0].inv_done && t->sl[q1].inv_done) {
            base = g_kmod_ring;
            use_sh = 2;
        } else {
            base = t->ring;
        }
    }
    uint32_t off = (uint32_t)(s - a0 * DECIM_SAMPLES) * (uint32_t)t->bps;
    uint32_t b0 = (uint32_t)q0 * t->sub_bytes + off;
    uint32_t nb = (uint32_t)n * (uint32_t)t->bps;
    uint32_t al = b0 & ~63u, lead = b0 - al;
    uint32_t slot_al = al - (uint32_t)q0 * t->sub_bytes;  // marker offsets are slot-local
    if ((g_sim_ring && !use_sh) || use_sh == 2) {
        // -sim data is cached: memcpy has the right cost, the vldm loop is for /dev/mem.
        if (a1 == a0) {
            uint32_t bytes = (lead + nb + 63u) & ~63u;
            memcpy(dst, base + al, bytes);
            fix_slot_markers(dst, slot_al, lead + nb);
        } else {
            uint32_t part1 = (uint32_t)(q0 + 1) * t->sub_bytes - al;
            memcpy(dst, base + al, part1);
            fix_slot_markers(dst, slot_al, part1);
            uint32_t rest = lead + nb - part1;
            memcpy(dst + part1, base + (uint32_t)q1 * t->sub_bytes, (rest + 63u) & ~63u);
            fix_slot_markers(dst + part1, 0, rest);
        }
        return (const int16_t *)(dst + lead);
    }
    if (a1 == a0) {
        vldm_copy(dst, base + al, (lead + nb + 63u) & ~63u);
        fix_slot_markers(dst, slot_al, lead + nb);
    } else {
        uint32_t part1 = (uint32_t)(q0 + 1) * t->sub_bytes - al;
        vldm_copy(dst, base + al, part1);
        fix_slot_markers(dst, slot_al, part1);
        uint32_t rest = lead + nb - part1;
        vldm_copy(dst + part1, base + (uint32_t)q1 * t->sub_bytes, (rest + 63u) & ~63u);
        fix_slot_markers(dst + part1, 0, rest);
    }
    return (const int16_t *)(dst + lead);
}

// -sim data is cached like the shadow: decode in place.
static const int g_sim_direct_enable = 0;   // benchmark toggle; copy path is race-safe
static int g_sim_ds_slot = -1;
static uint32_t g_sim_ds_a = 0, g_sim_ds_b = 0;
static int sim_direct_ok(void) {
    if (g_sim_ds_slot < 0) return 1;
    const volatile uint32_t *r = (const volatile uint32_t *)g_sim_ring;
    int ok = r[SUB_START_W[g_sim_ds_slot]] == g_sim_ds_a &&
             r[SUB_START_W[g_sim_ds_slot] + 0x6000u / 4] == g_sim_ds_b;
    g_sim_ds_slot = -1;
    return ok;
}

// Decode straight from the shadow when the window lies inside one slot. The FM kernels over-read ~64 bytes.
static const int16_t *trk_direct(const trk_t *t, int64_t s, int n, int *r0, int *r1) {
    int64_t a0 = s / DECIM_SAMPLES, a1 = (s + n - 1) / DECIM_SAMPLES;
    if (a1 != a0) return NULL;
    uint32_t off = (uint32_t)(s - a0 * DECIM_SAMPLES) * (uint32_t)t->bps;
    uint32_t need = (uint32_t)n * (uint32_t)t->bps + 128u;
    if (g_sh.on) {
        int i0 = (int)(a0 & (SH_SLOTS - 1));
        if (g_sh.ready[i0] != a0) return NULL;
        if (off + need > (uint32_t)g_sh.sub) return NULL;
        if (window_has_marker(off, need)) return NULL;
        g_sh.direct++;
        *r0 = *r1 = -1;
        return (const int16_t *)(g_sh.base + (size_t)i0 * (size_t)g_sh.sub + off);
    }
    if (g_kmod_ring) {
        int q0 = trk_find(t, a0);
        if (q0 < 0 || !t->sl[q0].inv_done) return NULL;
        if (off + need > t->sub_bytes) return NULL;
        if (window_has_marker(off, need)) return NULL;
        *r0 = q0;
        *r1 = q0;
        g_kmod_direct++;
        return (const int16_t *)(g_kmod_ring + (size_t)q0 * (size_t)t->sub_bytes + off);
    }
    if (g_sim_ring && g_sim_direct_enable) {
        int i0 = (int)(a0 % 3);
        if (off + need > (uint32_t)g_sub) return NULL;
        if (window_has_marker(off, need)) return NULL;
        const volatile uint32_t *r = (const volatile uint32_t *)g_sim_ring;
        g_sim_ds_slot = i0;
        g_sim_ds_a = r[SUB_START_W[i0]];
        g_sim_ds_b = r[SUB_START_W[i0] + 0x6000u / 4];
        *r0 = *r1 = -1;
        return (const int16_t *)(g_sim_ring + (size_t)i0 * (size_t)g_sub + off);
    }
    return NULL;
}

static int16_t g_fy0[IMG_H_MAX], g_fyn[IMG_H_MAX];

static void fast_disp_init(void) {
    memset(g_fyn, 0, sizeof(g_fyn));
    int vh = g_small_win ? 405 : VIEW_H;
    int vy0 = g_small_win ? 202 : 0;
    for (int fy = vh - 1; fy >= 0; fy--) {
        int sy = (fy * g_img_h) / vh;
        g_fy0[sy] = (int16_t)(vy0 + fy);
        g_fyn[sy]++;
    }
}

// PLDW 128 B ahead: the framebuffer is cached and every store miss waits for a DRAM read;
// prefetching for write overlaps those reads (~50 -> ~32 us per bob row).
static inline void row_store_pf(uint32_t *d, const uint32_t *s, int nw, int pf_bytes) {
    const uint8_t *pd = (const uint8_t *)d;
    int i = 0;
    for (; i + 16 <= nw; i += 16) {
        __builtin_prefetch(pd + i * 4 + pf_bytes, 1, 0);
        uint32x4_t a = vld1q_u32(s + i), b = vld1q_u32(s + i + 4), c = vld1q_u32(s + i + 8), e = vld1q_u32(s + i + 12);
        vst1q_u32(d + i, a); vst1q_u32(d + i + 4, b); vst1q_u32(d + i + 8, c); vst1q_u32(d + i + 12, e);
    }
    for (; i < nw; i++) d[i] = s[i];
}

// r1 = r0 + 1 in bob view: a field line covers its own row and the one below.
static uint8_t g_yrow[VIEW_W] __attribute__((aligned(16)));
static uint8_t g_yblend[VIEW_W] __attribute__((aligned(16)));
static uint8_t g_uvrow[VIEW_W] __attribute__((aligned(16)));
static uint8_t g_ycache[IMG_H_MAX][VIEW_W] __attribute__((aligned(16)));

// yuv_out packs [Y,U,V,0]. Interpolate 540 -> 1080.
static void build_nv12_rows(const uint32_t *src) {
    const uint8_t *s = (const uint8_t *)src;
    if (g_small_win) {
        int i = 0;
        for (; i + 8 <= IMG_W; i += 8) {
            uint8x8x4_t c = vld4_u8(s + i * 4);
            vst1_u8(g_yrow + i, c.val[0]);
        }
        for (; i < IMG_W; i++) g_yrow[i] = s[4 * i];
        // NV12 4:2:0 UV pairs: average adjacent pixels (270 pairs = 540 bytes)
        for (int p = 0; p < IMG_W; p += 2) {
            uint8_t u = (uint8_t)(((int)s[4 * p + 1] + (int)s[4 * (p + 1) + 1] + 1) >> 1);
            uint8_t v = (uint8_t)(((int)s[4 * p + 2] + (int)s[4 * (p + 1) + 2] + 1) >> 1);
            if (g_nv21) { g_uvrow[p] = v; g_uvrow[p + 1] = u; }
            else        { g_uvrow[p] = u; g_uvrow[p + 1] = v; }
        }
        return;
    }
    int i = 0;
    for (; i + 8 < IMG_W; i += 8) {
        uint8x8x4_t c = vld4_u8(s + i * 4);
        uint8x8x4_t cn = vld4_u8(s + (i + 1) * 4);
        uint8x8_t ymid = vrhadd_u8(c.val[0], cn.val[0]);
        uint8x8x2_t yy = vzip_u8(c.val[0], ymid);
        vst1q_u8(g_yrow + i * 2, vcombine_u8(yy.val[0], yy.val[1]));
        uint8x8x2_t uv;
        if (g_nv21) { uv.val[0] = c.val[2]; uv.val[1] = c.val[1]; }
        else        { uv.val[0] = c.val[1]; uv.val[1] = c.val[2]; }
        vst2_u8(g_uvrow + i * 2, uv);
    }
    for (; i < IMG_W; i++) {
        uint8_t y0 = s[4 * i];
        uint8_t y1 = (i + 1 < IMG_W) ? s[4 * (i + 1)] : y0;
        g_yrow[2 * i] = y0;
        g_yrow[2 * i + 1] = (uint8_t)(((int)y0 + (int)y1 + 1) >> 1);
        if (g_nv21) {
            g_uvrow[2 * i] = s[4 * i + 2];
            g_uvrow[2 * i + 1] = s[4 * i + 1];
        } else {
            g_uvrow[2 * i] = s[4 * i + 1];
            g_uvrow[2 * i + 1] = s[4 * i + 2];
        }
    }
}

static inline void blend_u8_row(uint8_t *dst, const uint8_t *a, const uint8_t *b, int n) {
    int i = 0;
    for (; i + 16 <= n; i += 16) {
        vst1q_u8(dst + i, vrhaddq_u8(vld1q_u8(a + i), vld1q_u8(b + i)));
    }
    for (; i < n; i++) dst[i] = (uint8_t)(((int)a[i] + (int)b[i] + 1) >> 1);
}

static void fast_blit_src_nv12(disp_ctx_t *dc, const uint32_t *src, int r0, int r1) {
    if (r1 >= g_img_h) r1 = g_img_h - 1;
    build_nv12_rows(src);
    int vx0 = g_small_win ? 450 : VIEW_X0;
    int vw  = g_small_win ? IMG_W : VIEW_W;
    if (g_prog288 && r0 >= 0 && r0 < IMG_H_MAX) {
        memcpy(g_ycache[r0], g_yrow, (size_t)vw);
    }
    int y0 = g_fy0[r0], y1 = g_fy0[r1] + g_fyn[r1];
    uint8_t *yp = dc->yuv + (size_t)y0 * FB_W + vx0;
    uint8_t *uvp = dc->yuv + (size_t)FB_W * FB_H +
                   (size_t)((y0 + 1) >> 1) * FB_W + vx0;
    int do_vblend = g_prog288 && (r0 == r1) && (y1 - y0 >= 2) && (r0 > 0) && g_row_valid[r0 - 1];
    if (do_vblend) blend_u8_row(g_yblend, g_ycache[r0 - 1], g_yrow, vw);
    for (int y = y0; y < y1; y++) {
        memcpy(yp, (do_vblend && y == y0) ? g_yblend : g_yrow, (size_t)vw);
        yp += FB_W;
        if ((y & 1) == 0) {
            memcpy(uvp, g_uvrow, (size_t)vw);
            uvp += FB_W;
        }
    }
}

static inline void expand_rgba_bilinear(uint32_t *dst, const uint32_t *src) {
    int sx = 0;
    for (; sx + 4 < IMG_W; sx += 4) {
        uint32x4_t p = vld1q_u32(src + sx);
        uint32x4_t pn = vld1q_u32(src + sx + 1);
        uint32x4_t mid = vreinterpretq_u32_u8(vrhaddq_u8(vreinterpretq_u8_u32(p), vreinterpretq_u8_u32(pn)));
        uint32x4x2_t z = vzipq_u32(p, mid);
        vst1q_u32(dst + sx * 2, z.val[0]);
        vst1q_u32(dst + sx * 2 + 4, z.val[1]);
    }
    uint32_t tail_n[4] = {
        src[IMG_W - 3], src[IMG_W - 2], src[IMG_W - 1], src[IMG_W - 1]
    };
    uint32x4_t p = vld1q_u32(src + sx);
    uint32x4_t pn = vld1q_u32(tail_n);
    uint32x4_t mid = vreinterpretq_u32_u8(vrhaddq_u8(vreinterpretq_u8_u32(p), vreinterpretq_u8_u32(pn)));
    uint32x4x2_t z = vzipq_u32(p, mid);
    vst1q_u32(dst + sx * 2, z.val[0]);
    vst1q_u32(dst + sx * 2 + 4, z.val[1]);
}

static int g_view_bob = 1;
static uint32_t g_vblend_row[IMG_W] __attribute__((aligned(16)));
static uint32_t g_exp_buf[2][VIEW_W] __attribute__((aligned(16)));
static uint32_t g_exp_blend[VIEW_W] __attribute__((aligned(16)));
static int g_exp_cur = 0;
static int g_exp_prev_row = -10;

static inline void avg_exp_fast(uint32_t *d, const uint32_t *a, const uint32_t *b) {
    uint8_t *dp = (uint8_t *)d;
    const uint8_t *ap = (const uint8_t *)a, *bp = (const uint8_t *)b;
    for (int i = 0; i < VIEW_W * 4; i += 16)
        vst1q_u8(dp + i, vrhaddq_u8(vld1q_u8(ap + i), vld1q_u8(bp + i)));
}

static void fast_blit_src_rgba(disp_ctx_t *dc, const uint32_t *src, int r0, int r1) {
    if (r1 >= g_img_h) r1 = g_img_h - 1;
    int y0 = g_fy0[r0], y1 = g_fy0[r1] + g_fyn[r1];
    if (g_small_win) {
        for (int y = y0; y < y1; y++)
            row_store_pf(dc->fb + y * FB_W + 450, src, IMG_W, 128);
        return;
    }
    uint32_t *cur_exp = g_exp_buf[g_exp_cur];
    uint32_t *prev_exp = g_exp_buf[g_exp_cur ^ 1];
    expand_rgba_bilinear(cur_exp, src);
    int y_mid = y0;
    if (g_view_bob && r1 > r0 && r0 >= 2 && g_exp_prev_row == r0 - 2 && (y1 - y0 >= 4)) {
        /* Vertical blend between the previous and the current row. */
        avg_exp_fast(g_exp_blend, prev_exp, cur_exp);
        y_mid = y0 + ((y1 - y0) >> 1);
        for (int y = y0; y < y_mid; y++)
            row_store_pf(dc->fb + y * FB_W + VIEW_X0, g_exp_blend, VIEW_W, 128);
    }
    for (int y = y_mid; y < y1; y++)
        row_store_pf(dc->fb + y * FB_W + VIEW_X0, cur_exp, VIEW_W, 128);
    g_exp_prev_row = r0;
    g_exp_cur ^= 1;
}

static void fast_blit_src(disp_ctx_t *dc, const uint32_t *src, int r0, int r1) {
    if (g_yuv_out) fast_blit_src_nv12(dc, src, r0, r1);
    else fast_blit_src_rgba(dc, src, r0, r1);
}

static inline void fast_blit_row(disp_ctx_t *dc, int row) {
    fast_blit_src(dc, g_img[row], row, g_view_bob ? row + 1 : row);
}

// Rows of the finished field that were not decoded: average r-2/r+2 of this field, or
// (weave view) take r-1/r+1 from the previous field.
static int32_t g_row_fid[IMG_H_MAX];
static uint32_t g_fillrow[IMG_W] __attribute__((aligned(16)));
static long g_fill_avg = 0, g_fill_prev = 0, g_fill_none = 0;
// Rows decoded per third: shows whether one part of the picture is always missed.
static int g_push_fid = 0;
static int g_cov_top = 0, g_cov_mid = 0, g_cov_bot = 0, g_cov_maxage = 0;

static void avg_rows(uint32_t *d, const uint32_t *a, const uint32_t *b) {
    for (int x = 0; x < IMG_W; x += 4) {
        uint8x16_t va = vreinterpretq_u8_u32(vld1q_u32(a + x));
        uint8x16_t vb = vreinterpretq_u8_u32(vld1q_u32(b + x));
        vst1q_u32(d + x, vreinterpretq_u32_u8(vrhaddq_u8(va, vb)));
    }
}

static uint32_t g_sbuf[IMG_H][IMG_W] __attribute__((aligned(64)));
static uint32_t g_clean[IMG_H][IMG_W] __attribute__((aligned(64)));
static uint16_t g_sv_r0[VIEW_H], g_sv_r1[VIEW_H];
static uint8_t  g_sv_q[VIEW_H];
static long     g_steady_frames = 0, g_steady_glitches = 0, g_steady_snow = 0, g_steady_syncbad = 0;
static int64_t  g_steady_us_sum = 0, g_steady_us_max = 0;
static int      g_steady_hf_s = 8;

static inline int row_hf_score(const uint32_t *p) {
    int sum = 0;
    for (int x = 16; x < IMG_W - 20; x += 16) {
        int g0 = (int)((p[x] >> 8) & 255);
        int g1 = (int)((p[x + 4] >> 8) & 255);
        int d = g1 - g0;
        sum += d < 0 ? -d : d;
    }
    return sum >> 5;
}

static void flush_fb_l2(const uint32_t *fb, trk_t *tk) {
    // Evict dirty bottom-of-screen dc->fb cache lines from Cortex-A7 L1+L2 (~512 KB) to DDR
    // by streaming reads over the top 768 KB (already in DDR) before disp_push.
    volatile uint32_t sink = 0;
    const uint32_t *p = fb;
    for (int b = 0; b < 3; b++) {
        uint32_t acc = 0;
        for (int i = 0; i < 65536; i += 16) acc += p[i];
        sink ^= acc;
        p += 65536;
        if (tk) trk_poll(tk);
    }
    (void)sink;
}

static void steady_init(int img_h) {
    if (img_h > IMG_H) img_h = IMG_H;
    for (int y = 0; y < VIEW_H; y++) {
        float sy = ((float)y + 0.5f) * (float)img_h / (float)VIEW_H - 0.5f;
        if (sy < 0.0f) sy = 0.0f;
        if (sy > (float)(img_h - 1)) sy = (float)(img_h - 1);
        int r0 = (int)sy;
        int r1 = (r0 + 1 < img_h) ? (r0 + 1) : (img_h - 1);
        int q = (int)((sy - (float)r0) * 4.0f + 0.5f);
        if (q >= 4) { r0 = r1; q = 0; }
        g_sv_r0[y] = (uint16_t)r0;
        g_sv_r1[y] = (uint16_t)r1;
        g_sv_q[y] = (uint8_t)q;
    }
}

static inline void pal_1h_chroma_bgra(uint32_t *dst, const uint32_t *cur, const uint32_t *prev) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *c = (const uint8_t *)cur;
    const uint8_t *p = (const uint8_t *)prev;
    const uint8x8_t a8 = vdup_n_u8(255);
    int i = 0;
    for (; i + 8 <= IMG_W; i += 8) {
        uint8x8x4_t vc = vld4_u8(c + i * 4);
        uint8x8x4_t vp = vld4_u8(p + i * 4);
        uint8x8_t yc = vhadd_u8(vc.val[1], vhadd_u8(vc.val[0], vc.val[2]));
        uint8x8_t yp = vhadd_u8(vp.val[1], vhadd_u8(vp.val[0], vp.val[2]));
        int16x8_t dy = vshrq_n_s16(vreinterpretq_s16_u16(vsubl_u8(yc, yp)), 1);
        uint8x8x4_t out;
        for (int ch = 0; ch < 3; ch++) {
            uint8x8_t avg = vrhadd_u8(vc.val[ch], vp.val[ch]);
            int16x8_t v = vaddq_s16(vreinterpretq_s16_u16(vmovl_u8(avg)), dy);
            out.val[ch] = vqmovun_s16(v);
        }
        out.val[3] = a8;
        vst4_u8(d + i * 4, out);
    }
    for (; i < IMG_W; i++) dst[i] = cur[i];
}

static inline void blend_rows_w256(uint32_t *dst, const uint32_t *a, const uint32_t *b, int w1) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *pa = (const uint8_t *)a;
    const uint8_t *pb = (const uint8_t *)b;
    uint8x8_t vw0 = vdup_n_u8((uint8_t)(256 - w1));
    uint8x8_t vw1 = vdup_n_u8((uint8_t)w1);
    int n = IMG_W * 4;
    for (int i = 0; i + 8 <= n; i += 8) {
        uint16x8_t acc = vmull_u8(vld1_u8(pa + i), vw0);
        acc = vmlal_u8(acc, vld1_u8(pb + i), vw1);
        vst1_u8(d + i, vqrshrn_n_u16(acc, 8));
    }
}

static inline void blend_rows_q4(uint32_t *dst, const uint32_t *a, const uint32_t *b, int q) {
    if (q == 2) {
        avg_rows(dst, a, b);
        return;
    }
    for (int x = 0; x < IMG_W; x += 4) {
        uint8x16_t va = vreinterpretq_u8_u32(vld1q_u32(a + x));
        uint8x16_t vb = vreinterpretq_u8_u32(vld1q_u32(b + x));
        uint8x16_t mid = vrhaddq_u8(va, vb);
        uint8x16_t out = (q == 1) ? vrhaddq_u8(va, mid) : vrhaddq_u8(vb, mid);
        vst1q_u32(dst + x, vreinterpretq_u32_u8(out));
    }
}

static void steady_render_frame(disp_ctx_t *dc, trk_t *tk, int32_t fid) {
    int64_t t0 = now_us64();
    int h = g_img_h > IMG_H ? IMG_H : g_img_h;
    static uint8_t fresh[IMG_H];
    static int rm_r[IMG_H], rm_g[IMG_H], rm_b[IMG_H];
    static const uint32_t *row_ptr[IMG_H];
    for (int r = 0; r < h; r++) {
        row_ptr[r] = g_clean[r];
        fresh[r] = (g_row_fid[r] == fid) ? 1 : 0;
        const uint32_t *p = g_clean[r];
        int sr = 0, sg = 0, sb = 0;
        for (int x = 16; x < IMG_W - 16; x += 16) {
            uint32_t px = p[x];
            sb += (int)(px & 255);
            sg += (int)((px >> 8) & 255);
            sr += (int)((px >> 16) & 255);
        }
        rm_r[r] = sr >> 5;
        rm_g[r] = sg >> 5;
        rm_b[r] = sb >> 5;
    }
    // 3-channel RGB 1-row and 2-row streak killer (catches chroma bursts like B=255 and luma jumps
    // across BOTH fresh and stale hole rows without blurring real edges where neighbors differ).
    for (int r = 2; r < h - 2; r++) {
        int d1r = abs(rm_r[r] - ((rm_r[r - 1] + rm_r[r + 1]) >> 1));
        int d1g = abs(rm_g[r] - ((rm_g[r - 1] + rm_g[r + 1]) >> 1));
        int d1b = abs(rm_b[r] - ((rm_b[r - 1] + rm_b[r + 1]) >> 1));
        int d1 = d1r > d1g ? d1r : d1g; if (d1b > d1) d1 = d1b;
        int n1r = abs(rm_r[r - 1] - rm_r[r + 1]);
        int n1g = abs(rm_g[r - 1] - rm_g[r + 1]);
        int n1b = abs(rm_b[r - 1] - rm_b[r + 1]);
        int n1 = n1r > n1g ? n1r : n1g; if (n1b > n1) n1 = n1b;

        int d2r = abs(rm_r[r] - ((rm_r[r - 2] + rm_r[r + 2]) >> 1));
        int d2g = abs(rm_g[r] - ((rm_g[r - 2] + rm_g[r + 2]) >> 1));
        int d2b = abs(rm_b[r] - ((rm_b[r - 2] + rm_b[r + 2]) >> 1));
        int d2 = d2r > d2g ? d2r : d2g; if (d2b > d2) d2 = d2b;
        int n2r = abs(rm_r[r - 2] - rm_r[r + 2]);
        int n2g = abs(rm_g[r - 2] - rm_g[r + 2]);
        int n2b = abs(rm_b[r - 2] - rm_b[r + 2]);
        int n2 = n2r > n2g ? n2r : n2g; if (n2b > n2) n2 = n2b;

        if ((d1 > 28 && n1 < 22) || (d2 > 34 && n2 < 24)) {
            if (d1 > 28 && n1 < 22) {
                avg_rows(g_clean[r], g_clean[r - 1], g_clean[r + 1]);
            } else {
                avg_rows(g_clean[r], g_clean[r - 2], g_clean[r + 2]);
            }
            fresh[r] = 0;
            g_steady_glitches++;
        }
    }
    trk_poll(tk);

    int r = 0;
    while (r < h) {
        if (fresh[r]) { r++; continue; }
        int a = r;
        while (r < h && !fresh[r]) r++;
        int b = r - 1;
        int len = b - a + 1;
        if (a > 0 && b + 1 < h) {
            if (len <= 6) {
                for (int k = 0; k < len; k++) {
                    int w1 = ((k + 1) * 256) / (len + 1);
                    blend_rows_w256(g_sbuf[a + k], g_clean[a - 1], g_clean[b + 1], w1);
                    row_ptr[a + k] = g_sbuf[a + k];
                }
            } else {
                // Wide radio hole: keep sharp previous-field rows inside, feather 5 rows at both seams.
                static const int fw[5] = { 200, 160, 115, 72, 36 };
                for (int k = 0; k < 5 && a + k <= b; k++) {
                    blend_rows_w256(g_sbuf[a + k], g_clean[a + k], g_clean[a - 1], fw[k]);
                    row_ptr[a + k] = g_sbuf[a + k];
                    if (b - k > a + k) {
                        blend_rows_w256(g_sbuf[b - k], g_clean[b - k], g_clean[b + 1], fw[k]);
                        row_ptr[b - k] = g_sbuf[b - k];
                    }
                }
            }
        }
    }
    trk_poll(tk);
    // True quarter-pixel fractional H+V bilinear upscale 540x288 -> 1080x810 RGBA.
    uint32_t vrow[IMG_W] __attribute__((aligned(16)));
    for (int y = 0; y < VIEW_H; y++) {
        if ((y % 12) == 0) trk_poll(tk);
        int r0 = g_sv_r0[y], r1 = g_sv_r1[y], q = g_sv_q[y];
        const uint32_t *vsrc = row_ptr[r0];
        if (q != 0 && r0 != r1) {
            blend_rows_q4(vrow, row_ptr[r0], row_ptr[r1], q);
            vsrc = vrow;
        }
        expand_rgba_bilinear(g_rowexp, vsrc);
        row_store_pf(dc->fb + (size_t)y * FB_W + VIEW_X0, g_rowexp, VIEW_W, 128);
    }
    flush_fb_l2(dc->fb, tk);
    trk_poll(tk);
    int64_t dt = now_us64() - t0;
    g_steady_us_sum += dt;
    if (dt > g_steady_us_max) g_steady_us_max = dt;
    g_steady_frames++;
}

static void fast_fill_288p(disp_ctx_t *dc, int32_t fid) {
    for (int r = 0; r < g_img_h; r++) {
        if (g_row_fid[r] == fid) continue;
        // Interpolate only 1-row gaps. Wider ones keep the previous field: smearing one row makes flat blocks.
        if (r > 0 && r + 1 < g_img_h &&
            g_row_fid[r - 1] == fid && g_row_fid[r + 1] == fid) {
            avg_rows(g_fillrow, g_img[r - 1], g_img[r + 1]);
            fast_blit_src(dc, g_fillrow, r, r);
            g_fill_avg++;
        } else {
            g_fill_none++;
        }
    }
}

// PAL 1H delay line for NV12: Y stays sharp, U and V are averaged with the previous row.
static inline void pal_1h_chroma_nv12(uint32_t *cur, const uint32_t *prev) {
    uint8_t *c = (uint8_t *)cur;
    const uint8_t *p = (const uint8_t *)prev;
    for (int i = 0; i + 8 <= IMG_W; i += 8) {
        uint8x8x4_t vc = vld4_u8(c + i * 4);
        uint8x8x4_t vp = vld4_u8(p + i * 4);
        vc.val[1] = vrhadd_u8(vc.val[1], vp.val[1]);
        vc.val[2] = vrhadd_u8(vc.val[2], vp.val[2]);
        vst4_u8(c + i * 4, vc);
    }
}

static void fast_fill_field(disp_ctx_t *dc, int parity, int32_t fid) {
    for (int r = parity; r < g_img_h; r += 2) {
        if (g_row_fid[r] == fid) continue;
        int up = (r >= 2 && g_row_fid[r - 2] == fid), dn = (r + 2 < g_img_h && g_row_fid[r + 2] == fid);
        if (up && dn) {
            avg_rows(g_fillrow, g_img[r - 2], g_img[r + 2]);
            fast_blit_src(dc, g_fillrow, r, g_view_bob ? r + 1 : r);
            g_fill_avg++;
            continue;
        }
        if (!g_view_bob) {
            int pu = (r >= 1 && g_row_fid[r - 1] == fid - 1), pd = (r + 1 < g_img_h && g_row_fid[r + 1] == fid - 1);
            if (pu && pd) { avg_rows(g_fillrow, g_img[r - 1], g_img[r + 1]); fast_blit_src(dc, g_fillrow, r, r); g_fill_prev++; continue; }
            if (pu || pd) { fast_blit_src(dc, g_img[pu ? r - 1 : r + 1], r, r); g_fill_prev++; continue; }
        }
        g_fill_none++;
    }
}

static int64_t g_t_hud_us = 0;
static int g_fast_pushes = 0;
static int64_t g_push_max_us = 0, g_hud_max_us = 0;
static long g_push_slow = 0;
static long g_push_skipped = 0;
static void fast_push(disp_ctx_t *dc, trk_t *tk) {
    int64_t t0 = now_us64();
    {
        int h3 = g_img_h / 3;
        int top = 0, mid = 0, bot = 0, maxage = 0;
        for (int r = 0; r < g_img_h; r++) {
            int age = g_push_fid - g_row_fid[r];
            if (age < 0 || age > 999) age = 999;
            if (age > maxage) maxage = age;
            if (age == 0) {
                if (r < h3) top++;
                else if (r < 2 * h3) mid++;
                else bot++;
            }
        }
        g_cov_top = top; g_cov_mid = mid; g_cov_bot = bot; g_cov_maxage = maxage;
    }
    static int hud_left = 0;
    if (g_field && t0 - g_t_hud_us >= 1000000) hud_left = 2;    // two buffers, so draw it twice
    if (g_field ? hud_left > 0 : t0 - g_t_hud_us >= 1000000) {
        if (hud_left > 0) hud_left--;
        g_t_hud_us = t0;
        hud_dynamic(dc->fb);
        int64_t th = now_us64() - t0;
        if (th > g_hud_max_us) g_hud_max_us = th;
    }
    if (dc->async) {
        pthread_mutex_lock(&dc->mu);
        // Never wait for the display: skip this push if the last one is not taken yet.
        if (!dc->pending) {
            dc->p_mem = dc->mem_handle;
            memcpy(dc->p_desc_copy, dc->fb_desc, 120);
            dc->pending = 1;
            pthread_cond_signal(&dc->cv_work);
            void *tm = dc->mem_handle; dc->mem_handle = dc->mem_handle_b; dc->mem_handle_b = tm;
            uint32_t *tf = dc->fb; dc->fb = dc->fb_b; dc->fb_b = tf;
            if (g_yuv_out) {
                uint8_t *ty = dc->yuv; dc->yuv = dc->yuv_b; dc->yuv_b = ty;
            }
            uint8_t td[120];
            memcpy(td, dc->fb_desc, 120);
            memcpy(dc->fb_desc, dc->fb_desc_b, 120);
            memcpy(dc->fb_desc_b, td, 120);
            g_yplane = g_yuv_out ? dc->yuv : NULL;
        } else {
            g_push_skipped++;
        }
        pthread_mutex_unlock(&dc->mu);
    } else {
        if (!g_no_sync && dc->mem_sync) {
            dc->mem_sync(dc->mem_handle, 1);
        }
        if (tk) trk_poll(tk);
        int64_t t1 = now_us64();
        int prc = dc->disp_push(dc->disp_handle, dc->plane_id, dc->fb_desc);
        if (g_fast_dbg && g_fast_pushes == 0) {
            printf("FIRST PUSH rc=%d (yuv=%d small=%d steady=%d)\n", prc, g_yuv_out, g_small_win, g_steady);
            fflush(stdout);
        }
        int64_t t2 = now_us64();
        if (t2 - t0 > g_push_max_us) g_push_max_us = t2 - t0;
        if (t2 - t0 > 2000) g_push_slow++;
        g_sync_ms_sum += (t1 - t0) * 1e-3;
        g_push_ms_sum += (t2 - t1) * 1e-3;
    }
    g_blit_n++;
    g_fast_pushes++;
}

static void merge_luma_keep_chroma(uint32_t *dst, const uint32_t *lum) {
    for (int x = 0; x < IMG_W; x += 8) {
        uint8x8x4_t o = vld4_u8((const uint8_t *)(dst + x));
        uint8x8x4_t n = vld4_u8((const uint8_t *)(lum + x));
        // old luma ~ (29 B + 150 G + 77 R) >> 8
        uint16x8_t yo = vmull_u8(o.val[0], vdup_n_u8(29));
        yo = vmlal_u8(yo, o.val[1], vdup_n_u8(150));
        yo = vmlal_u8(yo, o.val[2], vdup_n_u8(77));
        int16x8_t d = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(n.val[1])),
                                vreinterpretq_s16_u16(vshrq_n_u16(yo, 8)));
        for (int c = 0; c < 3; c++) {
            int16x8_t v = vaddq_s16(vreinterpretq_s16_u16(vmovl_u8(o.val[c])), d);
            o.val[c] = vqmovun_s16(v);
        }
        o.val[3] = vdup_n_u8(255);
        vst4_u8((uint8_t *)(dst + x), o);
    }
}

// Same operation in the packed [Y,U,V,0] representation: take Y from the new
// luma render, keep U/V from the previous good colour line.
static void merge_luma_keep_chroma_nv12(uint32_t *dst, const uint32_t *lum) {
    for (int x = 0; x < IMG_W; x++)
        dst[x] = (lum[x] & 0xFFu) | (dst[x] & 0xFFFF00u);
}

typedef struct {
    long rendered, measured, lost_late, stale, bad, noise, clipped, mok;
    long vlocks, vchecks_ok, vchecks_bad, hacq_ok, hacq_fail, resyncs, stalls;
    long colour_lines, vpair_ok, vpair_bad, resync_acq, resync_vl, gap;
    long dg_wide, dg_snap, dg_reacq, late_reacq, doomed, period_seeded, vchk_fix;
    long fail_noedge, fail_synch, fail_edgeout;
    int edge_hist[25];
    long noise_age[4];
    long act_n[5];
    int64_t us_copy, us_fm, us_meas, us_render, us_blit;
    long prof_n;
} fstat_t;

// -field: the ring keeps data for 3 ms only, so every line of a field is demodulated into this queue in time and the
// picture is drawn from it in the idle time. The buffer is swapped only when the picture is complete.
#define FQ_N 416
enum { FQ_LINE, FQ_START, FQ_END };
typedef struct { int kind, row, er, bad; uint16_t b; int64_t sr; fi_line_t lp; } fq_ent_t;
static inline uint16_t sc_phase_bam(int64_t s);
static fq_ent_t g_fq[FQ_N];
static int16_t (*g_fq_fm)[FW_N + 64];
static int g_fq_head, g_fq_n, g_fq_max;
static int16_t g_fd_sy[VIEW_H];            // source row of each LCD row, 1/64 row
static uint32_t g_fd_exp[2][FB_W] __attribute__((aligned(16)));
static int g_fd_cur, g_fd_prow = -1, g_fd_y, g_fd_rows, g_fd_open;
static long g_fd_pushed, g_fd_short, g_fd_missing, g_fd_drop, g_fd_busy;
static int64_t g_fd_us, g_fd_us_rend, g_fd_us_blit;
static long g_fd_n;

static int g_fd_push_stage;
static void field_init(int img_h) {
    fi_luma_k = g_ntsc ? FI_LUMA_NTSC : FI_LUMA_PAL;
    fi_sat_q8 = g_sat_pct * 256 / 100;
    for (int y = 0; y < VIEW_H; y++) {
        int v = (int)(((y + 0.5f) * (img_h - 1) / VIEW_H - 0.5f) * 64.0f + 0.5f);
        g_fd_sy[y] = (int16_t)(v < 0 ? 0 : v);
    }
    g_fd_push_stage = g_fd_open = 0;
    if (!g_fq_fm && posix_memalign((void **)&g_fq_fm, 64, sizeof(*g_fq_fm) * FQ_N) != 0) g_fq_fm = NULL;
    g_fq_head = g_fq_n = 0;
}

static inline int fq_tail(void) { return (g_fq_head + g_fq_n) % FQ_N; }
static void fq_mark(int kind) {
    if (g_fq_n >= FQ_N) { g_fd_drop++; return; }
    g_fq[fq_tail()].kind = kind;
    g_fq_n++;
}

// d = a*(4-q)/4 + b*q/4, straight into the cached framebuffer row
static inline void field_store(uint32_t *d, const uint32_t *a, const uint32_t *b, int q, int w) {
    if (q <= 0) { row_store_pf(d, a, w, 128); return; }
    if (q >= 4) { row_store_pf(d, b, w, 128); return; }
    const uint8_t *pa = (const uint8_t *)a, *pb = (const uint8_t *)b;
    const uint8_t *pn = q == 3 ? pb : pa;
    uint8_t *pd = (uint8_t *)d;
    for (int i = 0; i < w * 4; i += 32) {
        __builtin_prefetch(pd + i + 128, 1, 0);
        uint8x16_t a0 = vld1q_u8(pa + i), b0 = vld1q_u8(pb + i);
        uint8x16_t m0 = vrhaddq_u8(a0, b0);
        uint8x16_t a1, b1, m1;
        a1 = vld1q_u8(pa + i + 16); b1 = vld1q_u8(pb + i + 16);
        m1 = vrhaddq_u8(a1, b1);
        if (q != 2) { m0 = vhaddq_u8(m0, vld1q_u8(pn + i)); m1 = vhaddq_u8(m1, vld1q_u8(pn + i + 16)); }
        vst1q_u8(pd + i, m0);
        vst1q_u8(pd + i + 16, m1);
    }
}

// One LCD row of the picture, leaving out the menu or text line that lies over it.
static inline void field_row(disp_ctx_t *dc, int y, const uint32_t *a, const uint32_t *b, int q) {
    uint32_t *d = dc->fb + y * FB_W + g_vx0;
    const rect_t *r = y >= g_r_pan.y && y < g_r_pan.y + g_r_pan.h ? &g_r_pan : (y >= g_r_str.y && y < g_r_str.y + g_r_str.h ? &g_r_str : NULL);
    if (!r) { field_store(d, a, b, q, g_vw); return; }
    int l = r->x - g_vx0, k = l + r->w;
    field_store(d, a, b, q, l);
    field_store(d + k, a + k, b + k, q, g_vw - k);
}

// 540 -> 1440: every 3 source pixels become 8, linear interpolation.
static void expand_rgba_wide(uint32_t *d, const uint32_t *s) {
    static const uint8_t wt[4][16] __attribute__((aligned(16))) = {
        { 0, 0, 0, 0, 3, 3, 3, 3 }, { 6, 6, 6, 6, 1, 1, 1, 1 }, { 4, 4, 4, 4, 7, 7, 7, 7 }, { 2, 2, 2, 2, 5, 5, 5, 5 } };
    uint8x8_t eight = vdup_n_u8(8), w0 = vld1_u8(wt[0]), w1 = vld1_u8(wt[1]), w2 = vld1_u8(wt[2]), w3 = vld1_u8(wt[3]);
    uint8x8_t v0 = vsub_u8(eight, w0), v1 = vsub_u8(eight, w1), v2 = vsub_u8(eight, w2), v3 = vsub_u8(eight, w3);
    for (int i = 0; i < IMG_W; i += 3, d += 8) {
        uint32_t t[4];
        const uint32_t *p = s + i;
        if (i + 3 >= IMG_W) { t[0] = p[0]; t[1] = p[1]; t[2] = t[3] = p[2]; p = t; }
        uint32x2_t ab = vld1_u32(p), bc = vld1_u32(p + 1), cd = vld1_u32(p + 2);
        uint8x8_t a = vreinterpret_u8_u32(vdup_lane_u32(ab, 0)), b = vreinterpret_u8_u32(vdup_lane_u32(ab, 1));
        uint8x8_t c = vreinterpret_u8_u32(vdup_lane_u32(cd, 0)), e = vreinterpret_u8_u32(vdup_lane_u32(cd, 1));
        uint8x8_t o0 = vrshrn_n_u16(vmlal_u8(vmull_u8(a, v0), b, w0), 3);
        uint8x8_t o1 = vrshrn_n_u16(vmlal_u8(vmull_u8(vreinterpret_u8_u32(ab), v1), vreinterpret_u8_u32(bc), w1), 3);
        uint8x8_t o2 = vrshrn_n_u16(vmlal_u8(vmull_u8(b, v2), c, w2), 3);
        uint8x8_t o3 = vrshrn_n_u16(vmlal_u8(vmull_u8(c, v3), e, w3), 3);
        vst1q_u8((uint8_t *)d, vcombine_u8(o0, o1));
        vst1q_u8((uint8_t *)(d + 4), vcombine_u8(o2, o3));
    }
}

static void field_rows_to(disp_ctx_t *dc, int row) {    // draw LCD rows up to source row `row`
    const uint32_t *cur = g_fd_exp[g_fd_cur], *prev = g_fd_exp[g_fd_cur ^ 1];
    int lim = row * 64, pr = g_fd_prow, span = pr < 0 ? 1 : (row - pr) * 64;
    if (row - pr > 3 && g_fd_pushed > 0 && !g_no_prev) {
        // A run of missed rows: show the previous picture there. Stretching two rows looks like blocks.
        while (g_fd_y < VIEW_H && g_fd_sy[g_fd_y] < lim - 32) {
            const uint32_t *o = dc->fb_b + g_fd_y * FB_W + g_vx0;
            field_row(dc, g_fd_y, o, o, 0);
            g_fd_y++;
        }
        pr = -1;
    }
    while (g_fd_y < VIEW_H && g_fd_sy[g_fd_y] <= lim) {
        int q = pr < 0 ? 4 : ((g_fd_sy[g_fd_y] - pr * 64) * 4 + span / 2) / span;
        field_row(dc, g_fd_y, prev, cur, q);
        g_fd_y++;
    }
}

// No signal: fill undelivered lines with recent real noise lines, shuffled and shifted, or they show as frozen strips.
// Never used while there is video, and received lines are always drawn as they are.
#define NB_N 64
static uint32_t g_nb[NB_N][IMG_W] __attribute__((aligned(16)));
static int g_nb_n, g_nb_w, g_fd_mono;
static long g_nb_filled;
static inline uint32_t nb_rand(void) {
    static uint32_t x = 0x9E3779B9u;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}
static void noise_keep(const uint32_t *row) {
    memcpy(g_nb[g_nb_w], row, sizeof(g_nb[0]));
    g_nb_w = (g_nb_w + 1) % NB_N;
    if (g_nb_n < NB_N) g_nb_n++;
}
static int noise_fill(disp_ctx_t *dc, int to) {      // a few rows per call, the ring must not wait; 1 = more to do
    static uint32_t t[IMG_W + 8] __attribute__((aligned(16)));
    if (!g_fd_mono || g_nb_n < NB_N) return 0;
    for (int n = 0; n < 6 && g_fd_prow + 1 < to; n++) {
        uint32_t v = nb_rand();
        const uint32_t *b = g_nb[v % NB_N];
        int k = (int)((v >> 8) % IMG_W);
        memcpy(t, b + k, (size_t)(IMG_W - k) * 4);
        memcpy(t + IMG_W - k, b, (size_t)k * 4);
        g_fd_cur ^= 1;
        if (g_vw == FB_W) expand_rgba_wide(g_fd_exp[g_fd_cur], t);
        else expand_rgba_bilinear(g_fd_exp[g_fd_cur], t);
        field_rows_to(dc, g_fd_prow + 1);
        g_fd_prow++;
        g_nb_filled++;
    }
    return g_fd_prow + 1 < to;
}

// Handles one queue entry; returns 1 when a picture was handed to the display.
static long g_sn_flywheel, g_sn_bg, g_sn_match, g_sn_relock, g_sn_relock_ok, g_sn_lines, g_sn_pics, g_sn_gone, g_sn_vfix;
static int64_t g_sn_relock_us;
static long g_fd_miss_band[9];            // missing rows per 32-row band, top to bottom
static int g_osd_shown = -1;
static void field_push_inline(disp_ctx_t *dc) {
    // sync and push are separate steps so waiting lines get demodulated in between
    int64_t t0 = now_us64();
    if (g_fd_push_stage == 1) {
        if (!osd_draw_slice(dc->fb)) return;
        if (t0 - g_t_hud_us >= 1000000) { g_t_hud_force = 2; g_t_hud_us = t0; }     // both buffers
        if (g_t_hud_force > 0) { g_t_hud_force--; hud_dynamic(dc->fb); }
        g_fd_push_stage = 2;
    } else if (g_fd_push_stage == 2) {
        // clean the cache in 8 bands so no single call holds up the ring for more than ~0.2 ms
        static int band;
        const uint32_t bb = 143u * 4096u, tot = (uint32_t)FB_W * FB_H * 4;   // page-aligned offsets
        uint32_t off = bb * (uint32_t)band, len = off + bb > tot ? tot - off : bb;
        if (g_sync_ext) {
            if (g_sync_ext(dc->mem_handle, 1, off, len) == 0) band++;
            else {
                printf("FIELD banded sync refused (off=%u len=%u), using full sync\n", off, len);
                g_sync_ext = NULL;
            }
        }
        if (!g_sync_ext) { dc->mem_sync(dc->mem_handle, 1); band = 8; }
        g_sync_ms_sum += (now_us64() - t0) * 1e-3;
        if (band >= 8) { band = 0; g_fd_push_stage = 3; }
    } else {
        dc->disp_push(dc->disp_handle, dc->plane_id, dc->fb_desc);
        g_push_ms_sum += (now_us64() - t0) * 1e-3;
        g_blit_n++;
        g_fast_pushes++;
        void *tm = dc->mem_handle; dc->mem_handle = dc->mem_handle_b; dc->mem_handle_b = tm;
        uint32_t *tf = dc->fb; dc->fb = dc->fb_b; dc->fb_b = tf;
        uint8_t td[120];
        memcpy(td, dc->fb_desc, 120); memcpy(dc->fb_desc, dc->fb_desc_b, 120); memcpy(dc->fb_desc_b, td, 120);
        g_fd_push_stage = 0;
        g_osd_shown = g_l_ver;
        if (g_no_prev > 0) g_no_prev--;
    }
}

// Shows menu changes while there are no pictures (radio retuning, scan): last picture + menu.
static void osd_present(disp_ctx_t *dc) {
    while (g_fd_push_stage) field_push_inline(dc);
    g_fd_open = 0;
    osd_latch(dc);
    g_fd_push_stage = 1;
    while (g_fd_push_stage) field_push_inline(dc);
}

// Colour phase = mean burst phase of the lines around this one (as in a PC decode), so hue cannot
// drift down the picture. The queue holds the lines ahead; finished entries stay readable behind.
static uint16_t field_burst_phase(int at, int *cnt) {
    int32_t cs = 0, sn = 0;
    int row = g_fq[at].row;
    *cnt = 0;
    for (int d = -7; d <= 7; d++) {
        if (d > 0 && d >= g_fq_n) break;
        const fq_ent_t *q = &g_fq[(at + d + FQ_N) % FQ_N];
        if (q->kind != FQ_LINE || q->row - row > 9 || row - q->row > 9 || (d < 0 && q->row >= row) || !q->lp.v_sign || q->bad) continue;
        ++*cnt;
        cs += fi_sin_full[(uint16_t)(q->b + 16384)];
        sn += fi_sin_full[q->b];
    }
    return fi_atan2(sn, cs);
}

static int field_step(disp_ctx_t *dc, trk_t *tk, int capturing) {
    g_where = g_fd_push_stage ? 1 + g_fd_push_stage : 1;
    if (g_fd_push_stage) { field_push_inline(dc); return g_fd_push_stage == 0; }
    if (!g_fq_n || (capturing && g_fq_n < 9)) return 0;
    (void)tk;
    fq_ent_t *e = &g_fq[g_fq_head];
    if (e->kind == FQ_START) {
        g_fd_prow = -1; g_fd_y = 0; g_fd_rows = 0; g_fd_open = 1;
        g_fd_mono = e->row;
        osd_latch(dc);
    } else if (e->kind == FQ_LINE && g_fd_open) {
        if (noise_fill(dc, e->row)) return 0;
        int prof = (g_fd_n++ & 7) == 0;
        int64_t t0 = prof ? now_us64() : 0, t1 = 0;
        const uint32_t *src = g_img[e->row];
        if (e->lp.v_sign && !g_ntsc) {
            int nb;
            uint16_t bph = field_burst_phase(g_fq_head, &nb);
            fi_sincos_q14((uint16_t)(-(int)bph - (int)sc_phase_bam(e->sr)), &e->lp.rot_c, &e->lp.rot_s);
            e->lp.uv_line = g_fd_prow == e->row - 1 ? 2 : 1;
            if (nb < 5) { e->lp.v_sign = 0; e->lp.uv_line = 0; }   // colour killer: too few bursts around
        }
        fi_render(g_fq_fm[g_fq_head] + FW_PRE + e->er, g_img[e->row], &e->lp);
        if (prof) t1 = now_us64();
        g_fd_cur ^= 1;
        if (g_vw == FB_W) expand_rgba_wide(g_fd_exp[g_fd_cur], src);
        else expand_rgba_bilinear(g_fd_exp[g_fd_cur], src);
        field_rows_to(dc, e->row);
        g_fd_missing += e->row - g_fd_prow - 1;
        for (int k = g_fd_prow + 1; k < e->row; k++) g_fd_miss_band[k / 32 > 8 ? 8 : k / 32]++;
        g_fd_prow = e->row;
        g_fd_rows++;
        g_row_valid[e->row] = 1;
        if (g_fd_mono && (e->row & 3) == 0) noise_keep(g_img[e->row]);
        if (prof) { int64_t t2 = now_us64(); g_fd_us_rend += t1 - t0; g_fd_us_blit += t2 - t1; g_fd_us++; }
    } else if (e->kind == FQ_END && g_fd_open) {
        if (noise_fill(dc, g_img_h)) return 0;
        g_fd_open = 0;
        if (g_fd_rows >= 96) {
            while (g_fd_y < VIEW_H) {
                field_row(dc, g_fd_y, g_fd_exp[g_fd_cur], g_fd_exp[g_fd_cur], 0);
                g_fd_y++;
            }
            g_fd_push_stage = 1;
            g_fd_pushed++;
            if (g_fd_rows < g_img_h - 8) g_fd_short++;
        }
    }
    g_fq_head = (g_fq_head + 1) % FQ_N;
    g_fq_n--;
    return 0;
}

static long g_acq_ok, g_acq_nopair, g_acq_copyfail, g_acq_intactfail, g_acq_badper;

static int64_t fast_acquire_h(const trk_t *t, int64_t a, uint8_t *cbuf, int16_t *afm, int *tip_out, int64_t *period_out,
                              int64_t lnom_q16) {
    int64_t s0 = a * DECIM_SAMPLES;
    const int n = DECIM_SAMPLES - 16;
    int r0, r1;
    const int16_t *iq = trk_copy(t, s0, n + 1, cbuf, &r0, &r1);
    if (!iq) { g_acq_copyfail++; return -1; }
    if (t->bps == 4) fi_fm_1x(iq, afm, n);
    else fi_fm_2x(iq, afm, n);
    if (!trk_intact(t, r0)) { g_acq_intactfail++; return -1; }
    // -dumpacq: write the raw demodulated slot (15360 int16) so the real line
    // period and sync layout can be measured offline instead of guessed.
    if (g_dump_acq && g_dump_acq_cnt < g_dump_acq_max) {
        int fd = open(g_dump_acq, O_WRONLY | O_CREAT | O_APPEND, 0644);
        if (fd >= 0) {
            ssize_t w = write(fd, afm, (size_t)n * sizeof(int16_t));
            (void)w;
            close(fd);
            g_dump_acq_cnt++;
        }
    }
    const int nb = n / 16;
    static int32_t bm[DECIM_SAMPLES / 16];
    int hist[64];
    memset(hist, 0, sizeof(hist));
    int j = 0;
    for (; j + 1 < nb; j += 2) {
        int32x4_t p0 = vaddq_s32(vpaddlq_s16(vld1q_s16(afm + 16 * j)),
                                 vpaddlq_s16(vld1q_s16(afm + 16 * j + 8)));
        bm[j] = fi_hadd_s32x4(p0) >> 4;
        int b0 = (bm[j] + 32768) >> 10;
        hist[b0 < 0 ? 0 : (b0 > 63 ? 63 : b0)]++;
        int32x4_t p1 = vaddq_s32(vpaddlq_s16(vld1q_s16(afm + 16 * j + 16)),
                                 vpaddlq_s16(vld1q_s16(afm + 16 * j + 24)));
        bm[j + 1] = fi_hadd_s32x4(p1) >> 4;
        int b1 = (bm[j + 1] + 32768) >> 10;
        hist[b1 < 0 ? 0 : (b1 > 63 ? 63 : b1)]++;
    }
    for (; j < nb; j++) {
        int32_t sacc = 0;
        for (int k = 0; k < 16; k++) sacc += afm[16 * j + k];
        bm[j] = sacc >> 4;
        int b = (bm[j] + 32768) >> 10;
        hist[b < 0 ? 0 : (b > 63 ? 63 : b)]++;
    }
    // Sync tip = 2nd percentile, blanking = 20th percentile of 16-sample block means. Threshold halfway.
    int acc = 0, bin_tip = 0, bin_bp = 0;
    int have_tip = 0, have_bp = 0;
    for (int b = 0; b < 64; b++) {
        acc += hist[b];
        if (!have_tip && acc * 100 >= nb * 2) { bin_tip = b; have_tip = 1; }
        if (!have_bp && acc * 5 >= nb) { bin_bp = b; have_bp = 1; break; }
    }
    int tip = (bin_tip << 10) - 32768 + 512;
    int bp  = (bin_bp  << 10) - 32768 + 512;
    int sync_h = bp - tip;
    if (sync_h < 400) sync_h = 400;     // noise-only slots still produce candidates
    int thr = tip + sync_h / 2 + g_acq_thr_adj;
    int starts[128], np = 0;
    int in_low = 0, j0 = 0;
    for (int j = 0; j < nb && np < 128; j++) {
        int low = bm[j] < thr;
        if (low && !in_low) { j0 = j; in_low = 1; }
        else if (!low && in_low) {
            int w = j - j0;
            if (w >= 3 && w <= 7) starts[np++] = j0;
            in_low = 0;
        }
    }
    for (int i = 0; i < np; i++) {
        int ok1 = 0, ok2 = 0;
        for (int k = i + 1; k < np; k++) {
            int d = starts[k] - starts[i];
            if (d >= 59 && d <= 64) ok1 = 1;
            if (d >= 120 && d <= 126) ok2 = 1;
        }
        if (ok1 && ok2) {
            if (g_fast_dbg) {
                // Raw sync spacing, independent of the PLL: PAL 983.04, NTSC 976.213 samples.
                int shown = 0;
                for (int k = i + 1; k < np && shown < 6; k++) {
                    int d = starts[k] - starts[i];
                    if (d >= 50 && d <= 75 && (k == i + 1 || shown == 0 || 1)) {
                        printf("ACQ gap bin=%d samples=%d (%.3f us @15.36MSPS)\n",
                               d, d * 16, d * 16 / 15.36);
                        shown++;
                    }
                }
                printf("ACQ starts=%d tip=%d\n", np, tip);
                fflush(stdout);
            }
            int base = 16 * starts[i];
            int e = base + 8;
            for (int k = base - 16; k < base + 16; k++) {
                if (k < 0 || k + 8 >= n) continue;
                int m0 = (afm[k] + afm[k + 1] + afm[k + 2] + afm[k + 3]) >> 2;
                int m1 = (afm[k + 4] + afm[k + 5] + afm[k + 6] + afm[k + 7]) >> 2;
                if (m0 >= thr && m1 < thr) { e = k + 4; break; }
            }
            // Measure the line period from two refined edges: 0.5 samples per line is 260 samples of drift per field.
            if (period_out) {
                *period_out = 0;
                int want = (int)((lnom_q16 >> 16) / 16 + 0.5);           // ~61 bins for PAL and NTSC
                // Measure over ~8 lines: a single line is too coarse (0.2 samples off = 80 across a field).
                int target = want * 8;
                int bestk = -1, bestd = 1 << 30;
                for (int k = i + 1; k < np; k++) {
                    int d = starts[k] - starts[i];
                    if (d < target - want / 2 || d > target + want / 2) continue;
                    int ad = d > target ? d - target : target - d;
                    if (ad < bestd) { bestd = ad; bestk = k; }
                }
                if (bestk < 0) {
                    for (int k = i + 1; k < np; k++) {
                        int d = starts[k] - starts[i];
                        if (d < 55 || d > 70) continue;
                        int ad = d > want ? d - want : want - d;
                        if (ad < bestd) { bestd = ad; bestk = k; }
                    }
                }
                if (bestk > 0) {
                    int d = starts[bestk] - starts[i];
                    int nspan = (d + want / 2) / want;
                    if (nspan < 1) nspan = 1;
                    int bx = 16 * starts[bestk], ex = -1;
                    for (int q = bx - 16; q < bx + 16; q++) {
                        if (q < 0 || q + 8 >= n) continue;
                        int m0 = (afm[q] + afm[q + 1] + afm[q + 2] + afm[q + 3]) >> 2;
                        int m1 = (afm[q + 4] + afm[q + 5] + afm[q + 6] + afm[q + 7]) >> 2;
                        if (m0 >= thr && m1 < thr) { ex = q + 4; break; }
                    }
                    // Both edges refined: sample-accurate. Otherwise fall back to the bin grid.
                    int64_t per_q16 = (ex >= 0)
                        ? ((((int64_t)(ex - e)) << 16) + nspan / 2) / nspan
                        : ((((int64_t)16 * d) << 16) + nspan / 2) / nspan;
                    int per_int = (int)((per_q16 + 0x8000) >> 16);
                    if (per_int > 900 && per_int < 1050) *period_out = per_q16;
                    else g_acq_badper++;
                }
            }
            *tip_out = tip;
            g_acq_ok++;
            return s0 + 1 + e;
        }
    }
    g_acq_nopair++;
    return -1;
}

static inline int16_t wrap16(int v) { return (int16_t)(uint16_t)(v & 0xFFFF); }

// Finds the sync of a misaligned line from the line itself, because the running levels may be stale. Needs a 48-128
// sample low run followed by blanking, so a dark picture area is not taken for sync.
static int find_sync_off(const int16_t *lfm, int tip, int bp) {
    (void)tip; (void)bp;
    enum { NB = FW_N / 16 };
    int bm[NB];
    int mn = 32767;
    int j = 0;
    for (; j + 1 < NB; j += 2) {
        int32x4_t p0 = vaddq_s32(vpaddlq_s16(vld1q_s16(lfm + 16 * j)),
                                 vpaddlq_s16(vld1q_s16(lfm + 16 * j + 8)));
        bm[j] = (vgetq_lane_s32(p0, 0) + vgetq_lane_s32(p0, 1) +
                 vgetq_lane_s32(p0, 2) + vgetq_lane_s32(p0, 3)) >> 4;
        if (bm[j] < mn) mn = bm[j];
        int32x4_t p1 = vaddq_s32(vpaddlq_s16(vld1q_s16(lfm + 16 * j + 16)),
                                 vpaddlq_s16(vld1q_s16(lfm + 16 * j + 24)));
        bm[j + 1] = (vgetq_lane_s32(p1, 0) + vgetq_lane_s32(p1, 1) +
                     vgetq_lane_s32(p1, 2) + vgetq_lane_s32(p1, 3)) >> 4;
        if (bm[j + 1] < mn) mn = bm[j + 1];
    }
    if (j < NB) {
        int32_t s = 0;
        for (int k = 0; k < 16; k++) s += lfm[16 * j + k];
        bm[j] = (int)(s >> 4);
        if (bm[j] < mn) mn = bm[j];
    }
    // Halfway between the sync tip and the line's median: works for bright and dark scenes.
    int tmp[NB];
    memcpy(tmp, bm, sizeof(tmp));
    for (int i = 1; i < NB; i++) {
        int v = tmp[i], j = i - 1;
        while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = v;
    }
    int mid = (mn + tmp[NB / 2]) / 2;
    int best = 0, bestmean = 1 << 30;
    for (int j = 1; j < NB - 5; j++) {
        if (bm[j] >= mid || bm[j - 1] < mid) continue;
        int w = 1;
        while (j + w < NB && bm[j + w] < mid) w++;
        if (w < 3 || w > 8) continue;
        int jb = j + w;
        if (jb + 2 >= NB || bm[jb] < mid || bm[jb + 1] < mid) continue;
        int mean = 0;
        for (int q = 0; q < w; q++) mean += bm[j + q];
        mean /= w;
        // Take the deepest low run, not the one nearest the prediction: the prediction may be wrong.
        if (mean < bestmean) { bestmean = mean; best = 16 * j + 8 - FW_PRE; }
    }
    return best;
}

static inline uint16_t sc_phase_bam(int64_t s) {
    uint32_t inc = g_ntsc ? SC_INC32_NTSC : SC_INC32;
    return (uint16_t)(((uint32_t)((uint64_t)s * inc)) >> 16);
}

static volatile int g_std_switch;
static int g_std_votes;
static void std_vote(int64_t per_q16) {          // line period measured by a sync search
    if (g_set.std != STD_AUTO || !g_field || per_q16 <= 0) return;
    double p = per_q16 / 65536.0, own = g_ntsc ? 976.2133 : 983.04, oth = g_ntsc ? 983.04 : 976.2133;
    if (fabs(p - oth) < 1.5) { if (++g_std_votes >= 4) { g_std_votes = 0; g_std_switch = 1; } }
    else if (fabs(p - own) < 1.5) g_std_votes = 0;
}

// Channel scan, one step per call: listens ~0.15 s per channel and counts slots with video sync.
#define SC_SETTLE_US 60000
#define SC_DWELL_US  150000
static int cmp_i16(const void *a, const void *b) { return *(const int16_t *)a - *(const int16_t *)b; }
static void scan_step(trk_t *tk, uint8_t *cbuf, int16_t *afm, int64_t lnom) {
    static int64_t a_last; static int n, hits; static double tips; static int16_t lv[160]; static int64_t t_req;
    int64_t t = now_us64();
    if (g_sc_on == 2) { scan_finish(1); return; }
    if (g_sc_i >= g_sc_n) { scan_finish(0); return; }
    int ch = g_sc_order[g_sc_i];
    if (g_sc_phase == 0 && g_sc_i > 0) {                      // 1 MHz from the last one: same result
        int pv = g_sc_order[g_sc_i - 1], d = CHANNELS[ch].freq_mhz - CHANNELS[pv].freq_mhz;
        if (d <= 1 && g_sc[pv].done == 1) {
            g_sc[ch] = g_sc[pv]; g_sc[ch].done = 2; g_sc[ch].off -= 100 * d;
            g_sc_i++; return;
        }
    }
    if (g_sc_phase == 0) {
        g_sc_sent = g_retunes; g_chan_idx = ch; g_retune_now = 1;
        t_req = t; g_sc_phase = 1; osd_touch();
    } else if (g_sc_phase == 1) {
        if (g_sim_file || g_retunes != g_sc_sent) { g_sc_t = t; g_sc_phase = 2; }
        else if (t - t_req > 1500000) g_sc_phase = 3;      // the radio did not answer: leave this one empty
    } else if (g_sc_phase == 2) {
        if (t - g_sc_t < SC_SETTLE_US) { a_last = tk->a_cmax; n = hits = 0; tips = 0; return; }
        if (tk->a_cmax >= 0 && tk->a_cmax != a_last) {
            a_last = tk->a_cmax;
            int tip, r0, r1; int64_t per = 0;
            const int16_t *iq = trk_copy(tk, a_last * DECIM_SAMPLES, 512, cbuf, &r0, &r1);
            if (iq) {
                double e = 0;
                for (int k = 0; k < 512; k += 4) e += (double)iq[k] * iq[k] + (double)iq[k + 1] * iq[k + 1];
                int gain = g_dtcm_gain ? (int)((g_dtcm_gain[0] >> 16) & 0xFF) : 0;
                if (n < 160) lv[n++] = (int16_t)(100.0 * log10(e / 128 + 1.0) - 10 * gain);
                if (fast_acquire_h(tk, a_last, cbuf, afm, &tip, &per, lnom) >= 0) { hits++; tips += tip; }
            }
        }
        if (t - g_sc_t > SC_SETTLE_US + SC_DWELL_US) {
            qsort(lv, (size_t)n, sizeof(lv[0]), cmp_i16);       // median: the radio's gain is still moving
            g_sc[ch].level = n ? lv[n / 2] : -300;
            g_sc[ch].pct = (uint8_t)(n ? hits * 100 / n : 0);
            // Sync tip of a VTX exactly on the channel: -1800 when tuned 2 MHz low; 1 MHz = 4267 steps.
            g_sc[ch].off = (int16_t)(hits ? (tips / hits + 1800.0 + (g_freq_off + 2) * 4267.0) / 42.67 : 0);
            g_sc[ch].done = 1;
            if (g_sc_i == 0 || g_sc[ch].level < g_sc_floor) g_sc_floor = g_sc[ch].level;
            printf("SCAN %s %d: slots=%d sync=%d%% level=%.1f dB offset=%.1f MHz answer=%lld ms\n", CHANNELS[ch].name, CHANNELS[ch].freq_mhz,
                   n, g_sc[ch].pct, g_sc[ch].level * 0.1, g_sc[ch].off * 0.01, (long long)(g_sc_t - t_req) / 1000);
            g_sc_phase = 3;
        }
    } else {
        g_sc_i++; g_sc_phase = 0; osd_touch();
    }
}

static void run_fast(disp_ctx_t *dc, const uint8_t *ring, const volatile uint32_t *r32,
                     int max_sec, const char *dump_ppm) {
    fstat_t st;
    memset(&st, 0, sizeof(st));
    const geo_t *G = g_ntsc ? ((g_native || g_prog288 || g_steady) ? &GEO_NTSC_NATIVE : &GEO_NTSC) : &GEO_PAL;
    int img_h = g_native ? 2 * G->img_h : G->img_h;
    g_img_h = img_h;
    fi_init();
    fast_disp_init();
    steady_init(img_h);

    uint8_t *cbuf = NULL;
    int16_t *afm = NULL;
    if (posix_memalign((void **)&cbuf, 64, 2 * SUB_SIZE_20 + 256) != 0) cbuf = NULL;
    if (posix_memalign((void **)&afm, 64, sizeof(int16_t) * DECIM_SAMPLES + 64) != 0) afm = NULL;
    static int16_t lfm_buf[FW_N + 64] __attribute__((aligned(64)));
    int16_t *lfm = lfm_buf;
    if (g_field) { field_init(img_h); setpriority(PRIO_PROCESS, 0, -15); }   // -20 starved adb and buttons, -6 cost 3 pictures/s
    int fd_cap = 0;                       // this field is being captured
    int fd_bp = 0, fd_sh = 0;             // black level and sync height used for the whole picture
    int64_t fd_bp_sum = 0, fd_sh_sum = 0; int fd_cnt = 0;
    static uint32_t lumrow[IMG_W + 8] __attribute__((aligned(16)));
    if (!cbuf || !afm || (g_field && !g_fq_fm)) {
        fprintf(stderr, "fast: alloc failed\n");
        return;
    }

    trk_t tk;
    memset(&tk, 0, sizeof(tk));
    tk.ring = ring;
    tk.r32 = r32;
    tk.bps = g_bw10 ? 4 : 8;
    tk.sub_bytes = (uint32_t)g_sub;
    trk_reset(&tk);
    if (g_shadow && g_shadow_virt && g_shadow_phys)
        shadow_init(ring, (int)g_sub, g_shadow_virt, g_shadow_phys);
    int64_t acq_last = -1, t_prev_it = now_us64();
    long jumps_seen = 0;
    long wd_meas = 0, wd_mok = 0;

    const int clip_sum_thr = (int)g_clip_rms;
    enum { S_RING, S_ACQ, S_RUN } state = S_RING;
    // -forceL pins the line period (samples) and disables the frequency loop, so the
    // PAL (983.04) and NTSC (976.213) hypotheses can be compared on the same signal.
    int64_t Lnom = g_force_L > 0.0 ? (int64_t)(g_force_L * 65536.0)
                                   : (int64_t)(G->line_samples * 65536.0);
    int64_t P = 0, L = Lnom, Lc = 0;
    int64_t Lc_pushed = -1;
    int vlocked = 0;
    int64_t Lc3 = 0;
    int bad_run = 0;
    int late_run = 0;
    int dg_post = 0;
    int v_a_found = 0, v_b_found = 0;
    // -field flywheel: without sync the line and field timing simply runs on, so noise is drawn as noise.
    int snow = 0;                         // 1 = no confirmed lock, background search active
    int relock = 0;                       // 1 = trying a sync the background search found
    int sav_ok = 0; int64_t sav_P = 0, sav_L = 0, sav_d = 0;   // flywheel to return to
    int64_t t_relock = 0, t_bg = 0, t_vhit = 0;
    int64_t L_good = 0;                   // line period while the signal was good: one measured in noise bends the picture
    int fd_new = 1;                       // levels not learned since the last lock: do not judge syncs by them
    int q_n = 0, q_ok = 0, q_pct = 100;   // share of picture lines with a good sync, last 256
    int acq_tries = 0, pic_bp = 0, pic_mono = 0, verr_prev = 0, v_dis = 0;
    int cand_field = 0;      // render candidates seen in the current field
    int32_t fid = 1;
    for (int r = 0; r < IMG_H_MAX; r++) g_row_fid[r] = -100;
    // -native alternates the two fields on even/odd rows, a true weave.
    g_view_bob = (g_native || g_prog288) ? 0 : g_bob;
    int tip_s = -17523, bp_s = -9500, synch_s = 8031;
    int v_odd = g_ntsc ? -1 : 0;  // NTSC has no PAL V-switch: colour axes fixed
    int have_pair = 0;
    uint16_t th_pair = 0;
    int th_s = 0, th_d = 0, th_init = 0;
    int chan_seen = g_chan_idx;
    int64_t t_start = now_us64(), t_last_push = t_start, t_stat = t_start;
    long rendered_win = 0, frames_win = 0;
    int64_t stall_us = 0, stall_us_win = 0;

// Remember the running timing / go back to it (P must be moved on by whole lines).
#define FLY_SAVE() do { sav_ok = 1; sav_P = P; sav_L = L; sav_d = Lc - Lc3; } while (0)
#define FLY_RESUME(amax_) do { \
        int64_t want_ = (((amax_) > 0 ? (amax_) : 0) * DECIM_SAMPLES + FW_PRE + 2) << 16; \
        if (!sav_ok) { sav_P = want_; sav_L = Lnom; sav_d = 0; } \
        int64_t n_ = (want_ - sav_P) / sav_L; \
        L = sav_L; P = sav_P + n_ * L; Lc = sav_d + n_; Lc3 = 0; \
        vlocked = 1; snow = 1; relock = 0; bad_run = 0; q_n = q_ok = 0; \
        g_vsync_locked = 0; g_sn_flywheel++; state = S_RUN; } while (0)

    img_blank();
    for (int r = 0; r < IMG_H; r++)
        for (int x = 0; x < IMG_W; x++) g_clean[r][x] = 0xFF000000u;
    fb_blank(dc);
    g_yplane = g_yuv_out ? dc->yuv : NULL;
    if (g_field) {
        buf_blank(dc->fb_b);
        if (!g_fb_a) g_fb_a = dc->fb;
        g_buf_lay[0] = g_buf_lay[1] = -1;
    } else hud_static(dc->fb);
    if (!g_field && dc->fb_b) {
        buf_blank(dc->fb_b);
        if (g_yuv_out) g_yplane = dc->yuv_b;
        hud_static(dc->fb_b);
        if (g_yuv_out) g_yplane = dc->yuv;
    }
    g_t_hud_us = 0;
    if (g_field) osd_present(dc); else fast_push(dc, &tk);
    int scanned = 0;

    while (!g_quit && !g_std_switch) {
        int64_t now = now_us64();
        if (g_set.std != STD_AUTO && (g_set.std == STD_NTSC) != g_ntsc) { g_std_switch = 1; break; }
        if (max_sec > 0 && now - t_start >= (int64_t)max_sec * 1000000) break;
        if (now - t_stat >= 1000000) {
            g_lps_disp = (int)((int64_t)rendered_win * 1000000 / (now - t_stat));
            g_fps_disp = (float)(frames_win * 1000000 / (now - t_stat));
            g_rx_pct = (int)(100 - stall_us_win * 100 / (now - t_stat));
            if (g_fast_dbg) {
                static long p_late, p_meas, p_gap;
                static int64_t p_pmax;
                printf("FSEC st=%d vl=%d rend=%ld meas=%ld late=%ld gap=%ld pushes=%ld lag_sub=%lld pushmax=%lld\n",
                       (int)state, vlocked, rendered_win, st.measured - p_meas, st.lost_late - p_late, st.gap - p_gap, frames_win,
                       (long long)(tk.a_cmax - (P >> 16) / DECIM_SAMPLES), (long long)g_push_max_us);
                (void)p_pmax;
                p_late = st.lost_late; p_meas = st.measured; p_gap = st.gap;
                fflush(stdout);
            }
            g_osd_video = !g_have_video ? 0 : (q_pct > 70 ? 2 : 1);
            rendered_win = frames_win = 0;
            stall_us_win = 0;
            t_stat = now;
        }
        if (g_chan_idx != chan_seen) {
            L_good = 0;                   // may be another camera
            chan_seen = g_chan_idx;
            if (!g_field) {
                img_blank();
                for (int r = 0; r < IMG_H; r++)
                    for (int x = 0; x < IMG_W; x++) g_clean[r][x] = 0xFF000000u;
                fb_clear_window(dc);
            }
            vlocked = 0;
            g_vsync_locked = 0;
            state = S_RING;
        }
        // Many lines measured but almost none decoded: the line PLL is stuck, re-acquire.
        if (!g_field && vlocked && st.measured - wd_meas >= 400) {
            if ((st.mok - wd_mok) * 10 < (st.measured - wd_meas)) {
                st.dg_reacq++;
                state = S_ACQ;
                vlocked = 0;
                g_vsync_locked = 0;
                acq_last = -1;
            }
            wd_meas = st.measured;
            wd_mok = st.mok;
        }
        if (state != S_RUN || !vlocked) {
            if (g_field ? now - t_last_push >= (g_osd_shown != g_osd_ver ? 60000 : 500000) : now - t_last_push >= 40000) {
                if (g_field) osd_present(dc); else fast_push(dc, &tk);
                frames_win++;
                t_last_push = now_us64();
            }
        }

        trk_poll(&tk);
        {
            int64_t dt_it = now - t_prev_it;
            t_prev_it = now;
            if (now - tk.t_last_start > 5000) { stall_us += dt_it; stall_us_win += dt_it; }
        }
        if (tk.jumps != jumps_seen) {
            jumps_seen = tk.jumps;
            if (state == S_RUN) { st.resyncs++; if (vlocked) st.resync_vl++; }
            // A ring-grid re-base only shifts sample indices: keep the line and field lock.
            dg_post = 1;
            if (state == S_RUN && vlocked) {
                acq_last = -1;
            } else if (state != S_RING) {
                state = S_ACQ;
                vlocked = 0;
                g_vsync_locked = 0;
                acq_last = -1;
            }
        }
        if (now - tk.t_last_start > 50000) {
            st.stalls++;
            if (state != S_RING) { st.resyncs++; if (vlocked) st.resync_vl++; }
            state = S_RING;
            vlocked = 0;
            g_vsync_locked = 0;
            trk_reset(&tk);
            if (g_field && g_sc_on) { scanned = 1; g_have_video = 0; scan_step(&tk, cbuf, afm, Lnom); }
            continue;
        }
        if (g_field && g_sc_on) {
            scanned = 1; g_have_video = 0; state = S_RING; vlocked = 0; snow = 0; relock = 0; fd_cap = 0;
            g_fq_head = g_fq_n = 0;
            scan_step(&tk, cbuf, afm, Lnom);
            continue;
        }
        if (scanned) { scanned = 0; L_good = 0; chan_seen = g_chan_idx; }
        int64_t amax = g_sh.on ? g_sh.rmax : tk.a_cmax;
        if (state == S_RING) {
            if (amax < 0) continue;
            state = S_ACQ;
            acq_tries = 0;
            sav_ok = 0;                   // the slot numbering starts over
        }
        if (g_field) g_have_video = state == S_RUN && vlocked && !snow;
        if (g_field && state == S_RUN) {
            if (relock && vlocked) {      // field sync found: locked again
                relock = 0; snow = 0; q_n = q_ok = 0; q_pct = 100; v_dis = 1; t_vhit = now;
                g_sn_relock_ok++; g_sn_relock_us += now - t_relock;
            } else if (relock && now - t_relock > 120000) {
                FLY_RESUME(amax);
            } else if (!relock && !snow && !fd_cap && q_pct > 50 && now - t_vhit > 1000000) {
                // Lines are good but no field sync where it should be: the picture sits at the wrong height.
                FLY_SAVE(); vlocked = 0; bad_run = 0; relock = 1; t_relock = t_vhit = now; g_sn_vfix++;
            } else if (!relock && snow && !fd_cap && now - t_bg > 10000 && amax > acq_last) {
                // Look for a real sync while nothing is being captured. In pure noise this never matched (3,700 tries).
                t_bg = now; acq_last = amax; g_sn_bg++;
                int tip = 0; int64_t per = 0;
                int64_t e = fast_acquire_h(&tk, amax, cbuf, afm, &tip, &per, Lnom);
                trk_poll(&tk);
                if (e >= 0) std_vote(per);
                if (e >= 0) {
                    int64_t d = ((e << 16) - P) % L;
                    if (d > L / 2) d -= L;
                    if (d < -L / 2) d += L;
                    if (d < (12LL << 16) && d > -(12LL << 16) && now - t_vhit < 1000000) g_sn_match++;
                    else {
                        FLY_SAVE();
                        P = e << 16; Lc = 0; vlocked = 0; bad_run = 0; tip_s = tip;
                        L = L_good ? L_good : Lnom;
                        if (!L_good && per >= Lnom - Lnom / 500 && per <= Lnom + Lnom / 500) L = per;
                        fd_new = 1; fd_cnt = 0; fd_bp_sum = fd_sh_sum = 0;
                        relock = 1; t_relock = now; g_sn_relock++;
                    }
                }
            }
        }
        if (state == S_ACQ) {
            if (amax < 0 || amax == acq_last) continue;
            acq_last = amax;
            int tip = 0;
            int64_t period_q16 = 0;
            int64_t e = fast_acquire_h(&tk, amax, cbuf, afm, &tip, &period_q16, Lnom);
            if (e < 0) {
                st.hacq_fail++;
                if (g_field && ++acq_tries >= 12) FLY_RESUME(amax);
                continue;
            }
            st.hacq_ok++;
            std_vote(period_q16);
            if (g_field) { relock = 1; t_relock = now; vlocked = 0; fd_new = 1; g_sn_relock++; }
            P = e << 16;
            L = Lnom;
            // Trust a sane measured period: the PLL would get there too, only 200x slower.
            if (period_q16 > 0 && g_force_L <= 0.0) {
                // Within 1% of nominal: real cameras are a little off.
                int64_t lo = Lnom - Lnom / (g_field ? 500 : 100), hi = Lnom + Lnom / (g_field ? 500 : 100);
                if (period_q16 >= lo && period_q16 <= hi) {
                    L = period_q16;
                    st.period_seeded++;
                }
            }
            if (g_field && L_good) L = L_good;
            Lc = 0;
            tip_s = tip;
            bad_run = 0;
            wd_meas = st.measured;
            wd_mok = st.mok;
            state = S_RUN;
            continue;
        }

        for (;;) {
            int64_t sp = P >> 16;
            int64_t ws = sp - (FW_PRE + 1);
            int64_t acmax = g_sh.on ? g_sh.rmax : tk.a_cmax;
            if ((ws + FW_IN - 1) / DECIM_SAMPLES > acmax) break;

            enum { A_SKIP, A_MEAS, A_VCHK, A_PAIR, A_RENDER } act = A_SKIP;
            int fl = 0, row = -1;
            if (vlocked) {
                int64_t d = (Lc - Lc3 + 2) % G->frame_lines;
                if (d < 0) d += G->frame_lines;
                fl = (int)d + 1;
                // V-sync spans 3 lines: the first hit in the window confirms the field.
                if (fl == G->v_a - 1) v_a_found = 0;
                if (fl == G->v_b - 1) v_b_found = 0;
                if (fl == G->v_a + 7 && !v_a_found) st.vchecks_bad++;
                if (fl == G->v_b + 7 && !v_b_found) st.vchecks_bad++;
                int vwin_a = fl >= G->v_a - 1 && fl <= G->v_a + 6;
                int vwin_b = fl >= G->v_b - 1 && fl <= G->v_b + 6;
                // Push one line after the V checks (313, 3) so the ~2 ms push never makes them late.
                if ((fl == G->v_b + 1 || fl == G->v_a + 1) && Lc != Lc_pushed) {
                    Lc_pushed = Lc;
                    cand_field = 0;
                    if (g_field) {
                        fid++;
                        have_pair = 0;
                        th_init = 0;
                        if (fl == G->v_a + 1 && !G->ntsc) v_odd = -v_odd;
                    } else if (g_steady) {
                        int do_present = ((fid & 1) == 0);
                        if (do_present) {
                            steady_render_frame(dc, &tk, fid);
                            g_push_fid = fid;
                            fast_push(dc, &tk);
                            frames_win++;
                            t_last_push = now_us64();
                            late_run = 0;
                            // Fast-forward P/Lc past lines that aged out during the ~13 ms render
                            // without tripping late_run or losing exact V-sync frame alignment.
                            trk_poll(&tk);
                            if (tk.have_ref) {
                                int64_t min_s = ((now_us64() - tk.t_ref - 2200) / 1000) * DECIM_SAMPLES;
                                int64_t cur_s = (P >> 16);
                                if (min_s > cur_s) {
                                    int64_t skip_n = ((min_s - cur_s) << 16) / L;
                                    if (skip_n > 0 && skip_n < 280) {
                                        P += skip_n * L;
                                        Lc += skip_n;
                                        dg_post = 1;
                                    }
                                }
                            }
                        }
                        fid++;
                        trk_poll(&tk);
                        have_pair = 0;
                        th_init = 0;
                        if (fl == G->v_a + 1 && !G->ntsc) v_odd = -v_odd;
                    } else {
                        // Bob already covers every row from the decoded line below it, so a
                        // missed row simply keeps the previous field instead of a fill pass.
                        if (g_prog288 && g_small_win) {
                            fast_fill_288p(dc, fid);
                        } else if (g_native) {
                            fast_fill_field(dc, 0, fid);
                            fast_fill_field(dc, 1, fid);
                        } else if (!g_view_bob) {
                            fast_fill_field(dc, fl == G->v_b + 1 ? 0 : 1, fid);
                        } else {
                            /* Only fill truly blank rows (!g_row_valid[r]) once on startup: 0 us/frame in steady state */
                            int par = (fl == G->v_b + 1) ? 0 : 1;
                            for (int r = par; r < g_img_h; r += 2) {
                                if (g_row_valid[r]) continue;
                                int up = (r >= 2 && g_row_valid[r - 2]);
                                int dn = (r + 2 < g_img_h && g_row_valid[r + 2]);
                                if (up && dn) {
                                    avg_rows(g_fillrow, g_img[r - 2], g_img[r + 2]);
                                    memcpy(g_img[r], g_fillrow, IMG_W * 4);
                                    g_row_valid[r] = 1;
                                    fast_blit_src(dc, g_fillrow, r, r + 1);
                                    g_fill_avg++;
                                } else if (up || dn) {
                                    int src_r = up ? r - 2 : r + 2;
                                    memcpy(g_img[r], g_img[src_r], IMG_W * 4);
                                    g_row_valid[r] = 1;
                                    fast_blit_src(dc, g_img[src_r], r, r + 1);
                                    g_fill_prev++;
                                }
                            }
                        }
                        fid++;
                        g_push_fid = fid - 1;
                        fast_push(dc, &tk);
                        frames_win++;
                        t_last_push = now_us64();
                        trk_poll(&tk);
                        have_pair = 0;
                        th_init = 0;
                        // 625 lines/frame: the V-switch of odd lines flips every frame. NTSC has none.
                        if (fl == G->v_a + 1 && !G->ntsc) v_odd = -v_odd;
                    }
                }
                if (g_prog288) {
                    // True 288p progressive: BOTH fields render all 288 rows (0..287).
                    if (fl >= G->f1_a && fl <= G->f1_b) {
                        act = A_RENDER; row = fl - G->f1_a;
                    } else if (fl >= G->f2_a && fl <= G->f2_b) {
                        act = A_RENDER; row = fl - G->f2_a;
                    } else if (!G->ntsc && (fl == G->pair_a || fl == G->pair_b ||
                                          fl == G->pair_c || fl == G->pair_d)) act = A_PAIR;
                    if (act == A_RENDER && (row < 0 || row >= g_img_h)) act = A_SKIP;
                } else if (g_native) {
                    // True 2x weave: field 1 onto even, field 2 onto odd rows.
                    if (fl >= G->f1_a && fl <= G->f1_b) {
                        act = A_RENDER; row = 2 * (fl - G->f1_a);
                    } else if (fl >= G->f2_a && fl <= G->f2_b) {
                        act = A_RENDER; row = 2 * (fl - G->f2_a) + 1;
                    } else if (!G->ntsc && (fl == G->pair_a || fl == G->pair_b ||
                                          fl == G->pair_c || fl == G->pair_d)) act = A_PAIR;
                    if (act == A_RENDER && (row < 0 || row >= g_img_h)) act = A_SKIP;
                } else if (fl & 1) {
                    if (fl >= G->f1_a && fl <= G->f1_b) { act = A_RENDER; row = fl - G->f1_row0; }
                    else if (fl >= G->f2_a && fl <= G->f2_b) { act = A_RENDER; row = fl - G->f2_row0; }
                    else if (!G->ntsc && (fl == G->pair_a || fl == G->pair_b)) act = A_PAIR;
                } else if (!G->ntsc && (fl == G->pair_c || fl == G->pair_d)) {
                    act = A_PAIR;
                }
                if (g_field) {
                    if (fl == G->f1_a) {
                        // Start a picture only if the previous one is nearly drawn; else sit this one out.
                        fd_cap = g_fq_n < FQ_N - 300;
                        if (fd_cap) {
                            fq_mark(FQ_START);
                            if (fd_cnt >= 64 && !(snow && q_pct < 25)) {      // never learn levels from noise
                                int nb = (int)(fd_bp_sum / fd_cnt), nh = (int)(fd_sh_sum / fd_cnt);
                                if (fd_new || !fd_sh || abs(nb - fd_bp) > 1500 || abs(nh - fd_sh) > 1500) { fd_bp = nb; fd_sh = nh; }
                                else { fd_bp += (nb - fd_bp) / 4; fd_sh += (nh - fd_sh) / 4; }
                            }
                            if (fd_cnt >= 64) fd_new = 0;
                            fd_bp_sum = fd_sh_sum = 0; fd_cnt = 0;
                            // Gone: no black level to go by, so put the noise at a dark grey, without colour.
                            pic_mono = snow && q_pct < 20;      // noise alone passes ~10 %
                            pic_bp = (pic_mono || !fd_sh) && snow ? -6500 : (fd_sh ? fd_bp : bp_s);
                            if (g_fq_n) {
                                fq_ent_t *st = &g_fq[(g_fq_head + g_fq_n - 1) % FQ_N];
                                if (st->kind == FQ_START) st->row = pic_mono;
                            }
                            if (snow) g_sn_pics++;
                            if (pic_mono) g_sn_gone++;
                        } else g_fd_busy++;
                    }
                    if (fl == G->f1_b + 1 && fd_cap) { fq_mark(FQ_END); fd_cap = 0; }
                    if (act == A_RENDER && (!fd_cap || fl > G->f1_b)) act = A_SKIP;
                    if (act == A_RENDER && g_fq_n >= FQ_N - 2) { g_fd_drop++; act = A_SKIP; }
                }
                if (!g_field && act == A_RENDER && (!g_native || g_budget > 0)) {
                    int nf = (g_native || g_prog288) ? (G->f1_b - G->f1_a + 1)
                                                     : (G->f1_b - G->f1_a + 1) / 2;
                    if (nf < 1) nf = 1;
                    int def_b = g_steady ? (G->ntsc ? 180 : 208) : ((g_prog288 && g_kmod_ring) ? (g_small_win ? 180 : (G->ntsc ? 120 : 144)) : (g_prog288 ? 120 : nf));
                    int budget = g_budget > 0 ? g_budget : def_b;
                    if (budget > nf) budget = nf;
                    if (g_prog288 && !g_small_win && !g_steady && g_budget == 0) {
                        // Clean even/odd alternating 288p: every row refreshes every 40 ms with zero V-blank stall.
                        if ((row & 1) != (fid & 1)) act = A_SKIP;
                    } else if (budget < nf) {
                        int phase = (int)(((uint32_t)fid * 53u) % (uint32_t)nf);
                        int sel = ((cand_field * budget + phase) % nf) < budget;
                        if (!sel) act = A_SKIP;
                    }
                    cand_field++;
                }
                if (act == A_SKIP && ((vwin_a && !v_a_found) || (vwin_b && !v_b_found)))
                    act = A_VCHK;
            } else {
                // H-locked, field map unknown: inspect every line, NTSC has only 1-3 broad lines per field.
                act = A_MEAS;
            }
            st.act_n[act]++;

            // Slot a is rewritten when subframe a+3 starts: skip windows that would be overwritten mid-copy.
            int doomed_us = g_kmod_ring ? 45 : DOOMED_US;
            int late_lim = g_steady ? 900 : 300;
            if ((act == A_RENDER || act == A_MEAS) && !g_sh.on && tk.have_ref &&
                now_us64() + doomed_us > tk.t_ref + (ws / DECIM_SAMPLES + 3) * 1000) {
                st.doomed++;
                act = A_SKIP;
                if (g_field && vlocked && late_run >= 40) {     // behind the DMA: move on by whole lines, keep the timing
                    late_run = 0; FLY_SAVE(); { int s_ = snow; FLY_RESUME(tk.a_cmax); snow = s_; g_sn_flywheel--; } break;
                }
                if (++late_run > late_lim) { late_run = 0; st.late_reacq++; state = S_ACQ; vlocked = 0; g_vsync_locked = 0; break; }
            }
            if (act != A_SKIP) {
                int prof = ((st.measured & 7) == 0);
                lfm = (g_field && act == A_RENDER) ? g_fq_fm[fq_tail()] : lfm_buf;
                int64_t t0 = prof ? now_us64() : 0;
                int r0 = -1, r1 = -1;
                g_where = 5;
                const int16_t *iq = trk_direct(&tk, ws, FW_IN, &r0, &r1);
                int is_direct_kmod = (iq != NULL && g_kmod_ring != NULL);
                if (!iq) iq = trk_copy(&tk, ws, FW_IN, cbuf, &r0, &r1);
                if (!iq) {
                    if (!g_sh.on && ws / DECIM_SAMPLES < tk.a_cmax - 1) {
                        st.lost_late++;
                        // 300 late lines in a row (~40 ms): stuck behind the DMA, re-acquire.
                        if (++late_run > 300) { late_run = 0; st.late_reacq++; state = S_ACQ; vlocked = 0; g_vsync_locked = 0; break; }
                    } else { st.gap++; dg_post = 1; }
                    goto next_line;
                }
                late_run = 0;
                int64_t t1 = prof ? now_us64() : 0;
                // Check the raw copy before spending ~21 us on FM: drops overwritten and empty slots cheaply.
                if (!g_field) trk_poll(&tk);      // -field checks once, after FM (below)
                if (!trk_intact(&tk, r0) || !trk_intact(&tk, r1) || !sim_direct_ok()) {
                    st.stale++;
                    goto next_line;
                }
                int32_t asum = 0;
                const int step = 64 * (tk.bps / 2);
                int na = 0;
                for (int k = 0; k < FW_IN * (tk.bps / 2); k += step, na++)
                    asum += abs(iq[k]) + abs(iq[k + 1]);
                int is_clipped = (int64_t)asum * 10000 > (int64_t)clip_sum_thr * 12732 * na;
                int line_rms = (na > 0) ? (int)((int64_t)(asum / na) * 10000 / 12732) : 0;
                int squelch_thr = (g_squelch >= 0) ? g_squelch : ((g_steady && !g_sim_file) ? 450 : 5);
                if (line_rms < (snow ? 1 : squelch_thr)) {
                    int age = (r0 >= 0) ? (int)(tk.a_cmax - tk.sl[r0].a) : 3;
                    st.noise_age[age < 0 ? 0 : (age > 2 ? 3 : age)]++;
                    st.noise++;
                    goto next_line;
                }
                st.measured++;
                g_last_rms = (float)line_rms;
                int trimmed = (!dg_post && vlocked && act == A_RENDER && !g_dump_lines);
                if (trimmed) {
                    const int trim = 64; /* keeps -32..+964 around sp, saves 64 FM samples/line */
                    if (tk.bps == 4) fi_fm_1x(iq + trim * 2, lfm + trim, FW_N - trim);
                    else fi_fm_2x(iq + trim * 4, lfm + trim, FW_N - trim);
                } else {
                    if (tk.bps == 4) fi_fm_1x(iq, lfm, FW_N);
                    else fi_fm_2x(iq, lfm, FW_N);
                }
                if (g_field) trk_poll(&tk);
                if ((is_direct_kmod || g_field) && (!trk_intact(&tk, r0) || !trk_intact(&tk, r1))) {
                    st.stale++;
                    goto next_line;
                }
                int64_t t2 = prof ? now_us64() : 0;

                fi_meas_t m;
                int ok = fi_measure(lfm + FW_PRE, &m);
                int okl = ok && m.edge >= -16 && m.edge <= 16;
                // A broad NTSC sync line can pass as a normal h-sync. All three thirds near the tip: not a picture line.
                int vbroad = 0;
                if (g_ntsc) {
                    const int16_t *v0 = lfm + FW_PRE;
                    int vmid = (tip_s + bp_s) >> 1;
                    // Cheap prefilter: a broad sync line is already at the tip at the predicted line start.
                    int vpre = 0;
                    for (int k = 0; k < 8; k++) vpre += v0[k];
                    if (vpre / 8 < vmid) {
                        int32_t va = 0, vm = 0, vb = 0;
                        for (int k = 150; k < 214; k++) va += v0[k];
                        for (int k = 400; k < 464; k++) vm += v0[k];
                        for (int k = 650; k < 714; k++) vb += v0[k];
                        if (va / 64 < vmid && vm / 64 < vmid && vb / 64 < vmid) {
                            vbroad = 1;
                            okl = 0;
                        }
                    }
                }
                int eoff = 0;
                // Noise passes fi_measure now and then. Once the levels are known, a sync has to fit them.
                if (g_field && okl && !relock && fd_sh && !fd_new && (abs(m.sync_h - fd_sh) > fd_sh / 3 || abs(m.bp - fd_bp) > 2500)) okl = 0;
                // A gap or noise can shift the phase by tens of samples: find the sync on the whole line and measure again there.
                if (!okl && vlocked && (act == A_RENDER || act == A_PAIR) && (!g_field || (!snow && q_pct > 70 && bad_run < 8))) {
                    if (trimmed) {
                        if (tk.bps == 4) fi_fm_1x(iq, lfm, 72);
                        else fi_fm_2x(iq, lfm, 72);
                    }
                    int off = find_sync_off(lfm, tip_s, bp_s);
                    if (off != 0 && off >= -80 && off <= 64) {
                        fi_meas_t m2;
                        if (fi_measure(lfm + FW_PRE + off, &m2) && m2.edge >= -16 && m2.edge <= 16) {
                            m = m2;
                            eoff = off;
                            okl = 1;
                            st.dg_wide++;
                        }
                    }
                }
                int64_t t3 = prof ? now_us64() : 0;
                if (g_field && act == A_RENDER) {
                    q_ok += okl;
                    if (++q_n >= 256) {
                        q_pct = q_ok * 100 / q_n; q_n = q_ok = 0;
                        if (q_pct > 90 && !snow) L_good = L_good ? L_good + (L - L_good) / 8 : L;
                        if (q_pct < 35) snow = 1;                                    // keep drawing, start searching
                        else if (snow && q_pct > 50 && now_us64() - t_vhit < 100000) snow = 0;
                    }
                }
                if (g_dump_lines && g_dump_lines_cnt < g_dump_lines_max && act == A_RENDER) {
                    int fd = open(g_dump_lines, O_WRONLY | O_CREAT | O_APPEND, 0644);
                    if (fd >= 0) {
                        int32_t h[12] = { 0x534C4E32, act, fl, okl, m.edge, m.sync_h, (int)state, vlocked,
                                          (int32_t)sp, (int32_t)(L >> 16), eoff, 0 };
                        ssize_t w = write(fd, h, sizeof(h));
                        w = write(fd, lfm, FW_N * sizeof(int16_t));
                        (void)w;
                        close(fd);
                        g_dump_lines_cnt++;
                    }
                }
                if (okl) {
                    st.mok++;
                    if (m.edge >= -12 && m.edge <= 12) st.edge_hist[m.edge + 12]++;
                } else if (!m.edge_found) {
                    st.fail_noedge++;
                } else if (m.sync_h < FI_SYNCH_MIN || m.sync_h > FI_SYNCH_MAX) {
                    st.fail_synch++;
                } else {
                    st.fail_edgeout++;
                }
                // Line 313 starts with a 2.35 us equalizing pulse that fi_measure sometimes accepts as a normal sync.
                if (act != A_VCHK && okl) {
                    int steady_bad_line = 0;
                    if (g_steady && act == A_RENDER && vlocked && st.rendered > 100) {
                        int sh_lim = synch_s / 2;
                        if (sh_lim < 2200) sh_lim = 2200;
                        if (abs(m.sync_h - synch_s) > sh_lim || abs(m.bp - bp_s) > 2500) {
                            steady_bad_line = 1;
                            g_steady_syncbad++;
                        }
                    }
                    // Phase-only PLL: the camera's line clock is fixed, and a free-running frequency estimate lost the lock.
                    int64_t err = ((sp + eoff + m.edge) << 16) - P;
                    // Ignore jitter under 3 samples: following every edge makes the picture wobble.
                    const int64_t dead = 1LL << 16;
                    if (dg_post && !snow) {
                        P += err;
                        st.dg_snap++;
                    } else if (eoff) {
                        P += err >> 3;   // wide-search recovery: soft, a false sync must not jump the PLL
                    } else if (err > dead) {
                        P += (err - dead) >> 4;
                    } else if (err < -dead) {
                        P += (err + dead) >> 4;
                    } else {
                        P += err >> 6;   // narrow centre trim
                    }
                    // Very slow frequency trim with a tight clamp. The phase loop does the tracking.
                    if (g_force_L <= 0.0 && !snow && (err > dead || err < -dead)) {
                        L += err >> 14;   // only large, persistent phase drift trims the line clock
                        int64_t lim = Lnom >> 6;             // +-1.56 % (camera timing tolerance)
                        if (L > Lnom + lim) L = Lnom + lim;
                        if (L < Lnom - lim) L = Lnom - lim;
                    }
                    tip_s += (m.sync - tip_s) >> 4;
                    bp_s += (m.bp - bp_s) >> 4;
                    synch_s += (m.sync_h - synch_s) >> 4;
                    bad_run = 0;
                    dg_post = 0;
                    if (act == A_MEAS || eoff || steady_bad_line) goto next_line;
                } else {
                    // V-blank line: classify by half-lines (A = first half at sync level, B = second half).
                    const int16_t *f0 = lfm + FW_PRE;
                    int32_t sa = 0, sb = 0;
                    for (int k = 150; k < 400; k++) sa += f0[k];
                    for (int k = 650; k < 890; k++) sb += f0[k];
                    int mid = (tip_s + bp_s) >> 1;
                    int lvl_a = sa / 250, lvl_b = sb / 240;
                    // A real field sync line has one half at the tip and the other at blanking. Dark picture lines do not.
                    const int vband = 1800;
                    int a_tip = abs(lvl_a - tip_s) < vband, a_bp = abs(lvl_a - bp_s) < vband;
                    int b_tip = abs(lvl_b - tip_s) < vband, b_bp = abs(lvl_b - bp_s) < vband;
                    int A = a_tip && b_bp, B = a_bp && b_tip;
                    int kind = A ? 1 : (B ? 2 : 0);
                    // NTSC field sync is broad, so the half test cannot tell A from B: decide by the V window it is in.
                    if (g_ntsc) {
                        int broad = vbroad || ((lvl_a < mid) && (lvl_b < mid));
                        int in_a = fl >= G->v_a - 1 && fl <= G->v_a + 6;
                        int in_b = fl >= G->v_b - 1 && fl <= G->v_b + 6;
                        if (broad) {
                            if (g_fast_dbg) {
                                static int bdbg;
                                if (bdbg < 24) printf("VBROAD fl=%d vl=%d a=%d..%d b=%d..%d\n",
                                                      fl, vlocked, G->v_a - 1, G->v_a + 6,
                                                      G->v_b - 1, G->v_b + 6);
                                bdbg++;
                            }
                            if (!vlocked) {
                                // Frame phase unknown yet: take the first broad line as field A, the next one 260 lines later confirms B.
                                kind = 1;
                            } else if (in_a || in_b) {
                                kind = in_a ? 1 : 2;
                            }
                        }
                    }
                    if (g_fast_dbg && kind) {
                        static int dbg_n;
                        if (dbg_n < 12) {
                            dbg_n++;
                            printf("VCHK %s fl=%d Lc=%lld | tip=%d bp=%d sa=%d sb=%d\n",
                                   kind == 1 ? "A" : "B", fl, (long long)Lc, tip_s, bp_s, lvl_a, lvl_b);
                        }
                    }
                    // Correct only large errors: the detector may fire on any of the 3 sync lines, and 1-3 lines off is harmless.
                    if (g_field && vlocked && act != A_VCHK) kind = 0;
                    if (g_field && vlocked && kind) {
                        // Weak signal: one odd hit must not move the picture; two alike in a row may.
                        int ve = kind == 1 ? fl - G->v_a : fl - G->v_b;
                        if (ve > G->frame_lines / 2) ve -= G->frame_lines;
                        if (ve < -G->frame_lines / 2) ve += G->frame_lines;
                        if (abs(ve) < 4) t_vhit = now_us64();
                        else if (ve != verr_prev || snow) { if (kind == 1) v_a_found = 1; else v_b_found = 1; kind = 0; }
                        verr_prev = ve;
                    }
                    if (kind == 1) {                            // field V-sync A
                        int first = !v_a_found;
                        v_a_found = 1;
                        if (!vlocked) { Lc3 = Lc; vlocked = 1; st.vlocks++; }
                        else if (first) {
                            int err = fl - G->v_a;
                            if (err > G->frame_lines / 2) err -= G->frame_lines;
                            if (err < -G->frame_lines / 2) err += G->frame_lines;
                            if ((err >= 4 || err <= -4) && err <= 12 && err >= -12) { Lc3 += err; st.vchk_fix++; }
                            st.vchecks_ok++;
                        }
                    } else if (kind == 2) {                     // field V-sync B
                        int first = !v_b_found;
                        v_b_found = 1;
                        if (!vlocked) { Lc3 = Lc - G->v_span; vlocked = 1; st.vlocks++; }
                        else if (first) {
                            int err = fl - G->v_b;
                            if (err > G->frame_lines / 2) err -= G->frame_lines;
                            if (err < -G->frame_lines / 2) err += G->frame_lines;
                            if ((err >= 4 || err <= -4) && err <= 12 && err >= -12) { Lc3 += err; st.vchk_fix++; }
                            st.vchecks_ok++;
                        }
                    }
                    if (act == A_RENDER || act == A_PAIR) {
                        st.bad++;
                        // Re-acquire after 600 bad lines (~38 ms). 240 caused constant churn.
                        if (g_field && !relock) { bad_run++; if (act == A_RENDER) goto field_line; goto next_line; }
                        if (++bad_run > 600) { st.dg_reacq++; state = S_ACQ; vlocked = 0; g_vsync_locked = 0; break; }
                    }
                    if (!vlocked && ++bad_run > 60) {
                        if (g_field) FLY_RESUME(tk.a_cmax); else state = S_ACQ;
                        break;
                    }
                    goto next_line;
                }
                g_vsync_locked = vlocked && !snow;
            field_line:;
                    int64_t sr = (P + 0x8000) >> 16;
                    int er = (int)(sr - sp);
                    if (er < -16) er = -16;
                    if (er > 16) er = 16;
                    sr = sp + er;
                uint16_t brel = fi_atan2(m.bur_s, m.bur_c);
                uint16_t babs = (uint16_t)(brel - sc_phase_bam(sp + m.edge));

                if (act == A_PAIR) {
                    if (fl == 23 || fl == 336) { th_pair = babs; have_pair = 1; }
                    else if (have_pair) {
                        int dphi = wrap16((int)babs - (int)th_pair);
                        // dphi in (-125,-55) deg -> v(earlier) = +1; (55,125) -> -1
                        int ve = 0;
                        if (dphi < -10012 && dphi > -22756) ve = 1;
                        else if (dphi > 10012 && dphi < 22756) ve = -1;
                        if (ve) {
                            int vn = (fl == 24) ? ve : -ve;
                            // one noisy burst pair must not flip the colours of a whole field
                            if (g_field && v_odd != 0 && vn != v_odd && ++v_dis < 2) goto next_line;
                            v_dis = 0;
                            v_odd = vn;
                            st.vpair_ok++;
                        } else {
                            st.vpair_bad++;
                        }
                    }
                    goto next_line;
                }

                {
                    fi_line_t lp;
                    lp.black = bp_s;
                    lp.gain_q16 = fi_gain_q16(synch_s > 2000 ? synch_s : 2000);
                    lp.clipped = is_clipped;
                    lp.yuv_out = g_yuv_out;
                    lp.uv_line = 0;
                    lp.v_sign = 0;
                    lp.rot_c = 16384;
                    lp.rot_s = 0;
                    int v_line = G->ntsc ? v_odd : ((fl & 1) ? v_odd : -v_odd);
                    int colour = g_color_mode && !is_clipped && v_odd != 0;
                    if (g_field && !okl) {
                        lp.v_sign = colour && !pic_mono && !G->ntsc ? v_line : 0;     // phase comes from the good lines around it
                    } else if (colour) {
                        // PAL: remove the +-135 deg burst alternation before tracking the phase.
                        int b = G->ntsc ? (int)babs : (int)(uint16_t)(babs + BAM_135 * v_line);
                        if (!th_init) { th_s = b; th_d = 0; th_init = 1; }
                        else if (g_steady) {
                            // Weak signal: no frequency drift and clamped burst steps, or the hues rotate.
                            int e2 = wrap16(b - th_s);
                            if (abs(e2) < 9000) th_s = (uint16_t)(th_s + (e2 >> 3));
                            else                th_s = (uint16_t)(th_s + (e2 >> 5));
                        } else {
                            int pred = th_s + th_d;
                            int e2 = wrap16(b - pred);
                            if (abs(e2) < 9000) {
                                th_s = (uint16_t)(pred + (e2 >> 2));
                                th_d += e2 >> 5;
                            } else {
                                th_s = (uint16_t)(pred + (e2 >> 5));
                            }
                        }
                        lp.v_sign = v_line;
                        uint16_t rot;
                        if (G->ntsc) {
                            uint16_t brel_s = (uint16_t)(th_s + sc_phase_bam(sr));
                            rot = (uint16_t)(32768 - (int)brel_s);
                        } else {
                            // Since th_s = brel - sc_phase + 135*v_line, rot = -135*v_line - brel = -(th_s + sc_phase)
                            rot = (uint16_t)(-(int)th_s - (int)sc_phase_bam(sr));
                        }
                        fi_sincos_q14(rot, &lp.rot_c, &lp.rot_s);
                        st.colour_lines++;
                    }
                    if (is_clipped) st.clipped++;
                    if (g_field) {
                        if (okl) { fd_bp_sum += m.bp; fd_sh_sum += m.sync_h; fd_cnt++; }
                        else g_sn_lines++;
                        lp.black = pic_bp;
                        if (pic_mono) lp.v_sign = 0;
                        lp.gain_q16 = fi_gain_q16((fd_sh ? fd_sh : synch_s) * 233 / 215);   // white = 7/3 sync
                        fq_ent_t *qe = &g_fq[fq_tail()];
                        qe->kind = FQ_LINE; qe->bad = !okl; qe->row = row; qe->er = er; qe->lp = lp; qe->b = (uint16_t)(babs + BAM_135 * v_line); qe->sr = sr;
                        g_fq_n++;
                        if (g_fq_n > g_fq_max) g_fq_max = g_fq_n;
                        st.rendered++;
                        rendered_win++;
                        if (prof) { st.us_copy += t1 - t0; st.us_fm += t2 - t1; st.us_meas += t3 - t2; st.prof_n++; }
                        goto next_line;
                    }
                    uint32_t *dst = g_img[row];
                    if (is_clipped && g_color_mode && g_row_valid[row]) {
                        fi_render(lfm + FW_PRE + er, lumrow, &lp);
                        if (g_yuv_out) merge_luma_keep_chroma_nv12(dst, lumrow);
                        else merge_luma_keep_chroma(dst, lumrow);
                    } else {
                        fi_render(lfm + FW_PRE + er, dst, &lp);
                        if (!G->ntsc && g_yuv_out && colour && row > 0 && g_row_valid[row - 1]) {
                            pal_1h_chroma_nv12(dst, g_img[row - 1]);
                        }
                    }
                    if (g_steady && row < IMG_H) {
                        int hf = row_hf_score(dst);
                        int is_snow = (g_row_valid[row] && hf > 24 && hf > g_steady_hf_s * 3);
                        int bad_col = (g_color_mode && !G->ntsc && v_odd == 0 && g_row_valid[row]);
                        if (is_snow || bad_col) {
                            g_steady_snow++;
                        } else {
                            g_steady_hf_s += (hf - g_steady_hf_s) >> 4;
                            if (g_steady_hf_s < 4) g_steady_hf_s = 4;
                            g_row_valid[row] = 1;
                            g_row_fid[row] = fid;
                            if (!G->ntsc && g_color_mode && row > 0 && g_row_fid[row - 1] == fid) {
                                pal_1h_chroma_bgra(g_clean[row], dst, g_img[row - 1]);
                            } else {
                                memcpy(g_clean[row], dst, IMG_W * 4);
                            }
                        }
                    } else {
                        g_row_valid[row] = 1;
                        g_row_fid[row] = fid;
                    }
                    trk_poll(&tk);
                    int64_t t4 = prof ? now_us64() : 0;
                    if (!g_steady) {
                        if (g_prog288 && !G->ntsc && colour && !g_yuv_out && row > 0 && g_row_valid[row - 1]) {
                            pal_1h_chroma_bgra(g_vblend_row, dst, g_img[row - 1]);
                            fast_blit_src(dc, g_vblend_row, row, row);
                        } else {
                            fast_blit_row(dc, row);
                        }
                    }
                    st.rendered++;
                    rendered_win++;
                    if (prof) {
                        int64_t t5 = now_us64();
                        st.us_copy += t1 - t0;
                        st.us_fm += t2 - t1;
                        st.us_meas += t3 - t2;
                        st.us_render += t4 - t3;
                        st.us_blit += t5 - t4;
                        st.prof_n++;
                    }
                }
            }
        next_line:
            P += L;
            Lc++;
            if (!(g_field && (act == A_SKIP || act == A_RENDER))) trk_poll(&tk);
        }
        if (g_field && field_step(dc, &tk, fd_cap)) { frames_win++; t_last_push = now_us64(); }
    }

    int64_t run_us = now_us64() - t_start;
    if (dump_ppm) {
        if (g_field && dc->fb_b) save_fb_ppm(dump_ppm, dc->fb_b);   // the picture on screen, not the half-drawn one
        else if (dc->fb) save_fb_ppm(dump_ppm, dc->fb);
        else save_preview_ppm(dump_ppm);
    }
    double rs = run_us * 1e-6;
    printf("FAST run=%.1fs rendered=%ld (%.0f lines/s = %.1f full frames/s) measured=%ld mok=%ld (%.1f%%) "
           "rms=%.0f lost_late=%ld stale=%ld bad=%ld noise=%ld clipped=%ld colour=%ld\n",
           rs, st.rendered, st.rendered / rs, st.rendered / rs / img_h, st.measured, st.mok,
           st.measured ? 100.0 * st.mok / st.measured : 0.0, g_last_rms,
           st.lost_late, st.stale,
           st.bad, st.noise, st.clipped, st.colour_lines);
    printf("FAST acts: skip=%ld meas=%ld vchk=%ld pair=%ld render=%ld\n",
           st.act_n[0], st.act_n[1], st.act_n[2], st.act_n[3], st.act_n[4]);
    printf("FAST lock: vlocks=%ld vcheck ok/bad=%ld/%ld hacq ok/fail=%ld/%ld resyncs=%ld stalls(50ms)=%ld "
           "stall=%.1f%% vpair ok/bad=%ld/%ld pushes=%d (%.1f/s) slot_starts=%lld line_period=%.4f samples\n",
           st.vlocks, st.vchecks_ok, st.vchecks_bad, st.hacq_ok, st.hacq_fail, st.resyncs, st.stalls,
           100.0 * stall_us / run_us, st.vpair_ok, st.vpair_bad, g_fast_pushes, g_fast_pushes / rs,
           (long long)tk.starts, L / 65536.0);
    printf("FAST view: %s, missed rows filled: avg=%ld prev-field=%ld none=%ld | skipped before overwrite=%ld\n",
           g_prog288 ? "288p(progressive+bilinear)" : (g_view_bob ? "smooth(bob)" : "sharp(weave)"),
           g_fill_avg, g_fill_prev, g_fill_none, st.doomed);
    printf("FAST coverage: rows decoded in last field top/mid/bottom=%d/%d/%d (of %d/%d/%d), oldest row=%d fields\n",
           g_cov_top, g_cov_mid, g_cov_bot, g_img_h / 3, g_img_h / 3, g_img_h - 2 * (g_img_h / 3), g_cov_maxage);
    printf("FAST relock: phase snaps=%ld wide-search finds=%ld bad-run re-acquires=%ld late-run re-acquires=%ld\n", st.dg_snap, st.dg_wide, st.dg_reacq, st.late_reacq);
    printf("FAST trk: slot starts=%ld ambiguous=%ld partial=%ld grid_jumps=%ld offgrid=%ld | lines in DMA holes=%ld | push max=%lld us slow(>2ms)=%ld skipped=%ld hud max=%lld us\n",
           tk.starts, tk.ambiguous, tk.partial, tk.jumps, tk.offgrid, st.gap, (long long)g_push_max_us, g_push_slow, g_push_skipped, (long long)g_hud_max_us);
    printf("FAST acq: ok=%ld no_pair=%ld copy=%ld intact=%ld badperiod=%ld\n",
           g_acq_ok, g_acq_nopair, g_acq_copyfail, g_acq_intactfail, g_acq_badper);
    if (g_sh.on)
        printf("SHADOW dma: starts=%ld done=%ld two=%ld full=%ld err=%ld busy=%ld rlat=%.0fus hits=%ld fallback=%ld direct=%ld verify_ok=%ld verify_bad=%ld rmax=%lld\n",
               g_sh.starts, g_sh.dones, g_sh.two, g_sh.full, g_sh.errs, g_sh.busy,
               g_sh.lat_n ? g_sh.lat_sum / (double)g_sh.lat_n : 0.0,
               g_sh.hits, g_sh.fallback, g_sh.direct,
               g_sh.ver_ok, g_sh.ver_bad, (long long)g_sh.rmax);
    if (g_kmod_ring)
        printf("KMOD cached ring: slot_inv=%ld direct_lines=%ld\n", g_kmod_inv_cnt, g_kmod_direct);
    if (g_dtcm_aad0)
        printf("GAPLESS DTCM: state=%s zeroed=%u relocks=%u lock_rms=%.0f gain=0x%02x\n",
               g_gl_state ? "LOCKED" : "HUNT", g_gl_zeroed, g_gl_relocks, g_gl_lock_rms,
               g_dtcm_gain ? ((g_dtcm_gain[0] >> 16) & 0xFF) : 0);
    if (g_steady && g_steady_frames)
        printf("STEADY frames=%ld (%.1f fps) render_avg=%.2fms max=%.2fms glitches=%ld snow=%ld syncbad=%ld hf_s=%d\n",
               g_steady_frames, g_steady_frames / rs,
               (double)g_steady_us_sum / g_steady_frames * 1e-3, g_steady_us_max * 1e-3,
               g_steady_glitches, g_steady_snow, g_steady_syncbad, g_steady_hf_s);
    if (g_field)
        for (int k = 0; k < 6; k++) {
            static const char *wn[6] = { "idle", "draw", "hud", "sync", "push", "capture" };
            printf("FIELD late polls >250us after %-7s n=%ld avg=%.0f max=%lld us\n", wn[k], g_lp_n[k], g_lp_n[k] ? (double)g_lp_sum[k] / g_lp_n[k] : 0.0, (long long)g_lp_max[k]);
        }
    if (g_field)
        printf("FIELD lost while capturing: doomed=%ld late=%ld gap=%ld stale=%ld bad=%ld\n", st.doomed, st.lost_late, st.gap, st.stale, st.bad);
    if (g_field) {
        printf("FIELD level at each gain lock:");
        for (int k = 0; k < g_gl_hist_n; k++) printf(" %d", g_gl_hist[k]);
        printf("\n");
    }
    if (g_field)
        printf("FIELD noise: lines without sync drawn=%ld | pictures without lock=%ld, of these pure static=%ld | flywheel=%ld "
               "search=%ld match=%ld relock tried/ok=%ld/%ld avg=%.0f ms height fixes=%ld | sync ok now=%d%% snow=%d\n",
               g_sn_lines, g_sn_pics, g_sn_gone, g_sn_flywheel, g_sn_bg, g_sn_match, g_sn_relock, g_sn_relock_ok,
               g_sn_relock_ok ? g_sn_relock_us * 1e-3 / g_sn_relock_ok : 0.0, g_sn_vfix, q_pct, snow);
    if (g_field) {
        printf("FIELD noise fill: %ld rows (only without video)\n", g_nb_filled);
        printf("FIELD missing rows by 32-row band, top first:");
        for (int k = 0; k < 9; k++) printf(" %ld", g_fd_miss_band[k]);
        printf("\n");
    }
    if (g_field)
        printf("FIELD tracker: late starts recovered=%ld, banded sync=%s\n", tk.recovered, g_sync_ext ? "yes" : "no");
    if (g_field)
        printf("FIELD pictures=%ld (%.1f/s) short(<280 rows)=%ld missing_rows=%ld busy_skips=%ld queue_drops=%ld queue_max=%d | "
               "draw per row: decode=%.1f blit=%.1f us | black=%d sync_h=%d\n",
               g_fd_pushed, g_fd_pushed / rs, g_fd_short, g_fd_missing, g_fd_busy, g_fd_drop, g_fq_max,
               g_fd_us ? (double)g_fd_us_rend / g_fd_us : 0.0, g_fd_us ? (double)g_fd_us_blit / g_fd_us : 0.0, fd_bp, fd_sh);
    if (st.prof_n)
        printf("FAST per line (us, sampled 1/8): copy=%.1f fm=%.1f measure=%.1f render=%.1f blit=%.1f | "
               "push: sync=%.2f push=%.2f ms\n",
               (double)st.us_copy / st.prof_n, (double)st.us_fm / st.prof_n, (double)st.us_meas / st.prof_n,
               (double)st.us_render / st.prof_n, (double)st.us_blit / st.prof_n,
               g_sync_ms_sum / (g_blit_n ? g_blit_n : 1), g_push_ms_sum / (g_blit_n ? g_blit_n : 1));
    printf("FAST measure fails: noedge=%ld synch=%ld edgeout=%ld | noise slot age 0/1/2/3+=%ld/%ld/%ld/%ld\n",
           st.fail_noedge, st.fail_synch, st.fail_edgeout,
           st.noise_age[0], st.noise_age[1], st.noise_age[2], st.noise_age[3]);
    printf("FAST edge hist (-12..12):");
    for (int k = 0; k < 25; k++) printf(" %d:%d", k - 12, st.edge_hist[k]);
    printf("\n");
    if (g_sh.on) { sh_abort(); g_sh.on = 0; }
    free(cbuf);
    free(afm);
}

// Times the uncached ring read with the same window as trk_copy().
static void bench_ring_copy(const uint8_t *ring) {
    const size_t nb = ((size_t)FW_IN * 4 + 63u) & ~(size_t)63u;
    uint8_t *dst = NULL;
    if (posix_memalign((void **)&dst, 64, nb + 64) != 0) return;
    const uint8_t *src = ring + 0x1000;   // 64 B aligned inside the mapped ring
    const int N = 3000;
    struct { const char *name; void (*fn)(uint8_t *, const uint8_t *, size_t); } v[] = {
        { "1x64B serial", vldm_copy1 },
        { "4x64B MLP",    vldm_copy4 },
    };
    for (unsigned k = 0; k < sizeof(v) / sizeof(v[0]); k++) {
        for (int i = 0; i < 200; i++) v[k].fn(dst, src + (i & 15) * 64, nb);
        double t0 = thread_ms();
        for (int i = 0; i < N; i++) v[k].fn(dst, src + (i & 15) * 64, nb);
        double t1 = thread_ms();
        double us = (t1 - t0) * 1000.0 / N;
        printf("COPY %-14s %6zu B: %6.1f us (%5.1f MB/s)\n", v[k].name, nb, us, nb / us);
    }
    free(dst);
}

static void blit_neon_direct(disp_ctx_t *dc, const uint32_t *src, int r0, int r1) {
    int y0 = g_fy0[r0], y1 = g_fy0[r1] + g_fyn[r1];
    for (int y = y0; y < y1; y++) {
        uint32_t *d = dc->fb + y * FB_W + VIEW_X0;
        for (int sx = 0; sx < IMG_W; sx += 8) {
            uint32x4_t p0 = vld1q_u32(src + sx), p1 = vld1q_u32(src + sx + 4);
            uint32x4x2_t z0 = vzipq_u32(p0, p0), z1 = vzipq_u32(p1, p1);
            vst1q_u32(d + 2 * sx, z0.val[0]);
            vst1q_u32(d + 2 * sx + 4, z0.val[1]);
            vst1q_u32(d + 2 * sx + 8, z1.val[0]);
            vst1q_u32(d + 2 * sx + 12, z1.val[1]);
        }
    }
}

static void bench_888(disp_ctx_t *dc);
static void bench_pldw(disp_ctx_t *dc);
static void run_blitbench(disp_ctx_t *dc) {
    fast_disp_init();
    const int N = 2000;
    double t0, t1;
    for (int r = 0; r < IMG_H; r++) for (int x = 0; x < IMG_W; x++) g_img[r][x] = 0xFF000000u | (uint32_t)(r * 7 + x);
    t0 = thread_ms();
    for (int i = 0; i < N; i++) { int r = (i * 37) % (IMG_H - 1); fast_blit_src(dc, g_img[r], r, r); }
    t1 = thread_ms();
    printf("BLIT memcpy 1 row (~2.8 LCD rows): %.1f us\n", (t1 - t0) * 1000.0 / N);
    t0 = thread_ms();
    for (int i = 0; i < N; i++) { int r = (i * 37) % (IMG_H - 1); fast_blit_src(dc, g_img[r], r, r + 1); }
    t1 = thread_ms();
    printf("BLIT memcpy bob (~5.6 LCD rows): %.1f us\n", (t1 - t0) * 1000.0 / N);
    t0 = thread_ms();
    for (int i = 0; i < N; i++) { int r = (i * 37) % (IMG_H - 1); blit_neon_direct(dc, g_img[r], r, r); }
    t1 = thread_ms();
    printf("BLIT neon direct 1 row: %.1f us\n", (t1 - t0) * 1000.0 / N);
    t0 = thread_ms();
    for (int i = 0; i < N; i++) { int r = (i * 37) % (IMG_H - 1); blit_neon_direct(dc, g_img[r], r, r + 1); }
    t1 = thread_ms();
    printf("BLIT neon direct bob: %.1f us\n", (t1 - t0) * 1000.0 / N);
    t0 = thread_ms();
    for (int i = 0; i < N; i++) { int r = i % (IMG_H - 1); fast_blit_src(dc, g_img[r], r, r + 1); }
    t1 = thread_ms();
    printf("BLIT memcpy bob sequential rows: %.1f us\n", (t1 - t0) * 1000.0 / N);
    bench_888(dc);
    bench_pldw(dc);
    t0 = thread_ms();
    for (int i = 0; i < N; i++) { int r = (i * 37) % (IMG_H - 1); fast_blit_src(dc, g_img[r], r, r); }
    t1 = thread_ms();
    double rd = 0;
    t0 = thread_ms();
    for (int i = 0; i < 20; i++) { volatile uint32_t s = 0; for (int y = 0; y < FB_H; y += 1) s += dc->fb[y * FB_W + (i * 64) % FB_W]; rd += s; }
    t1 = thread_ms();
    printf("FB read 1 word/row x810: %.1f us per pass\n", (t1 - t0) * 1000.0 / 20);
    t0 = thread_ms();
    for (int i = 0; i < 20; i++) memset(dc->fb, i, (size_t)FB_W * FB_H * 4);
    t1 = thread_ms();
    printf("FB memset full 4.67 MB: %.2f ms (%.0f MB/s)\n", (t1 - t0) / 20, 4.6656 * 1000.0 / ((t1 - t0) / 20));
    t0 = thread_ms();
    for (int i = 0; i < 20; i++) cacheflush((long)dc->fb, (long)FB_W * FB_H * 4, 0);
    t1 = thread_ms();
    printf("cacheflush full 4.67 MB (clean): %.2f ms ret=%d\n", (t1 - t0) / 20,
           cacheflush((long)dc->fb, 64, 0));
    {
        double sum = 0;
        int ret = 0;
        for (int i = 0; i < 5; i++) {
            memset(dc->fb, i, (size_t)FB_W * FB_H * 4);
            double f0 = thread_ms();
            ret = cacheflush((long)dc->fb, (long)FB_W * FB_H * 4, 0);
            sum += thread_ms() - f0;
        }
        printf("cacheflush full 4.67 MB (dirty): %.2f ms ret=%d\n", sum / 5, ret);
    }
    t0 = thread_ms();
    for (int i = 0; i < 20; i++) dc->mem_sync(dc->mem_handle, 1);
    t1 = thread_ms();
    printf("mem_sync after nothing written: %.3f ms\n", (t1 - t0) / 20);
    t0 = thread_ms();
    for (int i = 0; i < 20; i++) { fast_blit_src(dc, g_img[5], 5, 5); dc->mem_sync(dc->mem_handle, 1); }
    t1 = thread_ms();
    printf("mem_sync after one row: %.3f ms\n", (t1 - t0) / 20);
    memset(dc->fb, 0, (size_t)FB_W * FB_H * 4);
    dc->mem_sync(dc->mem_handle, 1);
    dc->disp_push(dc->disp_handle, dc->plane_id, dc->fb_desc);
    (void)rd;
}

static void bench_888(disp_ctx_t *dc) {
    const int N = 2000;
    uint8_t *fb8 = (uint8_t *)dc->fb;
    static uint8_t exp3[VIEW_W * 3] __attribute__((aligned(16)));
    double t0 = thread_ms();
    for (int i = 0; i < N; i++) {
        int r = i % (IMG_H - 1);
        const uint32_t *src = g_img[r];
        for (int sx = 0; sx < IMG_W; sx += 8) {
            uint8x8x4_t p = vld4_u8((const uint8_t *)(src + sx));
            uint8x8x2_t b = vzip_u8(p.val[0], p.val[0]), g = vzip_u8(p.val[1], p.val[1]), rr = vzip_u8(p.val[2], p.val[2]);
            uint8x8x3_t o0 = { { b.val[0], g.val[0], rr.val[0] } }, o1 = { { b.val[1], g.val[1], rr.val[1] } };
            vst3_u8(exp3 + sx * 6, o0);
            vst3_u8(exp3 + sx * 6 + 24, o1);
        }
        int y0 = g_fy0[r], y1 = g_fy0[r + 1] + g_fyn[r + 1];
        for (int y = y0; y < y1; y++) memcpy(fb8 + (size_t)y * FB_W * 3 + VIEW_X0 * 3, exp3, VIEW_W * 3);
    }
    double t1 = thread_ms();
    printf("BLIT888 bob sequential: %.1f us\n", (t1 - t0) * 1000.0 / N);
}

static void bench_pldw(disp_ctx_t *dc) {
    const int N = 2000;
    static const int pfs[] = { 0, 128, 256, 512, 1024, 2048 };
    for (unsigned k = 0; k < sizeof(pfs) / sizeof(pfs[0]); k++) {
        double t0 = thread_ms();
        for (int i = 0; i < N; i++) {
            int r = i % (IMG_H - 1);
            const uint32_t *src = g_img[r];
            for (int sx = 0; sx < IMG_W; sx += 4) {
                uint32x4_t p = vld1q_u32(src + sx);
                uint32x4x2_t z = vzipq_u32(p, p);
                vst1q_u32(g_rowexp + sx * 2, z.val[0]);
                vst1q_u32(g_rowexp + sx * 2 + 4, z.val[1]);
            }
            int y0 = g_fy0[r], y1 = g_fy0[r + 1] + g_fyn[r + 1];
            for (int y = y0; y < y1; y++) row_store_pf(dc->fb + y * FB_W + VIEW_X0, g_rowexp, VIEW_W, pfs[k]);
        }
        double t1 = thread_ms();
        printf("BLIT pldw+%d bob sequential: %.1f us\n", pfs[k], (t1 - t0) * 1000.0 / N);
    }
}
