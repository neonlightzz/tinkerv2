# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
"""Makes a looping raw I/Q file (15.36 MSPS int16) with a PAL or NTSC colour test card, for the -sim option.
   python make_test_signal.py pal|ntsc out.bin [noise]      noise: 0 = clean, 1 = noise as strong as the signal"""
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

std, out = sys.argv[1], sys.argv[2]
noise = float(sys.argv[3]) if len(sys.argv) > 3 else 0.02
ntsc = std == 'ntsc'
L = 976.2133333333333 if ntsc else 983.04
lines, frames, rows, first = (525, 2, 240, 23) if ntsc else (625, 4, 287, 25)
FS = 15.36
W, H = 768, rows * 2

im = Image.new('RGB', (W, H), (60, 60, 66)); d = ImageDraw.Draw(im)
for x in range(0, W, 48): d.line((x, 0, x, H), fill=(150, 150, 150), width=2)
for y in range(0, H, 48): d.line((0, y, W, y), fill=(150, 150, 150), width=2)
cols = [(235, 235, 235), (235, 235, 16), (16, 235, 235), (16, 235, 16), (235, 16, 235), (235, 16, 16), (16, 16, 235), (16, 16, 16)]
for i, c in enumerate(cols): d.rectangle((96 + i * 72, H // 2 - 60, 96 + i * 72 + 71, H // 2 + 40), fill=c)
for i in range(16): d.rectangle((96 + i * 36, H // 2 + 44, 96 + i * 36 + 35, H // 2 + 90), fill=(i * 17,) * 3)
r = H * 0.46; d.ellipse((W / 2 - r, H / 2 - r, W / 2 + r, H / 2 + r), outline=(255, 255, 255), width=4)
f = ImageFont.truetype('arialbd.ttf', 44)
for t, y in (('TEST CARD', 66), (std.upper(), H - 110)):
    w = d.textlength(t, font=f); d.rectangle((W / 2 - w / 2 - 14, y - 6, W / 2 + w / 2 + 14, y + 52), fill=(20, 20, 24)); d.text((W / 2 - w / 2, y), t, font=f, fill=(255, 255, 255))
rgb = np.asarray(im, float) / 255
Y = rgb @ [0.299, 0.587, 0.114]; U = 0.492 * (rgb[..., 2] - Y); V = 0.877 * (rgb[..., 0] - Y)

n = int(round(lines * L * frames))
s = np.arange(n); ln = np.floor(s / L + 1e-9).astype(int); x = (s - ln * L) / FS            # line number, time in us
fr, fl = ln // lines, ln % lines + 1
half = 32.0 if not ntsc else L / FS / 2
v = np.zeros(n)                                                                              # 0 = black, 1 = white, -3/7 = sync
S = -3 / 7 if not ntsc else -0.4
v[x < 4.7] = S
def halfline(cond, second, kind):
    m = cond & ((x >= half) if second else (x < half)); t = np.where(x >= half, x - half, x)
    v[m] = np.where(t[m] < (2.35 if kind == 'e' else half - 4.7), S, 0)
def vb(seq):                                                                                 # {line: 'ab' kinds of the halves}
    for l, k in seq.items():
        for h in (0, 1): halfline(fl == l, h, k[h])
if ntsc: vb({**{l: 'ee' for l in (1, 2, 3, 7, 8, 9, 264, 265, 270, 271)}, 4: 'bb', 5: 'bb', 6: 'bb', 266: 'eb', 267: 'bb', 268: 'bb', 269: 'be'})
else: vb({1: 'bb', 2: 'bb', 3: 'be', 4: 'ee', 5: 'ee', 311: 'ee', 312: 'ee', 313: 'eb', 314: 'bb', 315: 'bb', 316: 'ee', 317: 'ee', 624: 'ee', 625: 'ee'})
f2 = 286 if ntsc else 338
r1, r2 = fl - first, fl - f2
row = np.where((r1 >= 0) & (r1 < rows), 2 * r1, np.where((r2 >= 0) & (r2 < rows), 2 * r2 + 1, -1))
x0, aw = (9.4, 52.6) if ntsc else (10.5, 52.0)
px = np.clip(((x - x0) / aw * W).astype(int), 0, W - 1)
act = (row >= 0) & (x >= x0) & (x < x0 + aw)
ph = 2 * np.pi * s * ((227.5 if ntsc else 283.75) / L)
sw = np.ones(n) if ntsc else np.where((ln % 2) == 0, 1.0, -1.0)
def lp(a):                                                                                   # colour is ~1 MHz wide
    k = np.hanning(17); return np.convolve(a, k / k.sum(), 'same')
u = lp(np.where(act, U[row, px], 0)); w = lp(np.where(act, V[row, px], 0))
v = v + np.where(act, Y[row, px], 0) + u * np.sin(ph) + sw * w * np.cos(ph)
b = (x > 5.6) & (x < 7.9) & (((fl > 9) & (fl < 263)) | (fl > 272) if ntsc else ((fl > 6) & (fl < 310)) | (fl > 318) & (fl < 622))
v += np.where(b, 0.15 * (-np.sin(ph) if ntsc else np.sin(ph + sw * np.deg2rad(135))), 0)
k = np.hanning(5); v = np.convolve(v, k / k.sum(), 'same')
dev = (4000 + v * 5800 / -S) / 32768 * np.pi                                                # radians per sample; levels as measured from a real VTX tuned 2 MHz low
dev -= (dev.sum() - 2 * np.pi * np.round(dev.sum() / 2 / np.pi)) / n                         # seamless loop
iq = 2000 * np.exp(1j * np.cumsum(dev))
rng = np.random.default_rng(1)
iq += noise * 2000 / np.sqrt(2) * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
o = np.empty(2 * n, np.int16); o[0::2] = np.clip(iq.real, -4095, 4095); o[1::2] = np.clip(iq.imag, -4095, 4095)
o.tofile(out); print(out, n, 'samples', o.nbytes / 1e6, 'MB')
