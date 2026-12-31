#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
"""Compares a DJI FPV Goggles V2 cp.img with the radio firmware Tinker V2 was made for.

Runs on the computer, not on the goggles. Changes nothing and prints only checksums.
Needs python3 and openssl (both are on a Mac with the command line tools).

    python3 radio_fingerprint.py cp.img
"""
import hashlib, os, struct, subprocess, sys, tempfile

KEY = "7bca596f2273c5195e4142aa3d201e25"   # TBIE-2020-02, published in o-gs/dji-firmware-tools
BLOCK = 4096
# DIY mode (Air Unit / Vista) parts of the known firmware: load address -> name, size, sha256
KNOWN = {
    0x10420000: ("RTOS", 1810140, "81b1ef3bc182b098c920c017efc1dae67bdcfd0d58a8e6b4c36d7e9445130db7"),
    0x13000000: ("X164", 725728, "48433319754cbd9aa781604897e26285022384cdf25a617899ecdc33460946ce"),
    0x14000000: ("X450", 546656, "3ff5b01e3c94a04da4ce9346b54d31b570ce6579e51a07b54f8eae6960a53835"),
    0x15000000: ("X451", 488608, "c92fe09c3ca330eb837d41881823747d562c3186c14eaa2eb6a660b3e50cb8e0"),
}
BLOCKS = "19a9c9618ec4802592939b4e74cc5f4ca4d4fbff97cf9d0a7e3f13408f552b8e0c4f499b0f83129aee6af3664ac39906bdf60a65a099bb1bb6369bb84cf73b6b5c3bc2190010b47c3c7ed76566524432ea66d0ab7d70adc7807c1148d686a38a86f2857b5d99d0fec4137cff3a8182928345aa1a1ae51763a3baa5c4601897a2e4a4cc505ec88023da40c16f0c148b816437f664712671eb8952c43e331d220d815f09ef785f4f42049885c5bf099e5a25ac3add637e91e9a0a76d3615408ac67bc57c247a76350d68570a6109386430d3ed278a01b54e40bc97241afbd4774efbfa7cd4c7728d251f37d99f992964bdbc5bf38cd6d8aa52bcc47ab71f9f532ae1b358e951424af1555b1f08de5b6090c6d93f14dcb2b023c5fe8854122ae63f7c3a5fd0584f08e50b579966660c1be718fb1719bc8f7f1c073aef6cf5caed12d460193873ab4b1544942cb45af9707b0eda8b89e3224f20d95666e01dee7d0e2f61c39edb69f63f978379367905b1c06f9aae0099ec73434254e0f65b5353cad258e80acd1fdd157c54870b8c62a0d763d7a746309b18f937f8645474f2091763f3dbafbd93c4fedaaf7a0f5ae43c473619fd8ad380fa6be45d5c10689603621bd4119e2c07c8a2481767af9b0f47580fe8b383a934d030272265c018860a688e7169a10c54fc0492bfd9bc75fe435a0d7787d29b74469521010188830ac3f85b87d7aded049cba95e3171a87fae615f4c4d5355487"   # first 6 hex digits of the sha256 of every 4 KB of the radio DSP code


def aes(mode, data):
    with tempfile.TemporaryDirectory() as d:
        a, b = os.path.join(d, "a"), os.path.join(d, "b")
        with open(a, "wb") as f:
            f.write(data)
        cmd = ["openssl", "enc", "-d", "-in", a, "-out", b, "-nopad"] + mode
        subprocess.run(cmd, check=True)
        with open(b, "rb") as f:
            return f.read()


def chunks(path):
    d = open(path, "rb").read()
    at = 0 if d[:4] == b"IM*H" else 0x400
    d = d[at:]
    if d[:4] != b"IM*H":
        sys.exit("This is not a cp.img (no IM*H header).")
    hs, ss, ps, _ = struct.unpack_from("<IIII", d, 16)
    want, n = struct.unpack_from("<II", d, 152)
    key = aes(["-aes-128-ecb", "-K", KEY], d[48:64]).hex()
    p = aes(["-aes-128-ctr", "-K", key, "-iv", "0" * 32], d[hs + ss:hs + ss + ps])
    out, total = [], 0
    for i in range(n):
        name, off, size, _, addr = struct.unpack_from("<4sIIIQ", d, 192 + 32 * i)
        if not size:
            continue
        c = p[off:off + size]
        z = c + b"\0" * (-size % 4)
        total += sum(struct.unpack("<%dI" % (len(z) // 4), z))
        out.append((addr, name.split(b"\0")[0].decode("ascii", "replace"), c))
    if total & 0xFFFFFFFF != want:
        sys.exit("Unpacking failed: the checksum is wrong (other key or damaged file).")
    return out


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    same, seen = True, set()
    print("%-6s %-12s %9s  %-16s %s" % ("part", "address", "size", "sha256", "Tinker V2"))
    for addr, name, c in chunks(sys.argv[1]):
        h, r = hashlib.sha256(c).hexdigest(), ""
        if addr in KNOWN and KNOWN[addr][0] == name:
            seen.add(addr)
            r = "SAME" if KNOWN[addr][2] == h else "DIFFERENT"
            same &= r == "SAME"
            if name == "X164" and r != "SAME":
                now = [hashlib.sha256(c[i:i + BLOCK]).hexdigest()[:6] for i in range(0, len(c), BLOCK)]
                ref = [BLOCKS[i:i + 6] for i in range(0, len(BLOCKS), 6)]
                bad = [i for i in range(max(len(now), len(ref))) if now[i:i + 1] != ref[i:i + 1]]
                r += " in %d of %d blocks: %s" % (len(bad), len(ref), " ".join("%x" % i for i in bad[:40]))
        print("%-6s 0x%-10x %9d  %s %s" % (name, addr, len(c), h[:16], r))
    for a in KNOWN:
        if a not in seen:
            same = False
            print("%-6s 0x%-10x   MISSING" % (KNOWN[a][0], a))
    print("\nRESULT: " + ("the DIY mode radio code is the same" if same else "the DIY mode radio code is NOT the same"))


main()
