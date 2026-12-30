#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Builds the goggles program into ../mod. Needs the Android NDK; set CC if yours is somewhere else.
cd "$(dirname "$0")" || exit 1
[ -n "$CC" ] || CC=$(ls "$LOCALAPPDATA"/Android/Sdk/ndk/*/toolchains/llvm/prebuilt/windows-x86_64/bin/armv7a-linux-androideabi21-clang.cmd 2>/dev/null | tail -1)
[ -n "$CC" ] || { echo "error: set CC to the NDK's armv7a-linux-androideabi21-clang"; exit 1; }
"$CC" -O3 -mcpu=cortex-a7 -mfpu=neon-vfpv4 -fPIE -pie -s -Wall -Wextra tinker_v2.c -lm -ldl -o ../mod/tinker_v2 && echo built
"$CC" -shared -fPIC -O2 -s libtinkerv2.c -o ../mod/libtinkerv2.so
