#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Installs Tinker V2 from a Mac or Linux computer:  sh INSTALL.sh
cd "$(dirname "$0")" || exit 1
echo
echo " Tinker V2 - Analog FPV for DJI FPV Goggles V2"
echo " ---------------------------------------------"
echo " Goggles on, USB cable connected, NOT flying."
echo
if [ ! -f tools/adb.sh ] || [ ! -f mod/tinker_v2 ]; then
    echo " Files are missing. Unzip the whole folder first, then run INSTALL.sh from it."
    exit 1
fi
. tools/adb.sh
echo "This takes a few seconds..."
run_on_goggles mod/. install.sh || fail "NOT INSTALLED. The reason is in the text above."
echo
echo " DONE. On the goggles, open the menu and pick \"Analog FPV\" (last entry)."
