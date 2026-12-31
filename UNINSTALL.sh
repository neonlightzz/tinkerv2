#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Removes Tinker V2 from a Mac or Linux computer:  sh UNINSTALL.sh
cd "$(dirname "$0")" || exit 1
echo
echo " Tinker V2 - full clean uninstall"
echo " --------------------------------"
echo " Removes the app, its menu entry and its settings. Other mods stay."
echo
if [ ! -f tools/adb.sh ] || [ ! -f mod/uninstall.sh ]; then
    echo " Files are missing. Unzip the whole folder first, then run UNINSTALL.sh from it."
    exit 1
fi
. tools/adb.sh
run_on_goggles mod/uninstall.sh uninstall.sh ||
    fail "NOT COMPLETELY REMOVED. The reason is in the text above. Restart the goggles and run it again."
echo
echo " DONE. Tinker V2 is completely removed."
