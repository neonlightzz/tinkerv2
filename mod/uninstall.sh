#!/system/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Runs on the goggles, started by UNINSTALL.bat or UNINSTALL.sh. Removes everything Tinker V2 ever put there; touches nothing else.
R=${TV2_ROOT:-}
BB=/opt/bin/busybox
A=$R/opt/share/applications
P=$R/opt/etc/preload.d
GUI=dji.glasses_wm150_service

echo "Stopping Analog FPV..."
if [ -z "$R" ]; then
    /opt/sbin/dinitctl -p /data/.dinitctl stop tinker-v2 >/dev/null 2>&1
    if [ -f /tmp/tinker_v2.lock ]; then
        p=$(cat /tmp/tinker_v2.lock)
        case "$p" in '' | *[!0-9]*) ;; *) kill -TERM $p 2>/dev/null ;; esac
        n=0; while [ -f /tmp/tinker_v2.lock ] && [ $n -lt 12 ]; do sleep 1; n=$((n + 1)); done
    fi
    rmmod sdrring >/dev/null 2>&1
fi

echo "Removing files..."
rm -f $A/tinker-v2*.desktop $R/opt/etc/dinit.d/tinker-v2 $R/opt/etc/dinit.d/boot.d/tinker-v2
rm -f $P/dji_gls_wm150/libtinkerv2.so $P/libtinkerv2.so
rm -rf $R/opt/tinker-v2 $R/opt/tinker-v2.new
rm -f /tmp/tinker_v2.log /tmp/tinker_v2.hb /tmp/tinker_v2.lock
[ -z "$R" ] && /opt/sbin/dinitctl -p /data/.dinitctl unload tinker-v2 >/dev/null 2>&1

if [ -z "$R" ]; then
    # With no other mod left, WTFOS no longer rewrites the menu, so put its own backup of the DJI menu back.
    other=
    for f in $P/dji_gls_wm150/*.so; do case "$f" in *'*'*) ;; *) other=1 ;; esac; done
    X=/system/gui/xml/racing_top_menu.xml
    if [ -z "$other" ] && [ -f $X.orig ] && $BB grep -q tinker-v2 $X; then
        cp $X.orig $X; rm -f /data/disko/gui_intermediates/racing_top_menu.xml.taff
    fi
    sync
    echo "Restarting the DJI menu..."
    if [ "$(getprop $GUI)" = 1 ]; then setprop $GUI 0; sleep 3; fi
    setprop $GUI 1
    sleep 3
fi

left=$($BB find $R/opt/ -name '*tinker*v2*' 2>/dev/null)
[ -z "$R" ] && $BB grep -q tinker-v2 /system/gui/xml/racing_top_menu.xml && left="$left menu"
[ -z "$R" ] && $BB grep -q '^sdrring ' /proc/modules && left="$left module"
if [ -n "$left" ]; then echo "TV2_FAIL still there: $left"; exit 1; fi
echo "TV2_OK removed"
