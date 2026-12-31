#!/system/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Runs on the goggles, started by INSTALL.bat or INSTALL.sh. Copies Tinker V2 to /opt and adds the menu entry.
# R is only set for tests: it installs into another folder and leaves the DJI interface alone.
R=${TV2_ROOT:-}
S=${0%/*}
BB=/opt/bin/busybox
T=$R/opt/tinker-v2
A=$R/opt/share/applications
P=$R/opt/etc/preload.d
GUI=dji.glasses_wm150_service
die() { echo "TV2_FAIL $*"; exit 1; }

echo "Checking the goggles..."
for f in $R/opt/sbin/dinitctl $R/opt/bin/modloader $R/opt/lib/libmenu_hook.so; do
    [ -e $f ] || die "WTFOS mod support is missing ($f). Install wtfos and its package wtfos-modloader from fpv.wtf first"
done
chmod 755 $S/*.sh $S/tinker_v2
$S/tinker-v2.sh --check || die "these goggles are not supported (see the line above). Nothing was changed"
[ -f /tmp/tinker_v2.lock ] && kill -0 "$(cat /tmp/tinker_v2.lock)" 2>/dev/null && die "Analog FPV is running. Leave it first, then install again"

echo "Copying files..."
rm -rf $T.new
mkdir -p $T.new $A $R/opt/etc/dinit.d || die "cannot write to /opt"
cp $S/tinker_v2 $S/tinker-v2.sh $S/uninstall.sh $S/sdrring.ko $S/icons/analog.png $S/icons/analog-active.png $T.new/ || { rm -rf $T.new; die "copying failed"; }
for f in tinker_v2 tinker-v2.sh uninstall.sh sdrring.ko; do
    [ "$($BB md5sum <$S/$f)" = "$($BB md5sum <$T.new/$f)" ] || { rm -rf $T.new; die "a copied file is damaged ($f)"; }
done
[ -f $T/settings.conf ] && cp $T/settings.conf $T.new/        # update: keep the settings
chmod 755 $T.new $T.new/tinker_v2 $T.new/*.sh
rm -rf $T
mv $T.new $T || die "copying failed"

printf 'type = process\ncommand = /opt/tinker-v2/tinker-v2.sh\nrestart = false\n' >$R/opt/etc/dinit.d/tinker-v2
[ -z "$R" ] && /opt/sbin/dinitctl -p /data/.dinitctl unload tinker-v2 >/dev/null 2>&1

# The menu shows entries in folder order, which depends on the file name. Try names until ours is last.
rm -f $A/tinker-v2*.desktop
for x in "" -a -b -c -d -e -f -g -h -i -j -k -l -m -n -o -p; do
    F=$A/tinker-v2$x.desktop
    printf '[Desktop Entry]\nExec=/opt/sbin/dinitctl -p /data/.dinitctl start tinker-v2\nName=Analog FPV\nIcon=/opt/tinker-v2/analog.png\nIcon_Active=/opt/tinker-v2/analog-active.png\n' >$F
    case "$($BB find $A -name '*.desktop' | $BB tail -n 1)" in *tinker-v2*) break ;; esac
    rm -f $F; F=
done
[ -n "$F" ] || { F=$A/tinker-v2.desktop; printf '[Desktop Entry]\nExec=/opt/sbin/dinitctl -p /data/.dinitctl start tinker-v2\nName=Analog FPV\nIcon=/opt/tinker-v2/analog.png\nIcon_Active=/opt/tinker-v2/analog-active.png\n' >$F; }

# WTFOS only loads its menu code when at least one mod is enabled. If there is none, enable an empty one.
other=
for f in $P/dji_gls_wm150/*.so; do case "$f" in *'*'* | */libtinkerv2.so) ;; *) other=1 ;; esac; done
if [ -z "$other" ]; then
    mkdir -p $P/dji_gls_wm150
    cp $S/libtinkerv2.so $P/libtinkerv2.so && ln -sf /opt/etc/preload.d/libtinkerv2.so $P/dji_gls_wm150/libtinkerv2.so
fi
sync
$BB ps w | $BB grep -v grep | $BB grep -q fan_control || echo "NOTE: the WTFOS package fan-control is not running. Install it from fpv.wtf, or keep an eye on the temperature."

if [ -z "$R" ]; then
    echo "Restarting the DJI menu..."
    if [ "$(getprop $GUI)" = 1 ]; then setprop $GUI 0; sleep 3; setprop $GUI 1; fi
fi
echo "TV2_OK installed version $($T/tinker-v2.sh --version)"
