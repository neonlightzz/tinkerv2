#!/system/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Tinker V2: starts Analog FPV and puts the goggles back to normal afterwards, however it ends.
#   tinker-v2.sh            start (this is what the menu entry runs)
#   tinker-v2.sh --check    only check that these goggles are supported
#   tinker-v2.sh --version  print the version
# For tests: MAXSEC=<s> stops after that time, KEEP=1 keeps the log, EXTRA="..." adds program options.
VERSION=0.3.0
D=${0%/*}
APPBIN=$D/tinker_v2
KO=$D/sdrring.ko
LOG=/tmp/tinker_v2.log
HB=/tmp/tinker_v2.hb
LOCK=/tmp/tinker_v2.lock
GUI=dji.glasses_wm150_service
BB=/opt/bin/busybox
MAXSEC=${MAXSEC:-0}
STALL=20
APP=0
RESTORED=0

say() { echo "tinker-v2: $*"; echo "tinker-v2: $*" >>$LOG; }

# The program relies on addresses inside the DJI kernel and radio firmware. Anything not tested is refused.
check() {
    [ "$(id -u 2>/dev/null)" = 0 ] || case "$(id)" in uid=0*) ;; *) say "NOT SUPPORTED: no root access"; return 1 ;; esac
    if [ "$(getprop ro.product.device)" != pigeon_wm170_gls ]; then
        say "NOT SUPPORTED: these are not DJI FPV Goggles V2 ($(getprop ro.product.device))"; return 1
    fi
    case "$(cat /proc/version)" in
        *4.9.130-rt125-647248-g7084ccf23c3c*) ;;
        *) say "NOT SUPPORTED: other goggles firmware. Tinker V2 needs version 01.00.0607"; return 1 ;;
    esac
    slot=cp
    case "$(cat /proc/cmdline)" in *androidboot.slot_suffix=2*) slot=cp_2 ;; esac
    sum=$($BB head -c 4096 /dev/block/platform/soc/f0000000.ahb/f0400000.dwmmc0/by-name/$slot | $BB md5sum)
    case "$sum" in
        a0e9edc6c6f9b84ac1b788da4ae39005*) ;;   # original 01.00.0607
        f8e65a675a9750b45953af267d5280c2*) ;;   # V01.07.0000, same DIY mode code
        *) say "NOT SUPPORTED: unknown radio firmware (${sum%% *}). See Problems in the README"; return 1 ;;
    esac
    [ -x /system/bin/dji_mb_ctrl ] || { say "NOT SUPPORTED: dji_mb_ctrl is missing"; return 1; }
    return 0
}

# Radio out of listen mode, kernel module out, DJI interface back.
restore() {
    [ "$RESTORED" = 1 ] && return 0
    RESTORED=1
    # The radio acts on this at once but never answers, and the tool would wait 6 s for the answer.
    /system/bin/dji_mb_ctrl -S test -R diag -g 9 -t 0 -s 9 -c 0x41 0a0000 >/dev/null 2>&1 &
    MB=$!
    sleep 1
    kill -9 $MB 2>/dev/null
    rmmod sdrring >/dev/null 2>&1
    n=0
    while [ $n -lt 3 ]; do
        setprop $GUI 1
        [ "$(getprop $GUI)" = 1 ] && break
        n=$((n + 1)); sleep 1
    done
    say "goggles restored ($GUI=$(getprop $GUI))"
}

cleanup() {
    trap - EXIT INT TERM HUP
    if [ "$APP" -gt 0 ] && kill -0 $APP 2>/dev/null; then
        kill -TERM $APP 2>/dev/null
        n=0
        while kill -0 $APP 2>/dev/null && [ $n -lt 5 ]; do sleep 1; n=$((n + 1)); done
        kill -9 $APP 2>/dev/null
    fi
    restore
    rm -f $HB $LOCK
    [ "$KEEP" = 1 ] || rm -f $LOG
}

[ "$1" = --version ] && { echo $VERSION; exit 0; }
[ "$1" = --check ] && LOG=/dev/null
: >$LOG
echo "tinker-v2: version $VERSION" >>$LOG
check || exit 1
[ "$1" = --check ] && { echo "tinker-v2: SUPPORTED (Tinker V2 $VERSION)"; exit 0; }

if [ -f $LOCK ]; then
    old=$(cat $LOCK)
    case "$old" in '' | *[!0-9]*) old=0 ;; esac
    if [ "$old" -gt 0 ] && kill -0 "$old" 2>/dev/null; then say "already running"; exit 1; fi
fi
# Another DJI mode (FPV Drone, O3) runs other radio firmware, for which this was not made.
if [ "$(getprop $GUI)" != 1 ]; then say "switch the goggles to DIY mode (Air Unit / Vista) first"; exit 1; fi

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
echo $$ >$LOCK
rm -f $HB
insmod $KO >>$LOG 2>&1 || say "kernel module did not load, the picture will be worse"
setprop $GUI 0
sleep 2

$APPBIN -app -cfg $D/settings.conf -norestore $EXTRA >>$LOG 2>&1 &
APP=$!

# Watchdog. Survives this shell; if the program hangs or anything dies, the goggles still come back.
(
    trap '' HUP INT TERM
    n=0
    while kill -0 $APP 2>/dev/null; do
        sleep 1
        n=$((n + 1))
        t=$(cat $HB 2>/dev/null)
        case "$t" in '' | *[!0-9]*) t=0 ;; esac
        if [ $t -gt 0 ] && [ $(($(date +%s) - t)) -gt $STALL ]; then say "program hangs, stopping it"; kill -9 $APP; break; fi
        if [ $t -eq 0 ] && [ $n -gt $STALL ]; then say "program did not start, stopping it"; kill -9 $APP; break; fi
        if [ "$MAXSEC" -gt 0 ] && [ $n -ge "$MAXSEC" ]; then kill -TERM $APP; sleep 3; kill -9 $APP 2>/dev/null; break; fi
    done
    # Normally the launcher cleans up. Only if it is gone too, do it here.
    kill -0 $$ 2>/dev/null || { restore; rm -f $HB $LOCK $LOG; }
) &

wait $APP
RC=$?
say "program ended ($RC)"
exit $RC
