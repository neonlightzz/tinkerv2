# SPDX-License-Identifier: GPL-3.0-only
# Copyright (c) 2026 NeonLightzz
# Used by INSTALL.sh and UNINSTALL.sh on Mac and Linux. Finds ADB and the goggles.

fail() { echo; echo " $1"; exit 1; }

ADB=
for a in "$(command -v adb 2>/dev/null)" "$ANDROID_HOME/platform-tools/adb" "$HOME/Library/Android/sdk/platform-tools/adb" \
         "$HOME/Android/Sdk/platform-tools/adb" /opt/homebrew/bin/adb /usr/local/bin/adb; do
    [ -n "$a" ] && [ -x "$a" ] && { ADB=$a; break; }
done
if [ -z "$ADB" ]; then
    echo " ADB is not installed. Install it, then run this again:"
    case "$(uname -s)" in
        Darwin) echo "   brew install --cask android-platform-tools      (Homebrew is at https://brew.sh)" ;;
        *) echo "   Debian, Ubuntu:  sudo apt install adb"
           echo "   Fedora:          sudo dnf install android-tools"
           echo "   Arch:            sudo pacman -S android-tools" ;;
    esac
    exit 1
fi

"$ADB" start-server >/dev/null 2>&1
if [ "$("$ADB" get-state 2>/dev/null | tr -d '\r')" != device ]; then
    list=$("$ADB" devices 2>&1)
    echo "$list"
    case "$list" in
        *"no permissions"*) fail "Linux does not allow access to the goggles. Install your system's Android udev rules
 (Debian, Ubuntu: sudo apt install android-sdk-platform-tools-common), unplug the goggles, plug them in and try again." ;;
        *) fail "No goggles found. Check: goggles on, a USB cable that carries data, ADB enabled (WTFOS),
 and only one device connected. Then run this again." ;;
    esac
fi

# Copies $1 to the goggles, runs the script $2 there and removes the copy. Works if the script says TV2_OK.
run_on_goggles() {
    "$ADB" shell "rm -rf /tmp/tv2i; mkdir -p /tmp/tv2i" </dev/null >/dev/null
    "$ADB" push "$1" /tmp/tv2i/ </dev/null >/dev/null || return 1
    out=$("$ADB" shell "TV2_ROOT=$TV2_ROOT sh /tmp/tv2i/$2; rm -rf /tmp/tv2i" </dev/null 2>&1 | tr -d '\r')
    echo "$out"
    echo "$out" | grep -q '^TV2_OK'
}
