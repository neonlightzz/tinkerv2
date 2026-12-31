# Tinker V2: Analog FPV on DJI FPV Goggles V2

> **EARLY VERSION.** Expect bugs. We tried it with a live VTX on one pair of goggles, but it is not fully tested yet.
> Try it on the bench first. Do not fly with it as your only view.

Adds **Analog FPV** to the goggles menu. Pick it and the goggles receive normal 5.8 GHz analog video
with their own radio. No module, no extra hardware.

![Analog picture on the goggles](images/picture-4x3.png)

*Real analog VTX signal, recorded with the goggles and played back through Tinker V2.*

It runs at about **20-23 FPS with PAL** and **26-28 FPS with NTSC**.

## What you need

- **DJI FPV Goggles V2** with firmware **01.00.0607**. Any other version is refused and nothing is changed
- Radio firmware: the original one of 01.00.0607 (tested), or the one from **V01.07.0000** (not tested yet, but its DIY mode
  radio code is identical). An update in FPV Drone mode may change it while the goggles still show 01.00.0607
- **WTFOS** from [fpv.wtf](https://fpv.wtf). If you already have it, you are good to go, the modloader is included
- `fan-control` from fpv.wtf is recommended
- A Windows, Mac or Linux computer and a USB cable that carries data
- ADB. It is included for Windows. On a Mac: `brew install --cask android-platform-tools`. On Debian or Ubuntu: `sudo apt install adb`

## Install

1. Download and **unzip** the whole folder.
2. Turn the goggles on and connect them to the computer with USB.
3. **Windows:** double-click **`INSTALL.bat`**.
   **Mac and Linux:** open a terminal in the folder and run `sh INSTALL.sh`.
4. Wait for `DONE`.

The goggles menu restarts once. **Analog FPV** is now at the end of the menu.
To update, download the new version and install it the same way. Your settings are kept.

## Use

1. Goggles in **DIY mode** (the Air Unit / Vista mode). In other modes Analog FPV does not start.
2. Open the menu and pick **Analog FPV**. It takes a few seconds.

   ![Analog FPV in the goggles menu](images/goggles-menu.png)

3. The first time, the menu opens on **SCAN CHANNELS**. Press OK to find your VTX, or choose the band and channel yourself.
4. To leave, press **BACK twice**, or pick **EXIT ANALOG FPV**. The DJI screen returns and you can use your Vista / Air Unit again.

| Button | While watching |
|---|---|
| Up / Down | Channel |
| Left / Right | Band |
| OK | Menu |
| Back, twice | Leave Analog FPV |

### Menu

![Menu](images/menu.png)

Up / Down moves in the menu, Left / Right changes the setting, **OK saves and closes**. On SCAN CHANNELS and EXIT, OK starts it.

| Entry | What it does |
|---|---|
| BAND, CHANNEL | Choose the frequency |
| SCAN CHANNELS | Search all channels |
| PICTURE | 4:3 or 16:9 |
| VIDEO | AUTO, PAL or NTSC |
| COLOUR | Colour or black and white |
| FINE TUNE | Moves the frequency a little. Try it if the picture has sparkles. `-2 MHZ` was best with our VTX |
| STATUS TEXT | Channel and FPS on the screen |

Settings are saved when you leave.

### Scanner

![Scanner](images/scanner.png)

A scan takes about 12 seconds. **Green** means video was found. Grey bars are only signal strength, for example Wi-Fi.
Neighbouring channels can turn green together. The scanner picks the closest one.

### 16:9

![16:9](images/picture-16x9.png)

16:9 stretches the picture over the whole screen. Use it if your camera is set to 16:9.

### No signal

![Static](images/static.png)

## Uninstall

Connect the goggles and double-click **`UNINSTALL.bat`**, or run `sh UNINSTALL.sh` on a Mac or Linux. It removes the app, the menu entry, the settings and
temporary files, then checks that nothing is left. Other mods and Moonlight stay.

## Known limits

- **Latency is not tested yet.** Our VTX died before we could measure it. If you have a working VTX, please test it and share your result
- About 20-23 FPS with PAL and 26-28 FPS with NTSC. The goggles' processor is the limit
- No DVR yet. We cannot capture the frame buffer for recording at the moment, but we think a workaround is possible
- No sound
- Range compared with a normal analog receiver is not measured

## Problems

| Problem | Try |
|---|---|
| `No goggles found` | Other USB cable or port, ADB enabled, only one device connected |
| `NOT SUPPORTED: other goggles firmware` | Firmware is not 01.00.0607 |
| `NOT SUPPORTED: unknown radio firmware` | Do not bypass the check. Open an issue with the full message. `tools/radio_fingerprint.py` can compare your `cp.img` |
| `WTFOS mod support is missing` | Install WTFOS from fpv.wtf. If you already have it, check there that `wtfos-modloader` is installed |
| Analog FPV is not in the menu | Restart the goggles |
| It returns to the DJI menu by itself | Switch to DIY mode. If it still happens, restart the goggles |
| Only static | Scan again, check the VTX channel, power and antenna |
| Wrong shape | Change PICTURE |
| DJI screen does not come back | Restart the goggles. Tinker V2 never starts by itself |

## Open source

Tinker V2 is an independent, open source community project. It is not made or supported by DJI.

Everyone can contribute: test it with your VTX, report bugs, share ideas or send code.

## Credits

- [WTFOS](https://github.com/fpv-wtf/wtfos) and the [fpv.wtf](https://fpv.wtf) team, who made mods on these goggles possible

## License

[GPL-3.0](LICENSE), copyright (c) 2026 NeonLightzz. You can use, change and share Tinker V2. If you share a changed version, share its source code too.

The included ADB is made by Google and has its own license (see `tools/adb/NOTICE.txt`).
