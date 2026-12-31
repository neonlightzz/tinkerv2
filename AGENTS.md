# AGENTS.md

Tinker V2 adds **Analog FPV** to the menu of the DJI FPV Goggles V2. See `README.md` for how it works for users.

## Folders

| Folder | What it does |
|---|---|
| `mod/` | Everything that goes on the goggles: the program, launcher, kernel module, install and uninstall scripts |
| `mod/icons/` | Icons for the goggles menu |
| `src/` | Source code of the program. `build.sh` builds it into `mod/` |
| `src/kmod/` | Source code of the kernel module that reads the radio signal fast |
| `tests/` | Makes PAL and NTSC test signals, to test without a VTX |
| `tools/` | Tools for the computer: radio firmware comparison, and `adb.sh` for the Mac and Linux installer |
| `tools/adb/` | Google's ADB for Windows, used by `INSTALL.bat` and `UNINSTALL.bat` |
| `images/` | Pictures for the README |

## Rules

- `INSTALL.bat` and `INSTALL.sh` must do the same. So must `UNINSTALL.bat` and `UNINSTALL.sh`.
- Receive only. Never transmit, and never write to the DJI firmware.
- Never loosen the firmware check for a version nobody compared or tested.
- After exit, the DJI screen and the radio must be back to normal.

## Version

The version is `VERSION` in `mod/tinker-v2.sh`. Bump it and update `CHANGELOG.md` in the same commit.

- Fix: 0.2.0 to 0.2.1
- New feature or firmware: 0.2.0 to 0.3.0
- Only docs, pictures or tests: no bump

## Commit

- Test first. If `src/` changed, build and commit `mod/` too.
- Short title that says what changed.
- No personal details in the files.
- One author only. No `Co-authored-by` or "Generated with" lines.
