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

The version is `MAJOR.MINOR.PATCH`, for example `0.3.0`. It is set in one place only: `VERSION` in `mod/tinker-v2.sh`.
The installer, `--check`, `--version` and the log read it from there.

| Number | When to raise it | Example |
|---|---|---|
| PATCH | Something is fixed, nothing new | 0.3.0 to 0.3.1 |
| MINOR | New feature, or support for another firmware or computer. PATCH goes back to 0 | 0.3.1 to 0.4.0 |
| MAJOR | First stable release, or old installs or settings stop working. The others go back to 0 | 0.4.0 to 1.0.0 |
| None | Only docs, pictures or tests changed | |

It stays below 1.0.0 while this is an early version.

To release a version:

1. Change `VERSION` in `mod/tinker-v2.sh`.
2. Add the version, the date and what changed at the top of `CHANGELOG.md`.
3. Commit all of it together: `Release 0.4.0: what is new`.
4. Tag it: `git tag -a v0.4.0 -m "Tinker V2 0.4.0"`.
5. Push the commit and the tag: `git push --follow-tags`.

Never change or reuse a version that is already pushed. Make a new one.

## Commit

- Test first. If `src/` changed, build and commit `mod/` too.
- Short title that says what changed.
- No personal details in the files.
- One author only. No `Co-authored-by` or "Generated with" lines.
