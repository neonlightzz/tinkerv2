@echo off
setlocal
title Tinker V2 - uninstall
cd /d "%~dp0"
set "ADB=tools\adb\adb.exe"
echo.
echo  Tinker V2 - full clean uninstall
echo  --------------------------------
echo  Removes the app, its menu entry and its settings. Other mods stay.
echo.
if not exist "%ADB%" goto unzip
"%ADB%" start-server >nul 2>&1
"%ADB%" get-state 2>nul | findstr /b "device" >nul || goto nodev
"%ADB%" shell "rm -rf /tmp/tv2i; mkdir -p /tmp/tv2i" >nul
"%ADB%" push mod/uninstall.sh /tmp/tv2i/uninstall.sh >nul || goto failed
"%ADB%" shell "TV2_ROOT=%TV2_ROOT% sh /tmp/tv2i/uninstall.sh; rm -rf /tmp/tv2i" >"%TEMP%\tinker_v2_install.txt" 2>&1
type "%TEMP%\tinker_v2_install.txt"
findstr /b "TV2_OK" "%TEMP%\tinker_v2_install.txt" >nul || goto failed
del "%TEMP%\tinker_v2_install.txt" >nul 2>&1
echo.
echo  DONE. Tinker V2 is completely removed.
set RC=0
goto end
:unzip
echo  Files are missing. Unzip the whole folder first.
set RC=1
goto end
:nodev
echo  No goggles found. Check: goggles on, a USB cable that carries data, and only one device connected.
"%ADB%" devices
set RC=1
goto end
:failed
echo.
echo  NOT COMPLETELY REMOVED. The reason is in the text above. Restart the goggles and run it again.
set RC=1
:end
echo.
if not defined TV2_NOPAUSE pause
exit /b %RC%
