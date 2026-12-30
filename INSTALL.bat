@echo off
setlocal
title Tinker V2 - install
cd /d "%~dp0"
set "ADB=tools\adb\adb.exe"
echo.
echo  Tinker V2 - Analog FPV for DJI FPV Goggles V2
echo  ---------------------------------------------
echo  Goggles on, USB cable connected, NOT flying.
echo.
if not exist "%ADB%" goto unzip
if not exist "mod\tinker_v2" goto unzip
"%ADB%" start-server >nul 2>&1
"%ADB%" get-state 2>nul | findstr /b "device" >nul || goto nodev
"%ADB%" shell "rm -rf /tmp/tv2i; mkdir -p /tmp/tv2i" >nul
"%ADB%" push mod/. /tmp/tv2i/ >nul || goto failed
"%ADB%" shell "TV2_ROOT=%TV2_ROOT% sh /tmp/tv2i/install.sh; rm -rf /tmp/tv2i" >"%TEMP%\tinker_v2_install.txt" 2>&1
type "%TEMP%\tinker_v2_install.txt"
findstr /b "TV2_OK" "%TEMP%\tinker_v2_install.txt" >nul || goto failed
del "%TEMP%\tinker_v2_install.txt" >nul 2>&1
echo.
echo  DONE. On the goggles, open the menu and pick "Analog FPV" (last entry).
set RC=0
goto end
:unzip
echo  Files are missing. Unzip the whole folder first, then run INSTALL.bat from it.
set RC=1
goto end
:nodev
echo  No goggles found. Check: goggles on, a USB cable that carries data, ADB enabled (WTFOS),
echo  and only one device connected. Then run INSTALL.bat again.
"%ADB%" devices
set RC=1
goto end
:failed
echo.
echo  NOT INSTALLED. The reason is in the text above.
set RC=1
:end
echo.
if not defined TV2_NOPAUSE pause
exit /b %RC%
