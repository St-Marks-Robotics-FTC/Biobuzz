@echo off
rem Pulls every VisionTuner / VisionDataCollector CSV from the Control Hub into limelight\logs\vision_data.
rem Needs adb on PATH (or the SDK path below) and the Hub reachable: USB, or "adb connect 192.168.43.1:5555".
set ADB=adb
where adb >nul 2>nul || set ADB=%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe
set DEST=%~dp0logs\vision_data
if not exist "%DEST%" mkdir "%DEST%"
"%ADB%" pull /sdcard/FIRST/vision_data/. "%DEST%"
if errorlevel 1 (
  echo adb pull failed - is the Control Hub connected?
  exit /b 1
)
echo Copied to %DEST%
