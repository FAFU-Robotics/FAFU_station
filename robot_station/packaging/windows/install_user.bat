@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "SOURCE=%~dp0."
set "DEST=%LOCALAPPDATA%\FAFUArmStation"
echo Installing the private runtime to "%DEST%".
echo Close the station and its background service before continuing.
echo Recordings, programs and settings in recordings will be preserved.
if not exist "%SOURCE%\FAFUArmStation.exe" (
  echo Launcher missing. Use an intact portable folder.
  exit /b 1
)
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -NonInteractive -Command "$ErrorActionPreference='Stop'; [void][Reflection.Assembly]::Load([IO.File]::ReadAllBytes((Join-Path $env:SOURCE 'FAFUArmStation.exe'))); $root=[SingleFileLauncher]::Maintain('install',$env:SOURCE); Write-Output $root"
if errorlevel 1 (
  echo Installation failed. Check the message above.
  pause
  exit /b 1
)
"%SystemRoot%\System32\cscript.exe" //nologo "%DEST%\install_shortcut.vbs" "%DEST%"
start "" "%DEST%\FAFUArmStation.exe"
exit /b 0
