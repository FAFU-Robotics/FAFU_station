@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "SOURCE=%~dp0."
echo Remove only the station private runtime in "%LOCALAPPDATA%\FAFU_station-refactor".
echo The recordings folder with trajectories, programs and model settings is kept.
echo Close the station AND its background service first.
choice /C YN /N /M "Uninstall FAFU_station-refactor? [Y/N] "
if not "%ERRORLEVEL%"=="1" exit /b 0
cd /d "%TEMP%" || exit /b 1
REM Read the assembly into memory so the installed launcher is not locked.
REM Parse the whole block before removing the installed copy of this script.
(
  "%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -NonInteractive -Command "$ErrorActionPreference='Stop'; [void][Reflection.Assembly]::Load([IO.File]::ReadAllBytes((Join-Path $env:SOURCE 'FAFU_station-refactor.exe'))); $root=[SingleFileLauncher]::Maintain('uninstall',$env:SOURCE); $w=New-Object -ComObject WScript.Shell; $lnk=Join-Path $w.SpecialFolders.Item('Desktop') 'FAFU_station-refactor.lnk'; if ((Test-Path -LiteralPath $lnk -PathType Leaf) -and $w.CreateShortcut($lnk).TargetPath -eq (Join-Path $root 'FAFU_station-refactor.exe')) { Remove-Item -LiteralPath $lnk }"
  if errorlevel 1 (
    echo Could not finish uninstalling. Check the message above.
    pause
    exit /b 1
  )
  echo Uninstalled. Your recordings and other personal data were kept.
  pause
  exit /b 0
)
