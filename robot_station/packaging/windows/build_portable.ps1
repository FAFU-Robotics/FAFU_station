# Build a private-runtime folder for customers.
# Does not install Python globally, does not write the user/system PATH.
#
# Output: <repo>\dist\FAFU_station-refactor\  (portable tree)
#         <repo>\dist\FAFU_station-refactor.exe  (send this one file; skipped with -SkipSingleExe)
#
# Usage:
#   powershell -ExecutionPolicy Bypass -File packaging\windows\build_portable.ps1
#   powershell -File packaging\windows\build_portable.ps1 -Force
#   powershell -File packaging\windows\build_portable.ps1 -SkipSdk
#   powershell -File packaging\windows\build_portable.ps1 -WithPinocchio
#   powershell -File packaging\windows\build_portable.ps1 -SkipSingleExe

[CmdletBinding()]
param(
    [string]$OutDir = "",
    [string]$PythonVersion = "3.10.11",
    [switch]$Force,
    [switch]$SkipSdk,
    [switch]$SkipPinocchio,
    [switch]$WithPinocchio,
    [switch]$SkipSingleExe
)

$ErrorActionPreference = "Stop"
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

$PackDir = $PSScriptRoot
$Repo = (Resolve-Path (Join-Path $PackDir "..\..")).Path
if (-not $OutDir) {
    $OutDir = Join-Path $Repo "dist\FAFU_station-refactor"
}
$Cache = Join-Path $PackDir "cache"
$PyZipName = "python-$PythonVersion-embed-amd64.zip"
$PyUrl = "https://www.python.org/ftp/python/$PythonVersion/$PyZipName"
$GetPipUrls = @(
    "https://bootstrap.pypa.io/get-pip.py",
    "https://github.com/pypa/get-pip/raw/main/public/get-pip.py"
)

function Get-Csc {
    $candidates = @(
        "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe",
        "$env:WINDIR\Microsoft.NET\Framework\v4.0.30319\csc.exe"
    )
    foreach ($p in $candidates) {
        if (Test-Path $p) { return $p }
    }
    throw "csc.exe not found. Windows includes .NET Framework 4."
}

function Find-Sdk {
    $envSdk = [string]$env:FAFU_ARM_SDK
    if ($envSdk) {
        if (-not (Test-Path -LiteralPath (Join-Path $envSdk "fafu_robot_python\fafu_robot_controller.py"))) {
            throw "Invalid FAFU_ARM_SDK: $envSdk"
        }
        return (Resolve-Path -LiteralPath $envSdk).Path
    }
    $candidates = @(
        (Join-Path $Repo "..\fafu_arm_sdk"),
        (Join-Path $Repo "vendor\fafu_arm_sdk")
    )
    foreach ($c in $candidates) {
        $ctrl = Join-Path $c "fafu_robot_python\fafu_robot_controller.py"
        if (Test-Path $ctrl) { return (Resolve-Path $c).Path }
    }
    return $null
}

function Test-PinocchioPython([string]$PyExe) {
    if (-not $PyExe -or -not (Test-Path $PyExe)) { return $false }
    $prev = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    try {
        & $PyExe -c "import sys,pinocchio; assert sys.version_info[:2]==(3,10)" 1>$null 2>$null
        return ($LASTEXITCODE -eq 0)
    } catch {
        return $false
    } finally {
        $ErrorActionPreference = $prev
    }
}

function Find-PinocchioEnv {
    $candidates = @()
    if ($env:STATION_PINOCCHIO) { $candidates += $env:STATION_PINOCCHIO }
    if ($env:STATION_PYTHON) { $candidates += $env:STATION_PYTHON }
    if ($env:CONDA_PREFIX) { $candidates += (Join-Path $env:CONDA_PREFIX "python.exe") }
    $candidates += @(
        "D:\Anaconda\envs\panthera\python.exe",
        "D:\Anaconda\envs\fafu-station\python.exe",
        (Join-Path $env:LOCALAPPDATA "anaconda3\envs\panthera\python.exe"),
        (Join-Path $env:LOCALAPPDATA "anaconda3\envs\fafu-station\python.exe"),
        (Join-Path $env:USERPROFILE "miniconda3\envs\fafu-station\python.exe")
    )
    foreach ($c in $candidates) {
        $exe = [string]$c
        if (-not $exe) { continue }
        if ((Test-Path $exe) -and (Test-Path $exe -PathType Container)) {
            $exe = Join-Path $exe "python.exe"
        }
        if (Test-PinocchioPython $exe) { return (Resolve-Path $exe).Path }
    }
    return $null
}

Write-Host "Repo:    $Repo"
Write-Host "Output:  $OutDir"

$OutDir = [System.IO.Path]::GetFullPath($OutDir)
if (Test-Path -LiteralPath $OutDir) {
    $target = Get-Item -LiteralPath $OutDir -Force
    if (-not $target.PSIsContainer -or ($target.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        throw "Output must be a regular directory: $OutDir"
    }
    if (Get-ChildItem -LiteralPath $OutDir -Force | Select-Object -First 1) {
        if (-not $Force -or (Test-Path -LiteralPath (Join-Path $OutDir "recordings")) -or
            -not (Test-Path -LiteralPath (Join-Path $OutDir "app\station_desktop.py") -PathType Leaf) -or
            -not (Test-Path -LiteralPath (Join-Path $OutDir "runtime\python310\python.exe") -PathType Leaf)) {
            throw "Use an empty output directory. -Force only retires a prior portable build without recordings."
        }
        $oldName = "$($target.Name)-previous-$([guid]::NewGuid().ToString('N'))"
        Rename-Item -LiteralPath $target.FullName -NewName $oldName
        Write-Host "Previous build preserved: $oldName"
    }
}
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
New-Item -ItemType Directory -Force -Path $Cache | Out-Null

$runtime = Join-Path $OutDir "runtime\python310"
$app = Join-Path $OutDir "app"
New-Item -ItemType Directory -Force -Path $runtime | Out-Null
New-Item -ItemType Directory -Force -Path $app | Out-Null

$zip = Join-Path $Cache $PyZipName
if ($Force -or -not (Test-Path $zip)) {
    Write-Host "Downloading $PyUrl"
    Invoke-WebRequest -Uri $PyUrl -OutFile $zip
}

$pyExe = Join-Path $runtime "python.exe"
if ($Force -or -not (Test-Path $pyExe)) {
    Write-Host "Extracting embeddable Python $PythonVersion"
    New-Item -ItemType Directory -Force -Path $runtime | Out-Null
    Expand-Archive -LiteralPath $zip -DestinationPath $runtime -Force
}

$pthSrc = Join-Path $PackDir "python310._pth"
Copy-Item -Force $pthSrc (Join-Path $runtime "python310._pth")

$getPip = Join-Path $Cache "get-pip.py"
$needPip = $Force -or -not (Test-Path $getPip) -or ((Get-Item $getPip).Length -lt 10000)
if ($needPip) {
    Write-Host "Downloading get-pip.py"
    $ok = $false
    foreach ($url in $GetPipUrls) {
        try {
            Invoke-WebRequest -Uri $url -OutFile $getPip
            if ((Test-Path $getPip) -and ((Get-Item $getPip).Length -gt 10000)) {
                $ok = $true
                break
            }
        } catch {
            Write-Warning "get-pip download failed from $url"
        }
    }
    if (-not $ok) { throw "Could not download get-pip.py" }
}

$envKeys = @(
    "PYTHONNOUSERSITE", "PIP_USER", "PYTHONSTARTUP", "PYTHONPATH",
    "STATION_PORTABLE", "PYTHONHOME", "PYTHONUSERBASE"
)
$envBackup = @{}
foreach ($k in $envKeys) {
    $envBackup[$k] = [Environment]::GetEnvironmentVariable($k, "Process")
}

try {
    $env:PYTHONNOUSERSITE = "1"
    $env:PIP_USER = "0"
    $env:PYTHONSTARTUP = ""
    $env:PYTHONHOME = ""
    $env:PYTHONUSERBASE = ""
    $env:PYTHONPATH = $app
    $env:STATION_PORTABLE = "1"

    Write-Host "Installing pip into private runtime"
    & $pyExe $getPip --no-warn-script-location --no-user
    if ($LASTEXITCODE -ne 0) { throw "get-pip failed" }

    # pip may rewrite python310._pth — restore isolation + app path.
    Copy-Item -Force $pthSrc (Join-Path $runtime "python310._pth")

    $req = Join-Path $Repo "requirements.txt"
    Write-Host "Installing station dependencies into private runtime"
    & $pyExe -m pip install --no-warn-script-location --no-user -r $req numpy
    if ($LASTEXITCODE -ne 0) { throw "pip install failed" }
    Copy-Item -Force $pthSrc (Join-Path $runtime "python310._pth")
}
finally {
    foreach ($k in $envKeys) {
        $v = $envBackup[$k]
        if ([string]::IsNullOrEmpty($v)) {
            Remove-Item "Env:$k" -ErrorAction SilentlyContinue
        } else {
            Set-Item -Path "Env:$k" -Value $v
        }
    }
}

$pinocchioPy = $null
$wantPinocchio = $WithPinocchio -and -not $SkipPinocchio
if ($wantPinocchio) {
    $pinocchioPy = Find-PinocchioEnv
    if (-not $pinocchioPy) {
        throw "pinocchio (Python 3.10) not found. Windows pip cannot install the real library. Use a conda env: conda create -n fafu-station -c conda-forge python=3.10 pinocchio  then rebuild, or set STATION_PYTHON / STATION_PINOCCHIO. Default builds skip pinocchio and use station G(q) + SDK apply_compensation_torque."
    }
    $bundlePy = Join-Path $PackDir "bundle_pinocchio.py"
    Write-Host "Bundling pinocchio from $pinocchioPy"
    & $pinocchioPy $bundlePy --from $pinocchioPy --to $runtime
    if ($LASTEXITCODE -ne 0) { throw "bundle_pinocchio.py failed" }
    $dllDir = Join-Path $runtime "Library\bin"
    $env:PINOCCHIO_WINDOWS_DLL_PATH = $dllDir
    $env:PATH = "$dllDir;$runtime;$env:PATH"
    Copy-Item -Force $pthSrc (Join-Path $runtime "python310._pth")
    $prevEA = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    try {
        & $pyExe -c "import pinocchio; print('portable pinocchio', pinocchio.__version__)"
        if ($LASTEXITCODE -ne 0) { throw "portable runtime cannot import pinocchio" }
    } finally {
        $ErrorActionPreference = $prevEA
    }
} else {
    Write-Host "Skipping pinocchio (default). Gravity uses station G(q) + SDK apply_compensation_torque. Pass -WithPinocchio to bundle conda pinocchio."
}

Write-Host "Copying app"
# The shared staging helper copies only station sources, static resources and known models.
# Only station.example.yaml and the listed urdf models are staged. Never copy station.yaml.
# README.md must have the exact station-customer-readme marker for Windows.
$stage = Join-Path $PackDir "..\stage_assets.py"
$sdkDest = Join-Path $app "vendor\fafu_arm_sdk"
$sdk = $null
if (-not $SkipSdk) { $sdk = Find-Sdk }
$stageArgs = @("stage", "windows", $app)
if ($sdk) { $stageArgs += @("--sdk", $sdk) }
& $pyExe -I -B -X utf8 $stage @stageArgs
if ($LASTEXITCODE -ne 0) { throw "Application asset staging failed" }
if ($sdk) {
    & $pyExe -B -X utf8 -c "import sys; sys.path.insert(0,sys.argv[1]); from robot_station.sdk_loader import preflight; print(preflight(sys.argv[2]))" $app $sdkDest
    if ($LASTEXITCODE -ne 0) { throw "Bundled SDK failed ABI, path or robot.cfg preflight" }
} else {
    if (Test-Path -LiteralPath $sdkDest) { throw "Stale SDK in output. Use an empty package directory." }
    Write-Warning "fafu_arm_sdk not found. Package will run simulation; live USB needs the SDK in app\vendor\fafu_arm_sdk"
    New-Item -ItemType Directory -Force -Path (Join-Path $app "vendor") | Out-Null
    @(
        "Place official fafu_arm_sdk here (must contain fafu_robot_python).",
        "Live USB will not work until this folder is present and the package is rebuilt."
    ) | Set-Content -Encoding ascii (Join-Path $app "vendor\PUT_SDK_HERE.txt")
}

Write-Host "Compiling FAFU_station-refactor.exe"
$csc = Get-Csc
$exe = Join-Path $OutDir "FAFU_station-refactor.exe"
$cs = Join-Path $PackDir "PortableLauncher.cs"
$ico = Join-Path $PackDir "FAFU_station-refactor.ico"
$cscArgs = @("/nologo", "/target:winexe", "/platform:anycpu", "/utf8output", "/out:$exe", "/r:System.dll", "/r:System.Windows.Forms.dll", "/r:System.Drawing.dll")
if (Test-Path $ico) { $cscArgs += "/win32icon:$ico" }
# The command-line maintenance tools load the same replacement code into memory.
$single = Join-Path $PackDir "SingleFileLauncher.cs"
$netDir = Split-Path $csc
$cscArgs += @("/main:PortableLauncher",
    "/r:$(Join-Path $netDir 'System.IO.Compression.dll')",
    "/r:$(Join-Path $netDir 'System.IO.Compression.FileSystem.dll')")
& $csc @cscArgs $cs $single
if ($LASTEXITCODE -ne 0) { throw "csc failed" }
$verFile = Join-Path $app "VERSION"
$initPy = Join-Path $app "robot_station\__init__.py"
$versions = @(Select-String -LiteralPath $initPy -Pattern '^__version__\s*=\s*"([^"]+)"')
if ($versions.Count -ne 1) { throw "Missing or conflicting station version" }
$pkgVer = $versions[0].Matches[0].Groups[1].Value
@(
    $pkgVer,
    ("packed " + (Get-Date -Format "yyyy-MM-dd HH:mm:ss")),
    $(if ($pinocchioPy) { "pinocchio=bundled" } else { "pinocchio=skipped (station G(q)+MIT)" })
) | Set-Content -Encoding ascii $verFile

$inventoryArgs = @("inventory", "windows", $app)
if (-not $sdk) { $inventoryArgs += "--allow-no-sdk" }
& $pyExe -I -B -X utf8 $stage @inventoryArgs
if ($LASTEXITCODE -ne 0) { throw "Application inventory failed" }

Copy-Item -Force (Join-Path $PackDir "install_shortcut.vbs") $OutDir
Copy-Item -Force (Join-Path $PackDir "FAFU_station-refactor.ico") $OutDir
Copy-Item -Force (Join-Path $PackDir "install_user.bat") (Join-Path $OutDir "Install.bat")
Copy-Item -Force (Join-Path $PackDir "uninstall_user.bat") (Join-Path $OutDir "Uninstall.bat")
Copy-Item -Force (Join-Path $Repo "start_live_arm.bat") (Join-Path $OutDir "StartLive.bat")
# Both launcher names use the same ASCII source. Do not pick a different user .bat.
$liveName = (-join ([char]0x542F, [char]0x52A8, [char]0x771F, [char]0x673A)) + ".bat"
Copy-Item -LiteralPath (Join-Path $Repo "start_live_arm.bat") -Destination (Join-Path $OutDir $liveName)

$readme = @"
FAFU_station (refactor preview) - private runtime
===================================

Build $pkgVer. Check the release and acceptance record before distribution.
This folder contains the unpacked runtime. The single-file package is
  dist\FAFU_station-refactor.exe

This folder is self-contained. It does NOT install Python for Windows,
does not add Python to PATH, and does not change other Python environments.

First run of the sendable exe
- Plug the arm USB into THIS PC
- Double-click dist\FAFU_station-refactor.exe
- It unpacks to %LOCALAPPDATA%\FAFU_station-refactor and opens the control window
- A desktop shortcut is created in the background
- In Overview and Connection, choose the serial port and click Connect
- Check feedback, then click Enable; connecting does not enable the motors

If you run THIS folder instead
- Double-click FAFU_station-refactor.exe (or 启动真机.bat) here
- Keep this whole folder together

Later
- Double-click the desktop FAFU_station-refactor shortcut
- Before updating, finish jobs, check device state and disconnect. Close the windows.
  Request idle shutdown with runtime\python310\python.exe app\run_station.py --stop-idle.
  Install the new package only after the station has exited.

Uninstall
- Exit the station and stop the local service. Then run Uninstall.bat.
- The recordings folder holds trajectories, programs and settings.
  Uninstall.bat keeps it. Back it up before changing computers.

USB
- Official fafu_arm_sdk must be inside app\vendor\fafu_arm_sdk
- Windows must see a COM port (USB serial driver is system-wide; this package cannot isolate kernel drivers)

Gravity
- Default build skips pinocchio. Live Gravity / Gra+Fri use station G(q)
  plus SDK apply_compensation_torque. Pass -WithPinocchio on a conda py310
  machine if you want SDK gravity_compensation_step.

Simulation
- In Overview and Connection, choose Local Simulation, then click Connect
"@
$readme | Set-Content -Encoding utf8 (Join-Path $OutDir "Readme.txt")

Write-Host ""
Write-Host "OK folder: $OutDir"
Write-Host "Launcher: $exe"
Write-Host "Python:   $pyExe"
if ($sdk) { Write-Host "SDK:      $sdkDest" } else { Write-Host "SDK:      (missing)" }
if ($pinocchioPy) { Write-Host "pinocchio: $pinocchioPy" } else { Write-Host "pinocchio: (skipped)" }

if ($SkipSingleExe) {
    Write-Host "Skipped single-exe pack (-SkipSingleExe). Folder is for USB-stick / debug."
} elseif (-not $sdk) {
    Write-Warning "SDK missing; not packing the sendable exe (live USB would not work). Place fafu_arm_sdk next to the repo and rebuild. Folder is still at $OutDir"
} else {
    $packSingle = Join-Path $PackDir "pack_single_exe.ps1"
    Write-Host "Packing sendable single exe..."
    & $packSingle -SourceDir $OutDir -Force:$Force -OutExe (Join-Path (Split-Path $OutDir) "FAFU_station-refactor.exe")
    if ($LASTEXITCODE -ne 0) { throw "pack_single_exe.ps1 failed" }
    Write-Host "Send: $(Join-Path (Split-Path $OutDir) 'FAFU_station-refactor.exe')"
}
