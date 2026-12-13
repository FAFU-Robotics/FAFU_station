# Wrap dist\FAFU_station-refactor\ into one sendable exe:
#   dist\FAFU_station-refactor.exe  = SingleFileLauncher stub + zip + 48-byte footer
#
# The customer double-clicks that file. It unpacks to
# %LOCALAPPDATA%\FAFU_station-refactor and starts the thin launcher there.
#
# Usage:
#   powershell -ExecutionPolicy Bypass -File packaging\windows\pack_single_exe.ps1
#   powershell -File packaging\windows\pack_single_exe.ps1 -SourceDir D:\path\FAFU_station-refactor
#   powershell -File packaging\windows\pack_single_exe.ps1 -AllowNoSdk

[CmdletBinding()]
param(
    [string]$SourceDir = "",
    [string]$OutExe = "",
    [switch]$AllowNoSdk,
    [switch]$Force
)

$ErrorActionPreference = "Stop"

. (Join-Path $PSScriptRoot "package_hash.ps1")
$PackDir = $PSScriptRoot
$Repo = (Resolve-Path (Join-Path $PackDir "..\..")).Path
if (-not $SourceDir) {
    $SourceDir = Join-Path $Repo "dist\FAFU_station-refactor"
}
if (-not $OutExe) {
    $OutExe = Join-Path $Repo "dist\FAFU_station-refactor.exe"
}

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

function Get-NetDir {
    $csc = Get-Csc
    return Split-Path $csc
}

$SourceDir = [IO.Path]::GetFullPath($SourceDir).TrimEnd('\')
$OutExe = [IO.Path]::GetFullPath($OutExe)
if ($OutExe.StartsWith("$SourceDir\", [StringComparison]::OrdinalIgnoreCase) -or
    [IO.Path]::GetExtension($OutExe) -ne ".exe") {
    throw "Write the single exe outside the portable folder."
}
if (-not (Test-Path -LiteralPath $SourceDir -PathType Container)) {
    throw "Portable folder missing: $SourceDir  (run build_portable.ps1 first)"
}
$python = Join-Path $SourceDir "runtime\python310\python.exe"
$thin = Join-Path $SourceDir "FAFU_station-refactor.exe"
$desktop = Join-Path $SourceDir "app\station_desktop.py"
if (-not (Test-Path $python)) { throw "missing $python" }
if (-not (Test-Path $thin)) { throw "missing thin launcher $thin" }
if (-not (Test-Path $desktop)) { throw "missing $desktop" }

$sdkCtrl = Join-Path $SourceDir "app\vendor\fafu_arm_sdk\fafu_robot_python\fafu_robot_controller.py"
$placeholder = Join-Path $SourceDir "app\vendor\PUT_SDK_HERE.txt"
if (-not (Test-Path $sdkCtrl)) {
    $msg = "SDK not inside the portable folder. Live USB will not work. Rebuild without -SkipSdk, with fafu_arm_sdk next to the repo."
    if ($AllowNoSdk) {
        Write-Warning $msg
    } else {
        throw $msg
    }
}
if ((Test-Path $placeholder) -and -not $AllowNoSdk) {
    throw "Package still has PUT_SDK_HERE.txt. Do not send this exe for live USB."
}

$verifyArgs = @("verify", "windows", (Join-Path $SourceDir "app"), "--wrapping")
if ($AllowNoSdk) { $verifyArgs += "--allow-no-sdk" }
$sdkJson = & $python -I -B -X utf8 (Join-Path $PackDir "..\stage_assets.py") @verifyArgs --sdk-json
if ($LASTEXITCODE -ne 0) { throw "Refusing to wrap stale, private or incompatible station files" }
$sdkInfo = ConvertFrom-Json -InputObject $sdkJson

$dest = Split-Path $OutExe
$name = [IO.Path]::GetFileName($OutExe)
New-Item -ItemType Directory -Force -Path $dest | Out-Null
$manifestPath = Join-Path $dest "BUILD_MANIFEST.json"
$work = Join-Path $dest (".fafu-pack-" + [guid]::NewGuid().ToString("N"))
$payload = Join-Path $work "single-exe-payload.zip"
$stub = Join-Path $work "FAFU_station-refactor-stub.exe"
$candidate = Join-Path $work $name
$report = Join-Path $work "BUILD_MANIFEST.json"
if ($stub -eq $candidate) { throw "Output name reserved for the launcher stub." }

New-Item -ItemType Directory -Path $work | Out-Null
try {
    Write-Host "Zipping $SourceDir"
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [System.IO.Compression.ZipFile]::CreateFromDirectory(
        (Resolve-Path -LiteralPath $SourceDir).Path,
        $payload,
        [System.IO.Compression.CompressionLevel]::Optimal,
        $false
    )
    $zipLen = (Get-Item $payload).Length
    if ($zipLen -lt 64) { throw "payload zip is empty" }
    Write-Host ("Payload zip: {0:N1} MB" -f ($zipLen / 1MB))

    $hashBytes = Get-PackageHashBytes $payload
    $hashHex = ([System.BitConverter]::ToString($hashBytes)).Replace("-", "")
    Write-Host "Payload SHA-256: $hashHex"

    Write-Host "Compiling single-file stub"
    $csc = Get-Csc
    $netDir = Get-NetDir
    $cs = Join-Path $PackDir "SingleFileLauncher.cs"
    $ico = Join-Path $PackDir "FAFU_station-refactor.ico"
    $cscArgs = @(
        "/nologo", "/target:winexe", "/platform:anycpu", "/utf8output",
        "/out:$stub",
        "/r:System.dll",
        "/r:System.Windows.Forms.dll",
        "/r:System.Drawing.dll",
        "/r:$(Join-Path $netDir 'System.IO.Compression.dll')",
        "/r:$(Join-Path $netDir 'System.IO.Compression.FileSystem.dll')"
    )
    if (Test-Path $ico) { $cscArgs += "/win32icon:$ico" }
    & $csc @cscArgs $cs
    if ($LASTEXITCODE -ne 0) { throw "csc SingleFileLauncher.cs failed" }

    Write-Host "Writing $candidate"
    $outStream = [System.IO.File]::Create($candidate)
    try {
        $stubStream = [System.IO.File]::OpenRead($stub)
        try { $stubStream.CopyTo($outStream) } finally { $stubStream.Close() }
        $zipStream = [System.IO.File]::OpenRead($payload)
        try { $zipStream.CopyTo($outStream) } finally { $zipStream.Close() }
        $outStream.Write($hashBytes, 0, 32)
        $lenBytes = [System.BitConverter]::GetBytes([int64]$zipLen)
        $outStream.Write($lenBytes, 0, 8)
        $magic = [System.Text.Encoding]::ASCII.GetBytes("FAFUEXE1")
        $outStream.Write($magic, 0, 8)
    } finally {
        $outStream.Close()
    }

    $finalLen = (Get-Item -LiteralPath $candidate).Length
    $expect = (Get-Item $stub).Length + $zipLen + 48
    if ($finalLen -ne $expect) {
        throw "output size $finalLen != stub+zip+footer $expect"
    }

    $exeHashHex = Get-PackageHashHex $candidate
    $version = (Get-Content -TotalCount 1 -Encoding utf8 -LiteralPath (Join-Path $SourceDir "app\VERSION")).Trim()

    $manifest = [ordered]@{
        version         = $version
        sdk             = $sdkInfo
        assets_sha256   = Get-PackageHashHex (Join-Path $SourceDir "app\BUILD_ASSETS.json")
        built           = (Get-Date).ToString("s")
        exe             = [System.IO.Path]::GetFileName($candidate)
        exe_bytes       = $finalLen
        exe_sha256      = $exeHashHex
        payload_sha256  = $hashHex
        zip_bytes       = $zipLen
        magic           = "FAFUEXE1"
    }
    ($manifest | ConvertTo-Json -Depth 5) | Set-Content -Encoding utf8 -LiteralPath $report
    Write-Host "Exe SHA-256: $exeHashHex"
    $verify = Join-Path $PackDir "verify_portable.ps1"
    & $verify -SourceDir $SourceDir -Exe $candidate -AllowNoSdk:$AllowNoSdk
    if ($LASTEXITCODE -ne 0) { throw "verify_portable.ps1 failed" }

    & (Join-Path $PackDir "save_package.ps1") -Candidate $candidate -Force:$Force
} finally {
    # Only temporary files allocated by this invocation. Never enumerate user files.
    foreach ($item in @($payload, $stub, $candidate, $report)) { [IO.File]::Delete($item) }
    [IO.Directory]::Delete($work)
}
Write-Host "Manifest: $manifestPath"
Write-Host "OK: $OutExe"
Write-Host ("Size: {0:N1} MB" -f ($finalLen / 1MB))
Write-Host "Check the acceptance record before distribution."
