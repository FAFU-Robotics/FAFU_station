# Keep a previous verified pair until both new files can be installed.
# Only called by pack_single_exe.ps1 after the offline checks.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Candidate,
    [switch]$Force
)
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "package_hash.ps1")
$Candidate = [IO.Path]::GetFullPath($Candidate)
$name = [IO.Path]::GetFileName($Candidate)
$work = Split-Path $Candidate
$dest = Split-Path $work
if ((Split-Path $work -Leaf) -cnotmatch '^\.fafu-pack-[a-f0-9]{32}$' -or
    [IO.Path]::GetExtension($Candidate) -ne ".exe" -or
    ((Get-Item -Force -LiteralPath $work).Attributes -band [IO.FileAttributes]::ReparsePoint)) {
    throw "Invalid package staging directory."
}
$report = Join-Path $work "BUILD_MANIFEST.json"
$OutExe = Join-Path $dest $name
$manifestPath = Join-Path $dest "BUILD_MANIFEST.json"

function Assert-ManifestPair([string]$Image, [string]$Manifest) {
    foreach ($file in @($Image, $Manifest)) {
        $entry = Get-Item -LiteralPath $file -Force
        if ($entry.PSIsContainer -or ($entry.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
            throw "Expected a regular package file: $file"
        }
    }
    $data = Get-Content -Raw -Encoding utf8 -LiteralPath $Manifest | ConvertFrom-Json
    if ($data.exe -cne $name -or $data.magic -cne "FAFUEXE1" -or
        $data.exe_sha256 -ne (Get-PackageHashHex $Image)) {
        throw "manifest-mismatch $Manifest"
    }
}

Assert-ManifestPair $Candidate $report
try {
    $lock = [IO.FileStream]::new((Join-Path $dest ".fafu-package.lock"), [IO.FileMode]::CreateNew,
        [IO.FileAccess]::Write, [IO.FileShare]::None, 1, [IO.FileOptions]::DeleteOnClose)
} catch {
    throw "package-lock $($_.Exception.Message)"
}
$phase = "check-output"
$old = $null
$moved = $false
try {
    if ((Test-Path -LiteralPath $OutExe) -or (Test-Path -LiteralPath $manifestPath)) {
        if (-not $Force -or -not (Test-Path -LiteralPath $manifestPath -PathType Leaf) -or
            -not (Test-Path -LiteralPath $OutExe -PathType Leaf)) {
            throw "Use a new directory, or -Force to keep a complete previous package in a backup folder."
        }
        Assert-ManifestPair $OutExe $manifestPath
        $old = Join-Path $dest ("package-previous-" + [guid]::NewGuid().ToString("N"))
        New-Item -ItemType Directory -Path $old | Out-Null
        $phase = "save-old-image"
        [IO.File]::Move($OutExe, (Join-Path $old $name))
        $phase = "save-old-report"
        [IO.File]::Move($manifestPath, (Join-Path $old "BUILD_MANIFEST.json"))
        Write-Host "Previous package preserved: $old"
    }
    $phase = "place-image"
    [IO.File]::Move($candidate, $OutExe)
    $moved = $true
    $phase = "place-report"
    [IO.File]::Move($report, $manifestPath)
} catch {
    if ($moved) { [IO.File]::Move($OutExe, $candidate) }
    if ($old) {
        foreach ($item in @($name, "BUILD_MANIFEST.json")) {
            $backup = Join-Path $old $item
            if (Test-Path -LiteralPath $backup -PathType Leaf) {
                [IO.File]::Move($backup, (Join-Path $dest $item))
            }
        }
        [IO.Directory]::Delete($old)
    }
    throw "$phase $($_.Exception.Message)"
} finally {
    $lock.Dispose()
}
