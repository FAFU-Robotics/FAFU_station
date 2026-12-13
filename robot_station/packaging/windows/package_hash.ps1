# No implicit module loading. Windows PowerShell may inherit another host's PSModulePath.
function Get-PackageHashBytes([string]$Path) {
    $stream = [IO.File]::OpenRead($Path)
    try {
        $sha = [System.Security.Cryptography.SHA256]::Create()
        try { return ,$sha.ComputeHash($stream) } finally { $sha.Dispose() }
    } finally {
        $stream.Dispose()
    }
}

function Get-PackageHashHex([string]$Path) {
    return [BitConverter]::ToString((Get-PackageHashBytes $Path)).Replace("-", "")
}
