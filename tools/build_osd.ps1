# Build the S1 firmware and archive the binary with the git revision in its name.
# Usage:  .\tools\build_osd.ps1            (default target: sieon/s1)
param(
    [string]$TargetDir = "target/sieon/s1"
)

$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot
$dir = Join-Path $repo $TargetDir

Push-Location $dir
try {
    scons -j8
    if ($LASTEXITCODE -ne 0) {
        Write-Host "build failed ($LASTEXITCODE)"
        exit $LASTEXITCODE
    }

    $hash = (git -C $repo rev-parse --short HEAD)
    $dirty = (git -C $repo status --porcelain | Measure-Object).Count
    $stamp = Get-Date -Format "yyyyMMdd_HHmm"
    $suffix = if ($dirty -gt 0) { "dirty" } else { "clean" }

    $archive = Join-Path $dir "build\archive"
    New-Item -ItemType Directory -Force -Path $archive | Out-Null

    $bin = Join-Path $dir "build\fmt_sieon-s1.bin"
    $dst = Join-Path $archive ("fmt_sieon-s1_{0}_{1}_{2}.bin" -f $stamp, $hash, $suffix)
    Copy-Item $bin $dst -Force

    Write-Host ("archived: {0}" -f $dst)
    Write-Host ("size: {0} bytes" -f (Get-Item $dst).Length)
} finally {
    Pop-Location
}
