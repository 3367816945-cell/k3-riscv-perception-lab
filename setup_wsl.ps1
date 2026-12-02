[CmdletBinding()]
param(
    [switch]$SkipBootstrap
)

$ErrorActionPreference = "Stop"
$env:WSL_UTF8 = "1"

$ProjectRoot = $PSScriptRoot
$DistroName = "K3-Lab"
$WslRoot = Join-Path $ProjectRoot "wsl\K3-Lab"
$Archive = Join-Path $ProjectRoot "wsl\ubuntu-22.04-rootfs.tar.gz"
$ArchiveUrl = "https://cloud-images.ubuntu.com/wsl/jammy/current/ubuntu-jammy-wsl-amd64-ubuntu22.04lts.rootfs.tar.gz"

if (-not (Test-Path -LiteralPath (Join-Path $ProjectRoot "wsl"))) {
    New-Item -ItemType Directory -Path (Join-Path $ProjectRoot "wsl") | Out-Null
}

if (-not (Test-Path -LiteralPath $Archive) -or (Get-Item -LiteralPath $Archive).Length -lt 300MB) {
    Write-Host "Downloading Ubuntu 22.04 WSL rootfs to $Archive"
    & curl.exe -L --fail --retry 3 --output $Archive $ArchiveUrl
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to download the Ubuntu rootfs."
    }
}

$installed = (& wsl.exe --list --quiet) | ForEach-Object { $_.Trim() }
if ($installed -notcontains $DistroName) {
    Write-Host "Importing $DistroName into $WslRoot"
    & wsl.exe --import $DistroName $WslRoot $Archive --version 2
    if ($LASTEXITCODE -ne 0) {
        throw "wsl --import failed with exit code $LASTEXITCODE."
    }
}

$wslProject = $ProjectRoot.Replace("\", "/")
if ($wslProject -match "^([A-Za-z]):/(.*)$") {
    $wslProject = "/mnt/$($matches[1].ToLowerInvariant())/$($matches[2])"
}

if (-not $SkipBootstrap) {
    Write-Host "Installing K3 lab dependencies inside $DistroName"
    & wsl.exe -d $DistroName -u root -e bash -lc "cd '$wslProject' && bash ./scripts/bootstrap.sh"
    if ($LASTEXITCODE -ne 0) {
        throw "K3-Lab bootstrap failed with exit code $LASTEXITCODE."
    }
}

Write-Host ""
Write-Host "K3-Lab is ready."
Write-Host "Windows path : $WslRoot"
Write-Host "WSL path     : $wslProject"
Write-Host "Enter with   : .\lab.ps1 shell"

