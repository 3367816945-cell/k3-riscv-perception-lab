<#
.SYNOPSIS
  Package or verify reproducible SkylandX C01 + K3 benchmark datasets with SHA256SUMS.txt.

.EXAMPLE
  # Pull live_10s & calib_25s from K3, zip them, and emit SHA256SUMS.txt for GitHub Releases:
  .\scripts\k3-repro-bundle.ps1 -Action pack

  # Verify downloaded zips against SHA256SUMS.txt:
  .\scripts\k3-repro-bundle.ps1 -Action verify -BundleDir artifacts\repro_bundle
#>
param(
  [ValidateSet("pack", "verify")]
  [string]$Action = "pack",
  [string]$BundleDir = "artifacts\repro_bundle",
  [string]$AdbPath = "F:\codex-tmp\android-platform-tools\platform-tools\adb.exe",
  [string]$DeviceSerial = "COM3K3161280084"
)

$ErrorActionPreference = "Stop"

if ($Action -eq "pack") {
  New-Item -ItemType Directory -Force -Path $BundleDir | Out-Null
  $datasets = @(
    @{ Name = "skylandx_c01_static_10s"; Remote = "/root/k3-skylandx/live_10s" },
    @{ Name = "skylandx_c01_handheld_25s"; Remote = "/root/k3-skylandx/calib_20261230_145617" }
  )

  $sumLines = @()
  foreach ($ds in $datasets) {
    $stage = Join-Path $BundleDir $ds.Name
    if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
    New-Item -ItemType Directory -Force -Path $stage | Out-Null

    Write-Host "[pack] Pulling $($ds.Remote) -> $stage ..."
    & $AdbPath -s $DeviceSerial pull "$($ds.Remote)/points.bin" (Join-Path $stage "points.bin")
    & $AdbPath -s $DeviceSerial pull "$($ds.Remote)/imu.bin" (Join-Path $stage "imu.bin")
    & $AdbPath -s $DeviceSerial pull "$($ds.Remote)/summary.json" (Join-Path $stage "summary.json")

    $zipPath = Join-Path $BundleDir "$($ds.Name).zip"
    if (Test-Path $zipPath) { Remove-Item -Force $zipPath }
    Compress-Archive -Path "$stage\*" -DestinationPath $zipPath -CompressionLevel Optimal
    Remove-Item -Recurse -Force $stage

    $hash = (Get-FileHash -Algorithm SHA256 -Path $zipPath).Hash.ToLowerInvariant()
    $fileName = Split-Path -Leaf $zipPath
    $sumLines += "$hash  $fileName"
    Write-Host "[pack] $fileName  SHA256=$hash"
  }

  $sumFile = Join-Path $BundleDir "SHA256SUMS.txt"
  Set-Content -Path $sumFile -Value ($sumLines -join "`n") -Encoding ascii -NoNewline
  Add-Content -Path $sumFile -Value "`n" -Encoding ascii -NoNewline
  Write-Host "`n[done] Bundle ready in $BundleDir. Upload *.zip and SHA256SUMS.txt to a GitHub Release."
  exit 0
}

if ($Action -eq "verify") {
  $sumFile = Join-Path $BundleDir "SHA256SUMS.txt"
  if (-not (Test-Path $sumFile)) {
    throw "Missing $sumFile"
  }
  $allOk = $true
  foreach ($line in Get-Content $sumFile) {
    $trimmed = $line.Trim()
    if (-not $trimmed) { continue }
    $parts = $trimmed -split "\s+"
    $expected = $parts[0].ToLowerInvariant()
    $name = $parts[1]
    $target = Join-Path $BundleDir $name
    if (-not (Test-Path $target)) {
      Write-Host "[FAIL] Missing file: $name" -ForegroundColor Red
      $allOk = $false
      continue
    }
    $actual = (Get-FileHash -Algorithm SHA256 -Path $target).Hash.ToLowerInvariant()
    if ($actual -eq $expected) {
      Write-Host "[PASS] $name  SHA256 OK" -ForegroundColor Green
    } else {
      Write-Host "[FAIL] $name  expected=$expected actual=$actual" -ForegroundColor Red
      $allOk = $false
    }
  }
  if (-not $allOk) { exit 1 }
  Write-Host "ALL SHA256 CHECKSUMS PASSED"
}
