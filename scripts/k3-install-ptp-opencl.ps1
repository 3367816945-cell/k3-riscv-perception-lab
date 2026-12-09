param(
    [string]$Adb = "F:\codex-tmp\android-platform-tools\platform-tools\adb.exe",
    [string]$Serial = "",
    [string]$Manifest = "F:\riscv_k3开发\config\k3-tools-packages.json",
    [string]$Cache = "F:\codex-tmp\k3-packages\debs",
    [string]$RemoteRoot = "/root/k3-packages"
)

$ErrorActionPreference = "Stop"
$manifestData = Get-Content -Raw -LiteralPath $Manifest | ConvertFrom-Json
New-Item -ItemType Directory -Force -Path $Cache | Out-Null

$adbArgs = @()
if ($Serial) {
    $adbArgs = @("-s", $Serial)
}
$devices = @(& $Adb @adbArgs devices | Where-Object { $_ -match "\sdevice$" })
if ($devices.Count -ne 1) {
    throw "Expected exactly one ADB device, found $($devices.Count). Set -Serial."
}

$localFiles = @()
foreach ($package in $manifestData.packages) {
    $fileName = Split-Path $package.path -Leaf
    $file = Join-Path $Cache $fileName
    if (-not (Test-Path -LiteralPath $file)) {
        $url = $manifestData.base_url + $package.path
        Invoke-WebRequest -Uri $url -OutFile $file -UseBasicParsing -TimeoutSec 120
    }
    $sha = (Get-FileHash -Algorithm SHA256 -LiteralPath $file).Hash.ToLowerInvariant()
    if ($sha -ne $package.sha256.ToLowerInvariant()) {
        throw "SHA-256 mismatch for $($package.name): $sha"
    }
    $localFiles += $file
}

& $Adb @adbArgs shell "mkdir -p '$RemoteRoot'"
foreach ($file in $localFiles) {
    & $Adb @adbArgs push $file "$RemoteRoot/"
    if ($LASTEXITCODE -ne 0) {
        throw "adb push failed: $file"
    }
}

$fileNames = $localFiles | ForEach-Object { Split-Path $_ -Leaf }
$installCommand = "cd '$RemoteRoot' && dpkg -i " +
    (($fileNames | ForEach-Object { "'$_'" }) -join " ") +
    " && ldconfig && dpkg --audit"
& $Adb @adbArgs shell $installCommand
if ($LASTEXITCODE -ne 0) {
    throw "dpkg installation failed"
}

& $Adb @adbArgs shell "for tool in ptp4l phc2sys pmc ppstest clinfo; do printf '%s=' `$tool; command -v `$tool || true; done; clinfo -l"
