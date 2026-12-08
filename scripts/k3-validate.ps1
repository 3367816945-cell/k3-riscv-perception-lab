param(
    [string]$Adb = "F:\codex-tmp\android-platform-tools\platform-tools\adb.exe",
    [string]$Serial = "",
    [string]$DatasetDir = "F:\riscv_k3开发\artifacts\datasets\static_room_async_20261117",
    [ValidateSet("quick", "full", "stress")]
    [string]$Mode = "quick",
    [switch]$SkipDataset,
    [string]$RemoteRoot = "/root/k3-real-validation"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $Adb)) {
    throw "adb not found: $Adb"
}

$adbDeviceArgs = @()
if ($Serial) {
    $adbDeviceArgs = @("-s", $Serial)
}

& $Adb @adbDeviceArgs start-server | Out-Null
$deviceLines = & $Adb @adbDeviceArgs devices
$connected = @($deviceLines | Where-Object { $_ -match "\sdevice$" })
if ($connected.Count -ne 1) {
    throw "Expected exactly one ADB device, found $($connected.Count). Set -Serial."
}

$stamp = Get-Date -Format "yyyyMMddTHHmmss"
$localOut = "F:\codex-tmp\k3-real-validation\$stamp"
New-Item -ItemType Directory -Force $localOut | Out-Null

function Invoke-AdbShell([string]$Command) {
    & $Adb @adbDeviceArgs shell $Command
    if ($LASTEXITCODE -ne 0) {
        throw "adb shell failed ($LASTEXITCODE): $Command"
    }
}

function Push-File([string]$Local, [string]$Remote) {
    if (-not (Test-Path -LiteralPath $Local)) {
        throw "missing local file: $Local"
    }
    & $Adb @adbDeviceArgs push $Local $Remote | Out-Null
    if ($LASTEXITCODE -ne 0) {
        throw "adb push failed: $Local -> $Remote"
    }
}

$remoteSrc = "$RemoteRoot/src"
$remoteTools = "$RemoteRoot/tools"
$remoteInclude = "$RemoteRoot/include"
$remoteScripts = "$RemoteRoot/scripts"
$remoteDataset = "$RemoteRoot/datasets/static_room"

Invoke-AdbShell "mkdir -p '$remoteSrc' '$remoteTools' '$remoteInclude' '$remoteScripts' '$remoteDataset'"

Push-File "F:\riscv_k3开发\src\vgicp_probe.cpp" "$remoteSrc/vgicp_probe.cpp"
Push-File "F:\riscv_k3开发\src\livox_record_format.h" "$remoteSrc/livox_record_format.h"
Push-File "F:\riscv_k3开发\src\platform_probe.cpp" "$remoteSrc/platform_probe.cpp"
Push-File "F:\riscv_k3开发\third_party\Livox-SDK2\include\livox_lidar_def.h" "$remoteInclude/livox_lidar_def.h"
Push-File "F:\riscv_k3开发\tools\k3_hmp_probe.cpp" "$remoteTools/k3_hmp_probe.cpp"
Push-File "F:\riscv_k3开发\tools\k3_vector_throughput.cpp" "$remoteTools/k3_vector_throughput.cpp"
Push-File "F:\riscv_k3开发\tools\rvv_intrinsic_probe.cpp" "$remoteTools/rvv_intrinsic_probe.cpp"
Push-File "F:\riscv_k3开发\tools\opencl_probe.cpp" "$remoteTools/opencl_probe.cpp"
Push-File "F:\riscv_k3开发\scripts\k3_validate.sh" "$remoteScripts/k3_validate.sh"
Push-File "F:\riscv_k3开发\scripts\k3_time_sync_probe.sh" "$remoteScripts/k3_time_sync_probe.sh"

if (-not $SkipDataset) {
    if (-not (Test-Path -LiteralPath $DatasetDir)) {
        throw "dataset directory not found: $DatasetDir"
    }
    foreach ($name in @("points.bin", "imu.bin")) {
        $localPath = Join-Path $DatasetDir $name
        $remotePath = "$remoteDataset/$name"
        if (-not (Test-Path -LiteralPath $localPath)) {
            throw "missing dataset file: $localPath"
        }
        $localHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $localPath).Hash.ToLowerInvariant()
        $remoteOutput = & $Adb @adbDeviceArgs shell "sha256sum '$remotePath' 2>/dev/null"
        $remoteHash = ""
        if ($remoteOutput) {
            $remoteHash = ($remoteOutput -split "\s+")[0].ToLowerInvariant()
        }
        if ($remoteHash -ne $localHash) {
            Push-File $localPath $remotePath
            $remoteOutput = & $Adb @adbDeviceArgs shell "sha256sum '$remotePath'"
            $remoteHash = ($remoteOutput -split "\s+")[0].ToLowerInvariant()
        }
        if ($remoteHash -ne $localHash) {
            throw "dataset hash mismatch for $name"
        }
    }
}

Invoke-AdbShell "chmod +x '$remoteScripts/k3_validate.sh'"

$remoteOut = "$RemoteRoot/out/$stamp"
$command = "cd '$RemoteRoot' && K3_VALIDATION_MODE='$Mode' K3_DATASET_DIR='$remoteDataset' '$remoteScripts/k3_validate.sh' '$remoteOut'"
$consoleLog = Join-Path $localOut "console.log"
& $Adb @adbDeviceArgs shell $command 2>&1 | Tee-Object -FilePath $consoleLog
if ($LASTEXITCODE -ne 0) {
    throw "board validation failed; inspect $consoleLog"
}

& $Adb @adbDeviceArgs pull $remoteOut (Join-Path $localOut "board")
if ($LASTEXITCODE -ne 0) {
    throw "could not pull validation results"
}

$boardOut = Join-Path $localOut "board"
$statusPath = Join-Path $boardOut "step-status.tsv"
$failed = @()
if (Test-Path -LiteralPath $statusPath) {
    $steps = Import-Csv -Delimiter "`t" -LiteralPath $statusPath
    $failed = @($steps | Where-Object { $_.result -like "FAIL*" })
    $skipped = @($steps | Where-Object { $_.result -like "SKIP*" })
    Write-Host ("Validation steps: {0} total, {1} failed, {2} skipped" -f $steps.Count, $failed.Count, $skipped.Count)
    $steps | Format-Table step, result -AutoSize
} else {
    throw "board did not produce step-status.tsv; inspect $localOut"
}

Write-Host "Validation results: $localOut"

if ($failed.Count -gt 0) {
    throw "$($failed.Count) validation step(s) failed; inspect $localOut"
}
