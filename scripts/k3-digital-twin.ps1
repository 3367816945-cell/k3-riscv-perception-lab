param(
    [ValidateSet("live", "replay", "preview")]
    [string]$Mode = "live",
    [double]$Seconds = 30.0,
    [int]$Port = 8088,
    [string]$UdpHost = "192.168.100.150",
    [string]$DatasetDir = "/root/k3-skylandx/live_10s",
    [string]$Adb = "F:\codex-tmp\android-platform-tools\platform-tools\adb.exe"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot

if ($Mode -eq "preview") {
    Write-Host "[K3 Digital Twin] Starting local offline 3D preview on http://127.0.0.1:$Port/ ..." -ForegroundColor Cyan
    python "$RepoRoot\demo_web\twin_server.py" --mode pcd --port $Port --seconds 10 --replay-fps 12
    exit $LASTEXITCODE
}

if (-not (Test-Path -LiteralPath $Adb)) {
    throw "adb not found at $Adb"
}

& $Adb start-server | Out-Null
$devices = (& $Adb devices) | Where-Object { $_ -match "\sdevice$" }
if ($devices.Count -lt 1) {
    throw "No K3 ADB device detected. Power on K3 and connect USB, or run with -Mode preview."
}

Write-Host "[1/4] Syncing latest SLAM engine and WebGL2 Digital Twin to K3..." -ForegroundColor Cyan
& $Adb shell "mkdir -p /root/k3-skylandx/build/src /root/k3-skylandx/demo_web /root/k3-skylandx/bin"
& $Adb push "$RepoRoot\src\vgicp_probe.cpp" /root/k3-skylandx/build/src/vgicp_probe.cpp
& $Adb push "$RepoRoot\demo_web\twin_server.py" /root/k3-skylandx/demo_web/twin_server.py
& $Adb push "$RepoRoot\demo_web\index.html" /root/k3-skylandx/demo_web/index.html

Write-Host "[2/4] Compiling native RV64GCV binary on K3..." -ForegroundColor Cyan
& $Adb shell "g++ -O3 -std=c++17 -march=rv64gcv -pthread -I/root/k3-skylandx/build/include -I/root/k3-skylandx/build/src /root/k3-skylandx/build/src/vgicp_probe.cpp -o /root/k3-skylandx/bin/vgicp_probe"
if ($LASTEXITCODE -ne 0) { throw "K3 compilation failed!" }

Write-Host "[3/4] Forwarding K3 port $Port -> http://127.0.0.1:$Port/ ..." -ForegroundColor Cyan
& $Adb forward "tcp:$Port" "tcp:$Port" | Out-Null

$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$outDir = "/root/k3-skylandx/twin_$stamp"

Write-Host "[4/4] Launching K3 Real-Time 3D Digital Twin (Mode=$Mode, Seconds=$Seconds)!" -ForegroundColor Green
Write-Host "      >>> Open browser: http://127.0.0.1:$Port/ <<<" -ForegroundColor Yellow

if ($Mode -eq "live") {
    & $Adb shell "python3 /root/k3-skylandx/demo_web/twin_server.py --mode live --port $Port --udp-host $UdpHost --seconds $Seconds --preset handheld --frame-ms 100 --threads 8 --output $outDir"
} else {
    & $Adb shell "python3 /root/k3-skylandx/demo_web/twin_server.py --mode replay --port $Port --points $DatasetDir/points.bin --imu $DatasetDir/imu.bin --preset high-precision --frame-ms 100 --threads 8 --output $outDir --replay-fps 10"
}
