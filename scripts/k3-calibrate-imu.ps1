param(
    [double]$Seconds = 25.0,
    [string]$UdpHost = "192.168.100.150",
    [string]$Adb = "F:\codex-tmp\android-platform-tools\platform-tools\adb.exe"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot

& $Adb start-server | Out-Null
$devices = (& $Adb devices) | Where-Object { $_ -match "\sdevice$" }
if ($devices.Count -lt 1) {
    throw "No K3 ADB device detected."
}

Write-Host "=== SkylandX C01 + K3 自动轴向与外参标定 ===" -ForegroundColor Cyan
Write-Host "操作提示（总共 $Seconds 秒）：" -ForegroundColor Yellow
Write-Host "  1) 前 3 秒：把雷达平稳静止放在桌上（自动测陀螺零偏与重力）"
Write-Host "  2) 后 $([int]($Seconds - 3)) 秒：拿起雷达缓慢做三轴激励（水平左右转 -> 抬头低头 -> 左右歪头 -> 画 8 字）"
Write-Host ""

& $Adb push "$RepoRoot\tools\calibrate_lidar_imu.py" /root/k3-skylandx/tools/calibrate_lidar_imu.py | Out-Null
& $Adb push "$RepoRoot\tools\skylandx_protocol.py" /root/k3-skylandx/tools/skylandx_protocol.py | Out-Null
& $Adb push "$RepoRoot\tools\skylandx_record.py" /root/k3-skylandx/tools/skylandx_record.py | Out-Null

$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$recDir = "/root/k3-skylandx/calib_$stamp"
$outDir = "/root/k3-skylandx/calib_out_$stamp"
$remoteCalib = "/root/k3-skylandx/skylandx_imu_calib.json"
$localCalib = "$RepoRoot\config\skylandx_imu_calib.json"

Write-Host "[1/3] 正在录制 $Seconds 秒雷达 + 200Hz IMU 原始数据..." -ForegroundColor Green
& $Adb shell "python3 /root/k3-skylandx/tools/skylandx_record.py --host $UdpHost --seconds $Seconds --output $recDir"
if ($LASTEXITCODE -ne 0) { throw "Recording failed!" }

Write-Host "[2/3] 正在用纯激光点面配准解算轨迹（无 IMU 依赖）..." -ForegroundColor Green
& $Adb shell "/root/k3-skylandx/bin/vgicp_probe --points $recDir/points.bin --imu $recDir/imu.bin --output $outDir --handheld --no-deskew --threads 8 --print-every 50"
if ($LASTEXITCODE -ne 0) { throw "LiDAR trajectory estimation failed!" }

Write-Host "[3/3] 正在拉回数据并自动拟合 IMU 轴向映射、3x3 外参旋转矩阵与时间偏移..." -ForegroundColor Green
$localTmp = "$RepoRoot\artifacts\calib_$stamp"
New-Item -ItemType Directory -Force $localTmp | Out-Null
& $Adb pull "$recDir/imu.bin" "$localTmp\imu.bin" | Out-Null
& $Adb pull "$outDir/trajectory.csv" "$localTmp\trajectory.csv" | Out-Null

python "$RepoRoot\tools\calibrate_lidar_imu.py" --imu "$localTmp\imu.bin" --trajectory "$localTmp\trajectory.csv" --output "$localCalib" --static-s 2.0
if ($LASTEXITCODE -ne 0) { throw "Calibration script failed!" }

& $Adb push "$localCalib" "$remoteCalib" | Out-Null
Write-Host ""
Write-Host "标定完成！已同步保存到：" -ForegroundColor Cyan
Write-Host "  - K3: $remoteCalib"
Write-Host "  - PC: $localCalib"
Write-Host "下次运行紧耦合 LIO IEKF 时直接追加：--calib $remoteCalib --lio-iekf" -ForegroundColor Green
