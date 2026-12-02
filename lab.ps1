[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [ValidateSet("setup", "shell", "validate", "ros2-test", "rv64-vm", "rv64-vm-check", "rv64-vm-verify", "rv64-pointcloud", "rv64-livox", "rv64-livox-live", "k3-probe", "status", "help")]
    [string]$Action = "status"
)

$ErrorActionPreference = "Stop"
$env:WSL_UTF8 = "1"
$ProjectRoot = $PSScriptRoot
$DistroName = "K3-Lab"
$wslProject = $ProjectRoot.Replace("\", "/")
if ($wslProject -match "^([A-Za-z]):/(.*)$") {
    $wslProject = "/mnt/$($matches[1].ToLowerInvariant())/$($matches[2])"
}

function Invoke-LabScript([string]$Script) {
    & wsl.exe -d $DistroName -u root -e bash -lc "cd '$wslProject' && $Script"
    if ($LASTEXITCODE -ne 0) {
        throw "Command failed in $DistroName with exit code $LASTEXITCODE."
    }
}

switch ($Action) {
    "setup" {
        & (Join-Path $ProjectRoot "setup_wsl.ps1")
    }
    "shell" {
        & wsl.exe -d $DistroName -u root -e bash -lc "cd '$wslProject' && exec bash -i"
    }
    "validate" {
        Invoke-LabScript "bash ./scripts/run-local-validation.sh"
    }
    "ros2-test" {
        Invoke-LabScript "bash ./scripts/run-ros2-probe.sh"
    }
    "rv64-vm" {
        Invoke-LabScript "bash ./scripts/run-riscv-vm.sh run"
    }
    "rv64-vm-check" {
        Invoke-LabScript "bash ./scripts/run-riscv-vm.sh check"
    }
    "rv64-vm-verify" {
        Invoke-LabScript "bash ./scripts/run-riscv-vm.sh verify"
    }
    "rv64-pointcloud" {
        Invoke-LabScript "bash ./scripts/run-riscv-vm.sh pcl-verify"
    }
    "rv64-livox" {
        Invoke-LabScript "bash ./scripts/run-livox-crosscheck.sh; bash ./scripts/run-riscv-vm.sh livox-smoke"
    }
    "rv64-livox-live" {
        Invoke-LabScript "bash ./scripts/run-mid360-rv64-probe.sh 20"
    }
    "k3-probe" {
        Invoke-LabScript "bash ./scripts/run-k3-preflight.sh"
    }
    "status" {
        Write-Host "Project: $ProjectRoot"
        Write-Host "Distro : $DistroName"
        & wsl.exe --list --verbose
        Get-PSDrive C, F |
            Select-Object Name,
                @{Name = "UsedGB"; Expression = { [math]::Round($_.Used / 1GB, 1) }},
                @{Name = "FreeGB"; Expression = { [math]::Round($_.Free / 1GB, 1) }} |
            Format-Table -AutoSize
    }
    "help" {
        Write-Host "K3-Lab commands:"
        Write-Host "  .\lab.ps1 validate        Run local validation"
        Write-Host "  .\lab.ps1 shell           Enter K3-Lab"
        Write-Host "  .\lab.ps1 ros2-test       Run the PointCloud2 probe"
        Write-Host "  .\lab.ps1 rv64-vm-verify  Boot and verify Debian RV64"
        Write-Host "  .\lab.ps1 rv64-pointcloud Run point-cloud baseline in RV64"
        Write-Host "  .\lab.ps1 rv64-livox     Cross-build and smoke-test Livox SDK2 in RV64"
        Write-Host "  .\lab.ps1 rv64-livox-live Run RV64 Livox SDK2 against the real network"
        Write-Host "  .\lab.ps1 rv64-vm         Enter Debian RV64 interactively"
        Write-Host "  .\lab.ps1 status          Show environment and disk status"
        Write-Host ""
        Write-Host "Chinese tutorial: $(Join-Path $ProjectRoot 'docs\PLAYGROUND.md')"
    }
}

