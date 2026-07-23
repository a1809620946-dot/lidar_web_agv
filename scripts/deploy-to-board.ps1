[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [switch]$Build
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$repoRoot = Split-Path -Parent $PSScriptRoot
$sourceRoot = Join-Path $repoRoot "board"
$packages = @("simple_follower_ros2", "wheeltec_robot_nav2")

if (-not (Test-Path -LiteralPath $KeyPath)) {
    throw "SSH key not found: $KeyPath"
}
foreach ($package in $packages) {
    if (-not (Test-Path -LiteralPath (Join-Path $sourceRoot "$package\package.xml"))) {
        throw "Package is incomplete: $package"
    }
}

$target = "${BoardUser}@${BoardHost}"
$timestamp = Get-Date -Format "yyyyMMdd-HHmmss"
$backupCommand = "mkdir -p ~/s100-backups && tar -czf ~/s100-backups/source-$timestamp.tar.gz -C ~/wheeltec_ros2/src simple_follower_ros2 wheeltec_robot_nav2"
& ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $target $backupCommand
if ($LASTEXITCODE -ne 0) {
    throw "Board backup failed; deployment was not started."
}

foreach ($package in $packages) {
    $localPath = Join-Path $sourceRoot $package
    & scp -q -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 -r $localPath "${target}:/home/wheeltec/wheeltec_ros2/src/"
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to deploy $package. Board backup: source-$timestamp.tar.gz"
    }
}

if ($Build) {
    $buildCommand = "source /opt/ros/humble/setup.bash && cd ~/wheeltec_ros2 && colcon build --packages-select simple_follower_ros2 wheeltec_robot_nav2 --symlink-install"
    & ssh -i $KeyPath -o BatchMode=yes $target "bash -lc '$buildCommand'"
    if ($LASTEXITCODE -ne 0) {
        throw "Deployment copied files, but the board build failed. Backup: source-$timestamp.tar.gz"
    }
}

Write-Host "Deployment complete. Board backup: ~/s100-backups/source-$timestamp.tar.gz"
Write-Host "No services were restarted."
