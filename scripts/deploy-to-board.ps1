[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [switch]$WebOnly,
    [switch]$Build
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$repoRoot = Split-Path -Parent $PSScriptRoot
$sourceRoot = Join-Path $repoRoot "board"
$sourceDirectories = if ($WebOnly) {
    @("simple_follower_ros2")
} else {
    @("simple_follower_ros2", "wheeltec_robot_nav2")
}
$rosPackages = if ($WebOnly) {
    @("simple_follower_ros2")
} else {
    @("simple_follower_ros2", "wheeltec_nav2")
}

if (-not (Test-Path -LiteralPath $KeyPath)) {
    throw "SSH key not found: $KeyPath"
}
foreach ($directory in $sourceDirectories) {
    if (-not (Test-Path -LiteralPath (Join-Path $sourceRoot "$directory\package.xml"))) {
        throw "Package is incomplete: $directory"
    }
}

$target = "${BoardUser}@${BoardHost}"
$timestamp = Get-Date -Format "yyyyMMdd-HHmmss"
$backupCommand = "mkdir -p ~/s100-backups && tar -czf ~/s100-backups/source-$timestamp.tar.gz -C ~/wheeltec_ros2/src simple_follower_ros2 wheeltec_robot_nav2"
& ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $target $backupCommand
if ($LASTEXITCODE -ne 0) {
    throw "Board backup failed; deployment was not started."
}

foreach ($directory in $sourceDirectories) {
    $localPath = Join-Path $sourceRoot $directory
    & scp -q -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 -r $localPath "${target}:/home/wheeltec/wheeltec_ros2/src/"
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to deploy $directory. Board backup: source-$timestamp.tar.gz"
    }
}

if ($Build) {
    $packageList = $rosPackages -join " "
    $buildCommand = "source /opt/ros/humble/setup.bash && cd ~/wheeltec_ros2 && colcon build --packages-select $packageList --symlink-install"
    & ssh -i $KeyPath -o BatchMode=yes $target "bash -lc '$buildCommand'"
    if ($LASTEXITCODE -ne 0) {
        throw "Deployment copied files, but the board build failed. Backup: source-$timestamp.tar.gz"
    }
}

Write-Host "Deployment complete. Board backup: ~/s100-backups/source-$timestamp.tar.gz"
Write-Host "No services were restarted."
