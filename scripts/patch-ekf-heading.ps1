[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [string]$RemoteConfig = "/home/wheeltec/wheeltec_ros2/src/turn_on_wheeltec_robot/config/ekf.yaml",
    [switch]$Check,
    [switch]$Restart
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

# Stop the parked robot from yawing on its own:
# the vendor EKF fuses the IMU absolute yaw + gyro z, and the gyro bias makes
# odom_combined rotate about 0.07 rad/min.  The wheel odometry yaw rate is
# already fused, so disabling the IMU heading keeps the map pose fixed while
# parked.  This patches a vendor file that is not part of this repository; a
# timestamped .bak file is written next to it.

if (-not (Test-Path -LiteralPath $KeyPath)) {
    throw "SSH key not found: $KeyPath"
}
$patcher = Join-Path $PSScriptRoot "patch_ekf_heading.py"
if (-not (Test-Path -LiteralPath $patcher)) {
    throw "Patcher not found: $patcher"
}

$target = "${BoardUser}@${BoardHost}"
& scp -q -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 `
    $patcher "${target}:/tmp/patch_ekf_heading.py"
if ($LASTEXITCODE -ne 0) {
    throw "Failed to copy the patcher to the board."
}

$remoteArgs = "--path $RemoteConfig"
if ($Check) { $remoteArgs += " --check" }
& ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 `
    $target "python3 /tmp/patch_ekf_heading.py $remoteArgs"
if ($LASTEXITCODE -ne 0) {
    throw "EKF patch failed; nothing was restarted."
}

if ($Check) {
    Write-Host "Check only: no file was written and no service was restarted."
    return
}

if ($Restart) {
    Write-Host "Restarting s100-base and s100-localization (robot must be parked)..."
    & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $target `
        "sudo systemctl restart s100-base.service && sleep 10 && sudo systemctl restart s100-localization.service && sleep 6 && systemctl is-active s100-base.service s100-localization.service"
    if ($LASTEXITCODE -ne 0) {
        throw "Services failed to restart cleanly; check journalctl on the board."
    }
    Write-Host "Restart complete."
    Write-Host "Refresh the web page, set the initial pose again, then verify:"
    Write-Host "  - parked 2-3 min: point cloud must stay still"
    Write-Host "  - small rotation: heading must still track"
} else {
    Write-Host "EKF file patched. Run this script again with -Restart when the robot is parked."
}
