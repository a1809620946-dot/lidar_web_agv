# Push the PC clock to the S100 board.
#
# Why: the board has no internet (isolated AP), its RTC can come up at
# 2000-01-01 after a long power-off, and restore-time.service did not run on
# the 2026-10-31 boot.  A wrong clock breaks log/mission/map timestamps and can
# disturb ROS time-based code (TF/AMCL) when the clock is stepped later.
#
# The board whitelists exactly one command for this:
#   sudo -n /usr/local/sbin/s100-set-time <epoch>
# It steps the system clock, writes the RTC (hwclock --systohc --utc) and
# records /var/lib/s100-time-sync/{last-sync-epoch,last-sync-local}.
#
# Usage:
#   .\scripts\sync-board-time.ps1
#   .\scripts\sync-board-time.ps1 -BoardHost 192.168.100.1
#   .\scripts\sync-board-time.ps1 -DryRun

[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

if (-not (Test-Path -LiteralPath $KeyPath)) {
    throw "SSH key not found: $KeyPath"
}

$epoch = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
$local = Get-Date -Format "yyyy-MM-dd HH:mm:ss zzz"
$target = "${BoardUser}@${BoardHost}"

Write-Host "PC time : $local  (epoch $epoch)"
$boardBefore = & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=8 $target "date '+%Y-%m-%d %H:%M:%S %z'"
Write-Host "board before: $boardBefore"

if ($DryRun) {
    Write-Host "DryRun: would run 'sudo -n /usr/local/sbin/s100-set-time $epoch' on $target"
    exit 0
}

$result = & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=8 $target "sudo -n /usr/local/sbin/s100-set-time $epoch"
if ($LASTEXITCODE -ne 0) {
    throw "s100-set-time failed on the board (exit $LASTEXITCODE): $result"
}
Write-Host "s100-set-time: $result"

$boardAfter = & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=8 $target "date '+%Y-%m-%d %H:%M:%S %z'; cat /sys/class/rtc/rtc0/date /sys/class/rtc/rtc0/time"
Write-Host "board after: $($boardAfter -join ' / ')"
Write-Host "Done. The RTC was rewritten; the next boot should come up with a correct clock."
