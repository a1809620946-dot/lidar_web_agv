# Plan 50: run the backup cadence guard for the duration of a dev session.
#
# ASCII only for Windows PowerShell 5.1 compatibility.
# Start it in its own console/job and stop it with Ctrl-C (or kill the PID in
# %REPO%\archive\backups\plan50\.guard\checkpoint-guard.pid).  It never installs
# a system scheduled task.

[CmdletBinding()]
param(
  [double]$IntervalSeconds = 300,
  [double]$MaxAgeSeconds = 1800,
  [string]$Phase = "",
  [switch]$Once,
  [string]$RepoRoot = "",
  [string]$Python = ""
)

$ErrorActionPreference = "Stop"
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
if ([string]::IsNullOrWhiteSpace($RepoRoot)) {
  $RepoRoot = Split-Path -Parent $scriptDir
}
if ([string]::IsNullOrWhiteSpace($Python)) {
  $Python = "python"
}
$tool = Join-Path $scriptDir "checkpoint_watch.py"

$arguments = @(
  $tool, "--repo", $RepoRoot,
  "--interval", "$IntervalSeconds",
  "--max-age", "$MaxAgeSeconds",
  "--phase", $Phase
)
if ($Once) { $arguments += "--once" }

& $Python @arguments
exit $LASTEXITCODE
