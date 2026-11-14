# Plan 50: rehearse a restore into an isolated directory, then keep the
# checkpoint marked as "restore verified" only when every byte matched.
#
# ASCII only for Windows PowerShell 5.1 compatibility.
#
# Examples:
#   .\restore-source-checkpoint.ps1 -Dest "$env:TEMP\s100-restore-drill"
#   .\restore-source-checkpoint.ps1 -Checkpoint cp-20261104-130000-ab12 -Dest .\restore
#
# A real in-place rollback is a separate, explicit maintenance action: this
# script never overwrites a file whose current bytes differ from the checkpoint
# unless -Force is given, and it never deletes anything.

[CmdletBinding()]
param(
  [string]$Checkpoint = "",
  [Parameter(Mandatory = $true)][string]$Dest,
  [switch]$Force,
  [switch]$MarkVerified,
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
$tool = Join-Path $scriptDir "source_checkpoint.py"

$arguments = @($tool, "--repo", $RepoRoot, "restore", "--dest", $Dest)
if (-not [string]::IsNullOrWhiteSpace($Checkpoint)) {
  $arguments += @("--checkpoint", $Checkpoint)
}
if ($Force) { $arguments += "--force" }
if ($MarkVerified) { $arguments += "--mark-verified" }

Write-Host "restore drill -> $Dest"
& $Python @arguments
exit $LASTEXITCODE
