# Plan 50: read-only deployment preflight + rollback verification.
#
# ASCII only for Windows PowerShell 5.1 compatibility.
#
# It never starts, stops or restarts a service, never publishes a velocity and
# never touches the board.  It answers three questions before a maintenance
# window: is the staged package the software we think it is; does the declared
# release manifest match the sources; and is the rollback checkpoint readable.
#
# Examples:
#   .\preflight-plan50-deployment.ps1 -Checkpoint cp-a2ca18d2
#   .\preflight-plan50-deployment.ps1 -Staging "$env:TEMP\s100-staging" -Stage

[CmdletBinding()]
param(
  [string]$Checkpoint = "",
  [string]$Staging = "",
  [switch]$Stage,
  [switch]$RollbackPlan,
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
$tool = Join-Path $scriptDir "deployment-preflight.py"
$manifest = Join-Path $scriptDir "generate-implementation-manifest.py"

Write-Host "== release identity =="
& $Python $manifest --check
$identityCode = $LASTEXITCODE
if ($identityCode -ne 0) {
  Write-Warning "release manifest does not match the live sources (exit $identityCode)"
}

if (-not [string]::IsNullOrWhiteSpace($Staging)) {
  if ($Stage) {
    Write-Host "== stage =="
    & $Python $tool --repo $RepoRoot stage --target $Staging
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
  }
}

$verifyArguments = @($tool, "--repo", $RepoRoot, "verify")
if (-not [string]::IsNullOrWhiteSpace($Staging)) {
  $verifyArguments += @("--staging", $Staging)
}
if (-not [string]::IsNullOrWhiteSpace($Checkpoint)) {
  $verifyArguments += @("--checkpoint", $Checkpoint)
}
Write-Host "== verify =="
& $Python @verifyArguments
$verifyCode = $LASTEXITCODE

if ($RollbackPlan -and -not [string]::IsNullOrWhiteSpace($Checkpoint)) {
  Write-Host "== rollback plan =="
  & $Python $tool --repo $RepoRoot rollback --checkpoint $Checkpoint
  if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

if ($identityCode -ne 0 -or $verifyCode -ne 0) {
  exit 2
}
Write-Host "preflight OK: no service was started, stopped or restarted"
exit 0
