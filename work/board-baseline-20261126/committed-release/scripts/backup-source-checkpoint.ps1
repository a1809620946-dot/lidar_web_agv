# Plan 50: create one source checkpoint (backup) of the real repository.
#
# ASCII only on purpose: this must run unchanged under Windows PowerShell 5.1,
# whose -File reader misreads a UTF-8 file that has no BOM.
#
# Examples:
#   .\backup-source-checkpoint.ps1 -Reason "D0 baseline" -Phase D0
#   .\backup-source-checkpoint.ps1 -Reason "periodic" -IfChanged
#   .\backup-source-checkpoint.ps1 -Reason "D1 start" -Phase D1 -Verify
#
# Exit codes: 0 created/verified (or skipped because unchanged), 2 verification
# failed, 3 refused/no-op condition, 4 not found.

[CmdletBinding()]
param(
  [string]$Reason = "",
  [string]$Phase = "",
  [string]$Parent = "",
  [switch]$IfChanged,
  [switch]$Verify,
  [string[]]$SessionFile = @(),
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
if (-not (Test-Path -LiteralPath $tool)) {
  Write-Error "checkpoint tool missing: $tool"
  exit 4
}

$arguments = @($tool, "--repo", $RepoRoot, "create", "--reason", $Reason, "--phase", $Phase)
if (-not [string]::IsNullOrWhiteSpace($Parent)) {
  $arguments += @("--parent", $Parent)
}
if ($IfChanged) {
  $arguments += "--if-changed"
}
foreach ($item in $SessionFile) {
  if (-not [string]::IsNullOrWhiteSpace($item)) {
    $arguments += @("--session-file", $item)
  }
}

Write-Host "checkpoint: $Reason ($Phase)"
$output = & $Python @arguments 2>&1
$code = $LASTEXITCODE
$output | ForEach-Object { Write-Host $_ }
if ($code -ne 0) {
  Write-Error "checkpoint failed with exit code $code"
  exit $code
}

if ($Verify) {
  $verifyOutput = & $Python $tool --repo $RepoRoot verify 2>&1
  $verifyCode = $LASTEXITCODE
  $verifyOutput | ForEach-Object { Write-Host $_ }
  if ($verifyCode -ne 0) {
    Write-Error "checkpoint verification failed"
    exit $verifyCode
  }
}
exit 0
