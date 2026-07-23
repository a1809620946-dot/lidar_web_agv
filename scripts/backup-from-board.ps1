[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [switch]$Force
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$repoRoot = Split-Path -Parent $PSScriptRoot
$dirty = git -C $repoRoot status --porcelain
if ($LASTEXITCODE -ne 0) {
    throw "Repository is not initialized: $repoRoot"
}
if ($dirty -and -not $Force) {
    throw "Working tree has changes. Commit or stash them, or rerun with -Force."
}
if (-not (Test-Path -LiteralPath $KeyPath)) {
    throw "SSH key not found: $KeyPath"
}

$staging = Join-Path $repoRoot ".board-sync-tmp-$PID"
if (Test-Path -LiteralPath $staging) {
    throw "Staging directory already exists: $staging"
}
New-Item -ItemType Directory -Path $staging | Out-Null

try {
    $packages = @("simple_follower_ros2", "wheeltec_robot_nav2")
    foreach ($package in $packages) {
        $remote = "${BoardUser}@${BoardHost}:/home/wheeltec/wheeltec_ros2/src/$package"
        & scp -q -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 -r $remote $staging
        if ($LASTEXITCODE -ne 0) {
            throw "Failed to download $package from the board."
        }
    }

    if (-not (Test-Path -LiteralPath (Join-Path $staging "simple_follower_ros2\setup.py"))) {
        throw "Downloaded simple_follower_ros2 package is incomplete."
    }
    if (-not (Test-Path -LiteralPath (Join-Path $staging "wheeltec_robot_nav2\package.xml"))) {
        throw "Downloaded wheeltec_robot_nav2 package is incomplete."
    }

    foreach ($package in $packages) {
        $source = Join-Path $staging $package
        $destination = Join-Path $repoRoot "board\$package"
        & robocopy $source $destination /MIR /XD .git __pycache__ backups build install log /XF *.pyc *.log *.bak.* /NFL /NDL /NJH /NJS /NP | Out-Null
        if ($LASTEXITCODE -gt 7) {
            throw "Failed to synchronize $package into the repository."
        }
    }
}
finally {
    $resolvedRepo = [IO.Path]::GetFullPath($repoRoot).TrimEnd('\') + '\'
    $resolvedStaging = [IO.Path]::GetFullPath($staging)
    if ($resolvedStaging.StartsWith($resolvedRepo, [StringComparison]::OrdinalIgnoreCase) -and
        (Split-Path -Leaf $resolvedStaging).StartsWith(".board-sync-tmp-")) {
        Remove-Item -LiteralPath $resolvedStaging -Recurse -Force -ErrorAction SilentlyContinue
    }
}

git -C $repoRoot status --short
