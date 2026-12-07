[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [string]$PythonExecutable = "python",
    [switch]$WebOnly,
    [switch]$IoOnly,
    [switch]$Build
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$repoRoot = Split-Path -Parent $PSScriptRoot
$sourceRoot = Join-Path $repoRoot "board"
[string[]]$sourceDirectories = if ($WebOnly) {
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

# Narrow deployment: standalone IO sources only; no build or service restart.
if ($IoOnly) {
    if ($WebOnly -or $Build) {
        throw "IoOnly cannot be combined with WebOnly or Build."
    }
    $ioSource = Join-Path $sourceRoot "simple_follower_ros2/simple_follower_ros2"
    $ioRuntime = "/home/wheeltec/wheeltec_ros2/src/simple_follower_ros2/simple_follower_ros2"
    $ioBackup = "/home/wheeltec/s100-backups/io-$timestamp"
    $ioNames = @("conveyor_control.py", "io_control_tui.py")
    $idleCheck = "if pgrep -f 'python[0-9.]* .*io_control_tui[.]py' > /dev/null; then exit 20; fi"
    foreach ($ioName in $ioNames) {
        & $PythonExecutable -m py_compile (Join-Path $ioSource $ioName)
        if ($LASTEXITCODE -ne 0) { throw "IO syntax check failed: $ioName" }
    }
    & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $target $idleCheck
    if ($LASTEXITCODE -ne 0) { throw "IO controller may be running; no files changed." }
    & ssh -i $KeyPath -o BatchMode=yes $target "mkdir -p $ioBackup && cp -p $ioRuntime/conveyor_control.py $ioRuntime/io_control_tui.py $ioBackup/"
    if ($LASTEXITCODE -ne 0) { throw "IO backup failed; runtime unchanged." }
    foreach ($ioName in $ioNames) {
        $ioLocal = Join-Path $ioSource $ioName
        $ioRemote = $target + ":" + $ioBackup + "/" + $ioName + ".new"
        & scp -q -i $KeyPath -o BatchMode=yes $ioLocal $ioRemote
        if ($LASTEXITCODE -ne 0) { throw "IO staging failed: $ioName" }
        $remoteHashLine = & ssh -i $KeyPath -o BatchMode=yes $target "sha256sum $ioBackup/$ioName.new"
        if ($LASTEXITCODE -ne 0) { throw "IO staging hash failed: $ioName" }
        $remoteHash = ("$remoteHashLine").Split(" ")[0]
        $localHash = (Get-FileHash -LiteralPath $ioLocal -Algorithm SHA256).Hash.ToLowerInvariant()
        if ($remoteHash -ne $localHash) { throw "IO staging hash mismatch: $ioName" }
    }
    & ssh -i $KeyPath -o BatchMode=yes $target "python3 -m py_compile $ioBackup/conveyor_control.py.new $ioBackup/io_control_tui.py.new"
    if ($LASTEXITCODE -ne 0) { throw "Board IO syntax check failed; runtime unchanged." }
    & ssh -i $KeyPath -o BatchMode=yes $target $idleCheck
    if ($LASTEXITCODE -ne 0) { throw "IO controller started during staging; runtime unchanged." }
    & ssh -i $KeyPath -o BatchMode=yes $target "mv $ioBackup/conveyor_control.py.new $ioRuntime/conveyor_control.py && mv $ioBackup/io_control_tui.py.new $ioRuntime/io_control_tui.py && sha256sum $ioRuntime/conveyor_control.py $ioRuntime/io_control_tui.py"
    if ($LASTEXITCODE -ne 0) { throw "IO installation failed; inspect backup: $ioBackup" }
    Write-Host "IO deployment complete. Board backup: $ioBackup"
    Write-Host "No services were restarted."
    return
}

# Drift gate (2026-10-29 incident): a map rebuilt on the board was never pulled
# back into the repository, so this deploy silently overwrote it and RViz kept
# showing the old map. Same risk applies to station coordinates and routes,
# which are taught on the board. Rule: any file present BOTH in the repo and on
# the board must be byte-identical, otherwise stop before touching anything.
# Files that exist only on the board (runtime reports, freshly taught routes)
# are left alone: scp merges, it does not delete.
# Keep this file ASCII-only; Windows PowerShell 5.1 reads BOM-less .ps1 as ANSI.
$protectedDirs = @(
    @{ Local = "wheeltec_robot_nav2\map"; Remote = "wheeltec_robot_nav2/map" },
    @{ Local = "wheeltec_robot_nav2\routes"; Remote = "wheeltec_robot_nav2/routes" }
)
$remoteRoot = "/home/wheeltec/wheeltec_ros2/src"
$drifted = @()
foreach ($dir in $protectedDirs) {
    $localDir = Join-Path $sourceRoot $dir.Local
    if (-not (Test-Path -LiteralPath $localDir)) { continue }
    $remoteList = & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $target "cd $remoteRoot/$($dir.Remote) 2>/dev/null && find . -maxdepth 1 -type f ! -name '*.bak.*' -exec md5sum {} +"
    if ($LASTEXITCODE -ne 0) {
        throw "Unable to inspect protected board files: $($dir.Remote). Deployment aborted."
    }
    $remoteHashes = @{}
    foreach ($line in @($remoteList)) {
        if ("$line" -match '^([0-9a-f]{32})\s+\./(.+)$') {
            $remoteHashes[$Matches[2]] = $Matches[1]
        }
    }
    foreach ($file in Get-ChildItem -LiteralPath $localDir -File) {
        if ($file.Name -like "*.bak.*") { continue }
        if (-not $remoteHashes.ContainsKey($file.Name)) { continue }
        $localHash = (Get-FileHash -Algorithm MD5 -LiteralPath $file.FullName).Hash.ToLowerInvariant()
        $remoteHash = $remoteHashes[$file.Name]
        if ($remoteHash -ne $localHash) {
            $drifted += "  $($dir.Local)\$($file.Name) : board=$remoteHash repo=$localHash"
        }
    }
}
if ($drifted.Count -gt 0) {
    $detail = $drifted -join [Environment]::NewLine
    throw ("Board files differ from the repository; deployment aborted so board-side work is not overwritten." +
        [Environment]::NewLine + $detail + [Environment]::NewLine +
        "These are taught on the board (map / station coordinates / routes). Pick one:" + [Environment]::NewLine +
        "  1) pull the board copies back, commit, then deploy:" + [Environment]::NewLine +
        "       .\scripts\backup-from-board.ps1 -BoardHost $BoardHost -Force" + [Environment]::NewLine +
        "  2) the board copies are junk and the repo is right: delete those files on the board, then deploy.")
}

$backupCommand = "mkdir -p ~/s100-backups && tar -czf ~/s100-backups/source-$timestamp.tar.gz -C ~/wheeltec_ros2/src simple_follower_ros2 wheeltec_robot_nav2"
& ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $target $backupCommand
if ($LASTEXITCODE -ne 0) {
    throw "Board backup failed; deployment was not started."
}

# Plan 54 G1/G2: the archive that is uploaded and the archive that was
# verified must be the same object. deployment-preflight build stages the
# complete release tree, writes release_manifest.json, builds the tar and
# verifies that tar member by member (hashes, sizes, recomputed identity,
# install metadata and template). Nothing is uploaded when it fails.
$deployArchive = Join-Path ([System.IO.Path]::GetTempPath()) "s100-deploy-$timestamp-$([guid]::NewGuid().ToString('N')).tar.gz"
$remoteArchive = "/home/wheeltec/s100-backups/deploy-$timestamp.tar.gz"
try {
    [string[]]$packageArgs = @()
    foreach ($name in $sourceDirectories) {
        $packageArgs += @("--package", $name)
    }
    & $PythonExecutable (Join-Path $PSScriptRoot "deployment-preflight.py") build --output $deployArchive @packageArgs
    if ($LASTEXITCODE -ne 0) {
        throw "Release build/verification failed; nothing was uploaded. Board backup: source-$timestamp.tar.gz"
    }
    & scp -q -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $deployArchive "${target}:$remoteArchive"
    if ($LASTEXITCODE -ne 0) {
        throw "Source upload failed; board backup: source-$timestamp.tar.gz"
    }
    & ssh -i $KeyPath -o BatchMode=yes $target "tar -xzf $remoteArchive -C /home/wheeltec/wheeltec_ros2/src"
    if ($LASTEXITCODE -ne 0) {
        throw "Source extraction failed; board backup: source-$timestamp.tar.gz"
    }
} finally {
    if (Test-Path -LiteralPath $deployArchive) {
        Remove-Item -LiteralPath $deployArchive -Force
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
