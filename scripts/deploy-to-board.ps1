[CmdletBinding()]
param(
    [string]$BoardHost = "192.168.100.1",
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [string]$PythonExecutable = "python",
    [switch]$WebOnly,
    [switch]$IoOnly,
    [switch]$Build,
    # 2026-11-14 formal G2: deliberately allow overwriting the live tree while
    # station-web is running (hot copy).  Never use without a controlled
    # restart; the supported path is scripts/g2-controlled-switch.py.
    [switch]$AllowActiveService,
    [string]$VerifiedArchive = "",
    [string]$ExpectedArchiveSha = "",
    [string]$ExpectedImplementationId = "",
    # Internal: the Python broker owns both deployment locks for this token.
    [string]$DeploymentToken = ""
)

$ErrorActionPreference = "Stop"
Set-StrictMode -Version Latest

$repoRoot = Split-Path -Parent $PSScriptRoot
if (-not $DeploymentToken) {
    $brokerArgs = @((Join-Path $PSScriptRoot "g2-controlled-switch.py"), "standard",
        "--host", $BoardHost, "--user", $BoardUser, "--key", $KeyPath, "--repo", $repoRoot)
    if ($WebOnly) { $brokerArgs += "--web-only" }
    if ($IoOnly) { $brokerArgs += "--io-only" }
    if ($Build) { $brokerArgs += "--build" }
    if ($AllowActiveService) { throw "AllowActiveService is internal to the controlled G2 switch." }
    if ($VerifiedArchive) { $brokerArgs += @("--archive", $VerifiedArchive) }
    if ($ExpectedArchiveSha) { $brokerArgs += @("--archive-sha", $ExpectedArchiveSha) }
    if ($ExpectedImplementationId) { $brokerArgs += @("--candidate-id", $ExpectedImplementationId) }
    & $PythonExecutable @brokerArgs
    if ($LASTEXITCODE -ne 0) { throw "Locked deployment failed (exit $LASTEXITCODE)." }
    return
}
if ($DeploymentToken -notmatch '^[0-9a-f]{32}$') { throw "Invalid internal deployment token." }

function ConvertTo-ShellLiteral([string]$Value) {
    $sq = [string][char]39
    $dq = [string][char]34
    return $sq + $Value.Replace($sq, ($sq + $dq + $sq + $dq + $sq)) + $sq
}

function Get-LocalFileDigest([string]$LiteralPath, [string]$Algorithm) {
    # Use .NET directly: non-interactive PowerShell hosts may not autoload
    # the module that provides Get-FileHash. Keep hashes streaming and exact.
    $hasher = [System.Security.Cryptography.HashAlgorithm]::Create($Algorithm)
    if ($null -eq $hasher) { throw "Unsupported hash algorithm: $Algorithm" }
    $stream = $null
    try {
        $stream = [System.IO.File]::OpenRead($LiteralPath)
        return [BitConverter]::ToString($hasher.ComputeHash($stream)).Replace("-", "").ToLowerInvariant()
    } finally {
        if ($null -ne $stream) { $stream.Dispose() }
        $hasher.Dispose()
    }
}

function Invoke-LegacyBoardSsh([string]$Command) {
    $body = '[ "$(cat /tmp/s100-source-deployment.lock.owner 2>/dev/null)" = ' +
        $DeploymentToken + ' ] || exit 74; ' + $Command
    $guarded = "flock -s -w 120 /tmp/s100-source-deployment.lock.activity sh -c " +
        (ConvertTo-ShellLiteral $body)
    & ssh -T -i $KeyPath -o BatchMode=yes -o ConnectTimeout=6 `
        -o ServerAliveInterval=10 -o ServerAliveCountMax=2 $target $guarded
    $script:BoardExitCode = $LASTEXITCODE
}
function Invoke-BoardSsh([string]$Command) {
    # Encode the complete UTF-8 payload before crossing the PowerShell/native
    # boundary. This avoids PowerShell 5.1 stripping nested shell quotes.
    $body = '[ "$(cat /tmp/s100-source-deployment.lock.owner 2>/dev/null)" = ' +
        $DeploymentToken + ' ] || exit 74; ' + $Command
    $guarded = "flock -s -w 120 /tmp/s100-source-deployment.lock.activity sh -c " +
        (ConvertTo-ShellLiteral $body)
    $encoded = [Convert]::ToBase64String(
        [Text.Encoding]::UTF8.GetBytes($guarded))
    $helper = Join-Path $PSScriptRoot "g2-controlled-switch.py"
    $output = & $PythonExecutable $helper remote-command --host $BoardHost --user $BoardUser --key $KeyPath --encoded-command $encoded --timeout 180
    $script:BoardExitCode = $LASTEXITCODE
    return $output
}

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
$timestamp = (Get-Date -Format "yyyyMMdd-HHmmss") + "-" + [guid]::NewGuid().ToString('N')
$script:BoardExitCode = 0
Invoke-BoardSsh "true"
if ($script:BoardExitCode -ne 0) { throw "Deployment lease is not owned; no source files changed." }

# 2026-11-14 formal G2: -WebOnly extracts into the live source tree but does not
# restart station-web; with --symlink-install the running process keeps the old
# modules while the disk changes (observed as three different identities:
# manifest impl-de7aede7c671d1a3, disk impl-3e8c9821c40a4fcf, process
# impl-21087a65aedc23bc).  Refuse that by default.  The supported controlled
# path is scripts/g2-controlled-switch.py (backup, staging hash check, SIGTERM
# restart through Restart=always, in-process identity + journal + rollback
# verification).  -AllowActiveService is only for a deliberate hot copy that a
# controlled restart will follow.
if ($WebOnly -and -not $AllowActiveService) {
    $serviceState = Invoke-BoardSsh "systemctl show station-web.service -p ActiveState --value"
    if ($script:BoardExitCode -ne 0) { throw "Cannot determine station-web state; deployment refused." }
    if ("$serviceState".Trim() -ne "inactive") {
        throw ("-WebOnly refused: station-web.service is active on the board. " +
            "Extracting without a controlled restart would leave the disk " +
            "source and the running process on different revisions. " +
            "Use scripts/g2-controlled-switch.py, or stop the service first, " +
            "or pass -AllowActiveService for a deliberate hot copy.")
    }
}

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
    Invoke-BoardSsh $idleCheck
    if ($script:BoardExitCode -ne 0) { throw "IO controller may be running; no files changed." }
    Invoke-BoardSsh "mkdir -p $ioBackup && cp -p $ioRuntime/conveyor_control.py $ioRuntime/io_control_tui.py $ioBackup/"
    if ($script:BoardExitCode -ne 0) { throw "IO backup failed; runtime unchanged." }
    foreach ($ioName in $ioNames) {
        $ioLocal = Join-Path $ioSource $ioName
        $ioRemote = $target + ":" + $ioBackup + "/" + $ioName + ".new"
        & scp -q -i $KeyPath -o BatchMode=yes $ioLocal $ioRemote
        if ($LASTEXITCODE -ne 0) { throw "IO staging failed: $ioName" }
        $remoteHashLine = Invoke-BoardSsh "sha256sum $ioBackup/$ioName.new"
        if ($script:BoardExitCode -ne 0) { throw "IO staging hash failed: $ioName" }
        $remoteHash = ("$remoteHashLine").Split(" ")[0]
        $localHash = Get-LocalFileDigest $ioLocal SHA256
        if ($remoteHash -ne $localHash) { throw "IO staging hash mismatch: $ioName" }
    }
    Invoke-BoardSsh "python3 -m py_compile $ioBackup/conveyor_control.py.new $ioBackup/io_control_tui.py.new"
    if ($script:BoardExitCode -ne 0) { throw "Board IO syntax check failed; runtime unchanged." }
    Invoke-BoardSsh $idleCheck
    if ($script:BoardExitCode -ne 0) { throw "IO controller started during staging; runtime unchanged." }
    Invoke-BoardSsh "mv $ioBackup/conveyor_control.py.new $ioRuntime/conveyor_control.py && mv $ioBackup/io_control_tui.py.new $ioRuntime/io_control_tui.py && sha256sum $ioRuntime/conveyor_control.py $ioRuntime/io_control_tui.py"
    if ($script:BoardExitCode -ne 0) { throw "IO installation failed; inspect backup: $ioBackup" }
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
    # Keep the remote command free of nested shell quotes.  PowerShell passes
    # the SSH command through a native argument boundary, where the quoted
    # -name pattern was previously stripped and made find parse the next
    # filename as another predicate.  The local comparison below already
    # ignores *.bak.* files, so hashing all regular files is equivalent and
    # robust across SSH/PowerShell versions.
    $remoteList = Invoke-BoardSsh "cd $remoteRoot/$($dir.Remote) 2>/dev/null && find . -maxdepth 1 -type f -exec md5sum {} +"
    if ($script:BoardExitCode -ne 0) {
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
        $localHash = Get-LocalFileDigest $file.FullName MD5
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
Invoke-BoardSsh $backupCommand
if ($script:BoardExitCode -ne 0) {
    throw "Board backup failed; deployment was not started."
}

# Plan 54 G1/G2: the archive that is uploaded and the archive that was
# verified must be the same object. deployment-preflight build stages the
# complete release tree, writes release_manifest.json, builds the tar and
# verifies that tar member by member (hashes, sizes, recomputed identity,
# install metadata and template). Nothing is uploaded when it fails.
$ownsArchive = -not $VerifiedArchive
$deployArchive = if ($VerifiedArchive) { (Resolve-Path -LiteralPath $VerifiedArchive).Path } else {
    Join-Path ([System.IO.Path]::GetTempPath()) "s100-deploy-$timestamp.tar.gz"
}
$remoteArchive = "/home/wheeltec/s100-backups/deploy-$timestamp.tar.gz"
try {
    if ($VerifiedArchive) {
        if ($ExpectedArchiveSha -notmatch '^[0-9a-f]{64}$' -or
            $ExpectedImplementationId -notmatch '^impl-[0-9a-f]{16}$') {
            throw "VerifiedArchive requires ExpectedArchiveSha and ExpectedImplementationId."
        }
        $actualSha = Get-LocalFileDigest $deployArchive SHA256
        if ($actualSha -ne $ExpectedArchiveSha) { throw "Verified archive SHA changed; deployment refused." }
        $verificationJson = & $PythonExecutable (Join-Path $PSScriptRoot "deployment-preflight.py") verify --archive $deployArchive
        if ($LASTEXITCODE -ne 0) { throw "Supplied archive verification failed." }
        $verification = ($verificationJson -join "`n") | ConvertFrom-Json
        if (-not $verification.ok -or $verification.staged_recomputed_implementation_id -ne $ExpectedImplementationId) {
            throw "Supplied archive implementation ID mismatch."
        }
    } else {
        [string[]]$packageArgs = @()
        foreach ($name in $sourceDirectories) { $packageArgs += @("--package", $name) }
        & $PythonExecutable (Join-Path $PSScriptRoot "deployment-preflight.py") build --output $deployArchive @packageArgs
        if ($LASTEXITCODE -ne 0) {
            throw "Release build/verification failed; nothing was uploaded. Board backup: source-$timestamp.tar.gz"
        }
        $ExpectedArchiveSha = Get-LocalFileDigest $deployArchive SHA256
    }
    & scp -q -i $KeyPath -o BatchMode=yes -o ConnectTimeout=5 $deployArchive "${target}:$remoteArchive"
    if ($LASTEXITCODE -ne 0) {
        throw "Source upload failed; board backup: source-$timestamp.tar.gz"
    }
    $remoteHashLine = Invoke-BoardSsh "sha256sum $remoteArchive"
    if ($script:BoardExitCode -ne 0 -or ("$remoteHashLine").Split(" ")[0] -ne $ExpectedArchiveSha) {
        throw "Uploaded archive SHA mismatch; live source tree unchanged."
    }
    Invoke-BoardSsh "tar -xzf $remoteArchive -C /home/wheeltec/wheeltec_ros2/src"
    if ($script:BoardExitCode -ne 0) {
        throw "Source extraction failed; board backup: source-$timestamp.tar.gz"
    }
} finally {
    if ($ownsArchive -and (Test-Path -LiteralPath $deployArchive)) {
        Remove-Item -LiteralPath $deployArchive -Force
    }
}

if ($Build) {
    $packageList = $rosPackages -join " "
    $buildCommand = "source /opt/ros/humble/setup.bash && cd ~/wheeltec_ros2 && colcon build --packages-select $packageList --symlink-install"
    Invoke-BoardSsh "bash -lc '$buildCommand'"
    if ($script:BoardExitCode -ne 0) {
        throw "Deployment copied files, but the board build failed. Backup: source-$timestamp.tar.gz"
    }
}

Write-Host "Deployment complete. Board backup: ~/s100-backups/source-$timestamp.tar.gz"
Write-Host "No services were restarted."
