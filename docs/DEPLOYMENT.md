# Deployment And Backup

## Roles

- PC Git repository: authoritative source and version history.
- RDK X5 board: deployment target and runtime verification environment.
- Local bare repository: second local Git copy, not a substitute for off-PC backup.
- `archive/`: pre-Git board backups retained for reference and excluded from deployment.

## Before editing

```powershell
cd C:\Users\ZSY\Desktop\agv开发\S100_AGV
git status
git pull --ff-only  # Use after a cloud remote is configured.
```

## PC time synchronization

The PC task `RDK X5 Time Sync` runs every five minutes through `wscript.exe` and the local `run-rdkx5-time.vbs` launcher. The launcher waits for the PowerShell script in a hidden window, then writes results to `C:\Users\ZSY\Documents\RDKX5-TimeSync\time-sync.log`.

Inspect the task without changing it:

```powershell
Get-ScheduledTaskInfo -TaskName 'RDK X5 Time Sync'
Get-Content C:\Users\ZSY\Documents\RDKX5-TimeSync\time-sync.log -Tail 20
```

## Back up current board source

```powershell
.\scripts\backup-from-board.ps1
git status
git diff
```

The backup script refuses to overwrite a dirty working tree unless `-Force` is supplied. Review every board-side difference before committing it.

## Deploy repository source

```powershell
.\scripts\deploy-to-board.ps1
```

Add `-Build` to run a targeted colcon build. The script creates a board-side archive under `~/s100-backups/` before copying files. It does not restart services.

## Verify services manually

```bash
systemctl status station-web.service --no-pager
systemctl status s100-base.service --no-pager
systemctl status s100-lidar.service --no-pager
systemctl status s100-camera.service --no-pager
```

## Commit convention

Use small commits with an outcome-oriented subject:

```text
feat(web): add module process controls
fix(station): complete fine docking after stable stop
ops(network): persist AP subnet configuration
docs: record board deployment procedure
```

## Recovery

If a deployment fails, locate the newest board archive:

```bash
ls -lt ~/s100-backups/
```

Extract it into a temporary directory first and inspect it before restoring. Do not overwrite the workspace blindly.
