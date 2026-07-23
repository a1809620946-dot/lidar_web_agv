$ErrorActionPreference = "Stop"

$baseDirectory = Split-Path -Parent $MyInvocation.MyCommand.Path
$keyPath = Join-Path $baseDirectory "rdkx5_time_sync_ed25519"
$logPath = Join-Path $baseDirectory "time-sync.log"
$source = "PC clock"
$epoch = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds()

foreach ($url in @("https://www.aliyun.com", "https://www.baidu.com")) {
    try {
        $response = Invoke-WebRequest -Uri $url -Method Head -UseBasicParsing -TimeoutSec 5
        $dateHeader = $response.Headers["Date"]
        if ($dateHeader) {
            $serverTime = [DateTimeOffset]::Parse(
                $dateHeader,
                [Globalization.CultureInfo]::InvariantCulture,
                [Globalization.DateTimeStyles]::AssumeUniversal
            )
            $epoch = $serverTime.ToUnixTimeSeconds()
            $source = $url
            break
        }
    } catch {
        continue
    }
}

try {
    $windowsDirectory = $env:WINDIR
    if (-not $windowsDirectory) {
        $windowsDirectory = $env:SystemRoot
    }
    if (-not $windowsDirectory) {
        $windowsDirectory = "C:\Windows"
    }
    $ssh = Join-Path $windowsDirectory "System32\OpenSSH\ssh.exe"
    $outputPath = Join-Path $env:TEMP "rdkx5-time-sync-$PID.out"
    $errorPath = Join-Path $env:TEMP "rdkx5-time-sync-$PID.err"
    $process = Start-Process -FilePath $ssh `
        -ArgumentList @(
            "-i", $keyPath,
            "-o", "BatchMode=yes",
            "-o", "ConnectTimeout=5",
            "-o", "StrictHostKeyChecking=accept-new",
            "wheeltec@192.168.100.1",
            "s100-set-time $epoch"
        ) `
        -WindowStyle Hidden `
        -RedirectStandardOutput $outputPath `
        -RedirectStandardError $errorPath `
        -Wait `
        -PassThru
    $result = @(
        Get-Content -LiteralPath $outputPath -ErrorAction SilentlyContinue
        Get-Content -LiteralPath $errorPath -ErrorAction SilentlyContinue
    )
    Remove-Item -LiteralPath $outputPath, $errorPath -Force -ErrorAction SilentlyContinue
    if ($process.ExitCode -ne 0) {
        throw ($result -join " ")
    }
    $message = "$(Get-Date -Format o) OK source=$source epoch=$epoch $($result -join ' ')"
} catch {
    $message = "$(Get-Date -Format o) ERROR $($_.Exception.Message)"
}

Add-Content -LiteralPath $logPath -Value $message -Encoding UTF8
$lines = @(Get-Content -LiteralPath $logPath -ErrorAction SilentlyContinue)
if ($lines.Count -gt 200) {
    $lines | Select-Object -Last 200 | Set-Content -LiteralPath $logPath -Encoding UTF8
}
