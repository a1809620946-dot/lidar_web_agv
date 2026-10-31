[CmdletBinding()]
param(
    [string[]]$Candidates = @(
        "192.168.1.100",
        "192.168.1.102",
        "192.168.1.101",
        "192.168.100.1"
    ),
    [string]$BoardUser = "wheeltec",
    [string]$KeyPath = "$HOME\.ssh\s100_agv_ed25519",
    [int]$TimeoutSeconds = 4
)

$ErrorActionPreference = "Stop"

# Finds the board over wire or Wi-Fi: pings each candidate, then asks it for its
# hostname over SSH. Prints a ready-to-paste ssh command for the first answer.
# Keep this file ASCII-only: Windows PowerShell 5.1 reads BOM-less .ps1 as ANSI.

if (-not (Test-Path -LiteralPath $KeyPath)) {
    throw "SSH key not found: $KeyPath"
}

$found = @()
foreach ($host_ in $Candidates) {
    $reachable = Test-Connection -ComputerName $host_ -Count 1 -Quiet `
        -ErrorAction SilentlyContinue
    if (-not $reachable) {
        Write-Host ("{0,-16} no ping" -f $host_)
        continue
    }
    $name = & ssh -i $KeyPath -o BatchMode=yes -o ConnectTimeout=$TimeoutSeconds `
        -o StrictHostKeyChecking=no "$BoardUser@$host_" "hostname" 2>$null
    if ($LASTEXITCODE -eq 0 -and $name) {
        Write-Host ("{0,-16} reachable, hostname={1}" -f $host_, $name)
        $found += $host_
    }
    else {
        Write-Host ("{0,-16} ping ok, ssh failed" -f $host_)
    }
}

if ($found.Count -eq 0) {
    Write-Host ""
    Write-Host "No board found. Check the cable / the board IP:"
    Write-Host "  arp -a | Select-String '192.168.1.'"
    Write-Host "  1..254 | ForEach-Object { `$p = New-Object System.Net.NetworkInformation.Ping; if (`$p.Send(\"192.168.1.`$_\", 120).Status -eq 'Success') { \"192.168.1.`$_\" } }"
    exit 1
}

$ip = $found[0]
Write-Host ""
Write-Host "Use:"
Write-Host ("  ssh -i {0} {1}@{2}" -f $KeyPath, $BoardUser, $ip)
Write-Host ("  http://{0}:8088" -f $ip)
Write-Host ""
Write-Host "Deploy over this link:"
Write-Host ("  .\scripts\deploy-to-board.ps1 -BoardHost {0} -WebOnly -Build" -f $ip)

if ($ip -like "192.168.*") {
    Write-Host ""
    Write-Host "If this is not the address you expected, read docs/WIRED_CONNECTION.md"
}
exit 0
