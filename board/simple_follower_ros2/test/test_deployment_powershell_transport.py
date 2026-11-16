"""Exercise the actual deployment helpers without SSH or board mutations."""

import base64
import hashlib
from pathlib import Path
import shutil
import subprocess

import pytest


def test_powershell_helpers_without_hash_cmdlet(tmp_path):
    powershell = shutil.which('powershell.exe')
    if not powershell:
        pytest.skip('Windows PowerShell compatibility check')
    deploy = Path(__file__).resolve().parents[3] / 'scripts' / 'deploy-to-board.ps1'
    payload = tmp_path / 'payload with spaces.bin'
    payload.write_bytes(bytes(range(256)) * 257)
    script = r'''
$ErrorActionPreference = 'Stop'
$PSModuleAutoLoadingPreference = 'None'
$tokens = $null
$parseErrors = $null
$ast = [System.Management.Automation.Language.Parser]::ParseFile('__DEPLOY__', [ref]$tokens, [ref]$parseErrors)
$functions = @()
if ($parseErrors.Count) { throw 'PowerShell parse failed' }
foreach ($name in @('Get-LocalFileDigest', 'ConvertTo-ShellLiteral', 'Invoke-BoardSsh')) {
    $fn = $ast.Find({param($n) $n -is [System.Management.Automation.Language.FunctionDefinitionAst] -and $n.Name -eq $name}, $true)
    if ($null -eq $fn) { throw "Missing helper: $name" }
    $functions += $fn.Extent.Text
}
$out = '__OUT__'
$code = ($functions -join [Environment]::NewLine) + [Environment]::NewLine + @'
if ((Get-LocalFileDigest '__PAYLOAD__' SHA256) -ne '__SHA256__') { throw 'SHA256 mismatch' }
if ((Get-LocalFileDigest '__PAYLOAD__' MD5) -ne '__MD5__') { throw 'MD5 mismatch' }
$DeploymentToken = '0123456789abcdef0123456789abcdef'
$PythonExecutable = 'Capture-RemoteCommand'
$BoardHost = 'board'
$BoardUser = 'wheeltec'
$KeyPath = 'test key'
$unicode = [string][char]0x5f15 + [char]0x53e3 + [char]0x4e0e + [char]0x4e2d + [char]0x6587
$remoteCommand = 'printf %s "' + $unicode + '"'
$global:CapturedCommand = ''
function Capture-RemoteCommand {
    $i = [Array]::IndexOf([object[]]$args, '--encoded-command')
    if ($i -lt 0) { throw 'Missing encoded payload' }
    $global:CapturedCommand = [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String($args[$i+1]))
    $global:LASTEXITCODE = 0
}
Invoke-BoardSsh $remoteCommand
if (-not $CapturedCommand.StartsWith('flock -s -w 120 /tmp/s100-source-deployment.lock.activity sh -c ')) { throw 'Missing activity lock' }
if (-not $CapturedCommand.Contains($DeploymentToken)) { throw 'Missing lease token' }
if (-not $CapturedCommand.Contains($remoteCommand)) { throw 'Remote quotes or UTF-8 changed' }
if ($script:BoardExitCode -ne 0) { throw 'Exit status lost' }
[Console]::WriteLine('hashes_and_guarded_utf8_ok')
'@
[System.IO.File]::WriteAllText($out, $code, [Text.Encoding]::UTF8)
'''
    for key, value in {
        '__DEPLOY__': str(deploy).replace("'", "''"),
        '__OUT__': str(tmp_path / 'probe.ps1').replace("'", "''"),
        '__PAYLOAD__': str(payload).replace("'", "''"),
        '__SHA256__': hashlib.sha256(payload.read_bytes()).hexdigest(),
        '__MD5__': hashlib.md5(payload.read_bytes()).hexdigest(),
    }.items():
        script = script.replace(key, value)
    script_path = tmp_path / 'extract.ps1'
    script_path.write_text(script, encoding='utf-8-sig')
    # The file supplies PSScriptRoot just as the production deployment does.
    result = subprocess.run(
        [powershell, '-NoProfile', '-NonInteractive', '-ExecutionPolicy',
         'Bypass', '-File', str(script_path)],
        capture_output=True, text=True, encoding='utf-8', errors='replace',
        timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
