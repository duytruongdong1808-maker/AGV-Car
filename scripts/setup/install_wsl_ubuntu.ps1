[CmdletBinding()]
param(
    [switch]$NoLaunch
)

$ErrorActionPreference = 'Stop'

function Test-IsAdministrator {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = [Security.Principal.WindowsPrincipal]::new($identity)
    return $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
}

function Get-Ubuntu24Installed {
    @(wsl.exe --list --quiet 2>$null |
        ForEach-Object { $_.Trim() } |
        Where-Object { $_ -match '^Ubuntu-24\.04$' })
}

if (-not (Test-IsAdministrator)) {
    throw 'Run this script from an elevated PowerShell window (Run as administrator).'
}

if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
    throw 'wsl.exe is not available on this Windows installation.'
}

$ubuntu = @(Get-Ubuntu24Installed)
if ($ubuntu.Count -eq 0) {
    Write-Host 'Installing WSL 2 and Ubuntu 24.04. Windows may request a reboot.'
    wsl.exe --install --distribution Ubuntu-24.04 --no-launch
    if ($LASTEXITCODE -ne 0) {
        throw "wsl.exe --install failed with exit code $LASTEXITCODE. Complete any Windows reboot request, then rerun this script."
    }
    $ubuntu = @(Get-Ubuntu24Installed)
    if ($ubuntu.Count -eq 0) {
        Write-Host 'Windows has staged the WSL components but requires a reboot.'
        Write-Host 'Restart Windows, then rerun this same script from elevated PowerShell.'
        exit 0
    }
}

wsl.exe --set-default-version 2
if ($LASTEXITCODE -ne 0) {
    throw "Could not set WSL 2 as the default version (exit code $LASTEXITCODE)."
}

$verboseList = @(wsl.exe --list --verbose 2>$null | ForEach-Object { $_.Trim() })
$ubuntuLine = $verboseList | Where-Object { $_ -match 'Ubuntu-24\.04' } | Select-Object -First 1
if ($ubuntuLine -and $ubuntuLine -match '\s1\s*$') {
    Write-Host 'Converting Ubuntu-24.04 to WSL 2.'
    wsl.exe --set-version Ubuntu-24.04 2
    if ($LASTEXITCODE -ne 0) {
        throw "Could not convert Ubuntu-24.04 to WSL 2 (exit code $LASTEXITCODE). Stop the distribution if it is running and rerun this script."
    }
}

if ($NoLaunch) {
    Write-Host 'Ubuntu 24.04 is installed as WSL 2.'
    Write-Host 'Launch it once with: wsl.exe --distribution Ubuntu-24.04'
    Write-Host 'Complete the Linux username/password prompt, then run scripts/setup/setup_ubuntu_jazzy.sh inside Ubuntu.'
    exit 0
}

Write-Host 'Launching Ubuntu 24.04 for first-run account creation.'
Write-Host 'Complete the username/password prompt, then run scripts/setup/setup_ubuntu_jazzy.sh inside Ubuntu.'
wsl.exe --distribution Ubuntu-24.04
