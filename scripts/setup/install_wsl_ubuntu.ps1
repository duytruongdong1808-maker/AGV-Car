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

function Invoke-WslCommand {
    <#
      Native WSL probes write a diagnostic to stderr when WSL is not installed.
      PowerShell can surface that diagnostic as a NativeCommandError, which is
      terminating while the caller has ErrorActionPreference=Stop. Keep the
      relaxed preference scoped to this wrapper and return the exit code so
      callers can classify "not ready" without hiding real install failures.
    #>
    param(
        [Parameter(Mandatory)]
        [string[]]$Arguments
    )

    $previousPreference = $ErrorActionPreference
    $output = @()
    $exitCode = 1
    try {
        $ErrorActionPreference = 'Continue'
        $output = @(& wsl.exe @Arguments 2>&1)
        $exitCode = [int]$LASTEXITCODE
    }
    catch {
        $output = @($_)
    }
    finally {
        $ErrorActionPreference = $previousPreference
    }

    [pscustomobject]@{
        Output   = $output
        ExitCode = $exitCode
    }
}

function Invoke-WslInteractive {
    param(
        [Parameter(Mandatory)]
        [string[]]$Arguments
    )

    $previousPreference = $ErrorActionPreference
    $exitCode = 1
    try {
        # Keep the Ubuntu account prompt attached to the user's terminal.
        $ErrorActionPreference = 'Continue'
        & wsl.exe @Arguments
        $exitCode = [int]$LASTEXITCODE
    }
    catch {
        $exitCode = 1
    }
    finally {
        $ErrorActionPreference = $previousPreference
    }
    return $exitCode
}

function Get-WslOutputText {
    param(
        [Parameter(Mandatory)]
        $Result
    )
    @($Result.Output | ForEach-Object { [string]$_ })
}

function Test-WslRestartRequired {
    param(
        [Parameter(Mandatory)]
        $Result
    )
    $text = (Get-WslOutputText -Result $Result) -join "`n"
    return $text -match '(?i)(restart|reboot|restarting|pending|requires.+restart)'
}

function Get-WslListProbe {
    $result = Invoke-WslCommand -Arguments @('--list', '--quiet')
    $names = @()
    if ($result.ExitCode -eq 0) {
        $names = @(
            Get-WslOutputText -Result $result |
                ForEach-Object { $_.Trim() } |
                Where-Object { $_ -match '^Ubuntu-24\.04$' }
        )
    }
    [pscustomobject]@{
        ExitCode       = $result.ExitCode
        UbuntuPresent  = ($names.Count -gt 0)
        Output         = $result.Output
    }
}

function Write-InstallerMessage {
    param(
        [Parameter(Mandatory)]
        [scriptblock]$Writer,
        [Parameter(Mandatory)]
        [string]$Message
    )
    & $Writer $Message
}

function Write-WslRebootInstructions {
    param(
        [Parameter(Mandatory)]
        [scriptblock]$Writer
    )
    Write-InstallerMessage -Writer $Writer -Message 'WSL installation is staged but Windows must reboot before Ubuntu can start.'
    Write-InstallerMessage -Writer $Writer -Message 'Restart Windows, then rerun this same script from elevated PowerShell.'
    return 0
}

function Write-WslNotReadyInstructions {
    param(
        [Parameter(Mandatory)]
        [scriptblock]$Writer
    )
    Write-InstallerMessage -Writer $Writer -Message 'WSL is not ready to report the Ubuntu-24.04 state.'
    Write-InstallerMessage -Writer $Writer -Message 'If Windows requested a reboot, restart Windows, then rerun this same script from elevated PowerShell.'
    return 0
}

function Write-WslCommandOutput {
    param(
        [Parameter(Mandatory)]
        $Result,
        [Parameter(Mandatory)]
        [scriptblock]$Writer
    )
    foreach ($line in Get-WslOutputText -Result $Result) {
        if (-not [string]::IsNullOrWhiteSpace($line)) {
            Write-InstallerMessage -Writer $Writer -Message $line
        }
    }
}

function Invoke-WslInstaller {
    [CmdletBinding()]
    param(
        [switch]$NoLaunch,
        [scriptblock]$AdministratorCheck = { Test-IsAdministrator },
        [scriptblock]$MessageWriter = { param($Message) Write-Host $Message }
    )

    if (-not (& $AdministratorCheck)) {
        throw 'Run this script from an elevated PowerShell window (Run as administrator).'
    }

    if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
        throw 'wsl.exe is not available on this Windows installation.'
    }

    # A failed list query is expected when WSL itself is absent or waiting for
    # Windows to finish a feature installation. Treat it as not registered yet;
    # do not let native stderr abort the script before --install is attempted.
    $state = Get-WslListProbe
    if (-not $state.UbuntuPresent) {
        Write-InstallerMessage -Writer $MessageWriter -Message 'Installing WSL 2 and Ubuntu 24.04. Windows may request a reboot.'
        $install = Invoke-WslCommand -Arguments @('--install', '--distribution', 'Ubuntu-24.04', '--no-launch')
        Write-WslCommandOutput -Result $install -Writer $MessageWriter

        $stateAfterInstall = Get-WslListProbe
        if ($stateAfterInstall.UbuntuPresent) {
            $state = $stateAfterInstall
        }
        elseif ($install.ExitCode -eq 0 -or $stateAfterInstall.ExitCode -ne 0 -or (Test-WslRestartRequired -Result $install)) {
            return (Write-WslRebootInstructions -Writer $MessageWriter)
        }
        else {
            throw "wsl.exe --install failed with exit code $($install.ExitCode)."
        }
    }

    $defaultVersion = Invoke-WslCommand -Arguments @('--set-default-version', '2')
    if ($defaultVersion.ExitCode -ne 0) {
        if (Test-WslRestartRequired -Result $defaultVersion) {
            return (Write-WslRebootInstructions -Writer $MessageWriter)
        }
        throw "Could not set WSL 2 as the default version (exit code $($defaultVersion.ExitCode))."
    }

    $verbose = Invoke-WslCommand -Arguments @('--list', '--verbose')
    if ($verbose.ExitCode -ne 0) {
        return (Write-WslNotReadyInstructions -Writer $MessageWriter)
    }

    $ubuntuLine = Get-WslOutputText -Result $verbose |
        Where-Object { $_ -match 'Ubuntu-24\.04' } |
        Select-Object -First 1
    if (-not $ubuntuLine -or $ubuntuLine -notmatch '\s([12])\s*$') {
        return (Write-WslNotReadyInstructions -Writer $MessageWriter)
    }

    $wslVersion = [int]$Matches[1]
    if ($wslVersion -eq 1) {
        Write-InstallerMessage -Writer $MessageWriter -Message 'Converting Ubuntu-24.04 to WSL 2.'
        $conversion = Invoke-WslCommand -Arguments @('--set-version', 'Ubuntu-24.04', '2')
        Write-WslCommandOutput -Result $conversion -Writer $MessageWriter
        if ($conversion.ExitCode -ne 0) {
            if (Test-WslRestartRequired -Result $conversion) {
                return (Write-WslRebootInstructions -Writer $MessageWriter)
            }
            throw "Could not convert Ubuntu-24.04 to WSL 2 (exit code $($conversion.ExitCode)). Stop the distribution if it is running and rerun this script."
        }
    }

    if ($NoLaunch) {
        Write-InstallerMessage -Writer $MessageWriter -Message 'Ubuntu 24.04 is installed as WSL 2.'
        Write-InstallerMessage -Writer $MessageWriter -Message 'Launch it once with: wsl.exe --distribution Ubuntu-24.04'
        Write-InstallerMessage -Writer $MessageWriter -Message 'Complete the Linux username/password prompt, then run scripts/setup/setup_ubuntu_jazzy.sh inside Ubuntu.'
        return 0
    }

    Write-InstallerMessage -Writer $MessageWriter -Message 'Launching Ubuntu 24.04 for first-run account creation.'
    Write-InstallerMessage -Writer $MessageWriter -Message 'Complete the username/password prompt, then run scripts/setup/setup_ubuntu_jazzy.sh inside Ubuntu.'
    $launchCode = Invoke-WslInteractive -Arguments @('--distribution', 'Ubuntu-24.04')
    if ($launchCode -ne 0) {
        throw "Ubuntu-24.04 exited with code $launchCode."
    }
    return 0
}

# Dot-sourcing defines functions for the mock-based test without touching WSL.
if ($MyInvocation.InvocationName -ne '.') {
    $installerExitCode = Invoke-WslInstaller -NoLaunch:$NoLaunch
    exit $installerExitCode
}
