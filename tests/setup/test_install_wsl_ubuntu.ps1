[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$installerPath = Join-Path $repoRoot 'scripts/setup/install_wsl_ubuntu.ps1'

# Dot-sourcing only loads Invoke-WslInstaller; the production entry point is
# guarded so this test never runs a real WSL command.
. $installerPath

$script:MockMode = ''
$script:MockCalls = @()

function wsl.exe {
    param(
        [Parameter(ValueFromRemainingArguments = $true)]
        [string[]]$Arguments
    )

    $script:MockCalls += ,@($Arguments)
    $command = @($Arguments) -join ' '

    switch ($script:MockMode) {
        'absent' {
            if ($Arguments[0] -eq '--list') {
                $global:LASTEXITCODE = 1
                return 'The Windows Subsystem for Linux is not installed.'
            }
            if ($Arguments[0] -eq '--install') {
                $global:LASTEXITCODE = 0
                return 'WSL installation staged; restart required.'
            }
        }
        'staged' {
            if ($Arguments[0] -eq '--list') {
                $global:LASTEXITCODE = 1
                return 'WSL is waiting for a restart.'
            }
            if ($Arguments[0] -eq '--install') {
                $global:LASTEXITCODE = 0
                return 'The requested operation is successful. Restart required.'
            }
        }
        'present' {
            if ($command -eq '--list --quiet') {
                $global:LASTEXITCODE = 0
                return 'Ubuntu-24.04'
            }
            if ($command -eq '--set-default-version 2') {
                $global:LASTEXITCODE = 0
                return 'Default version set to 2.'
            }
            if ($command -eq '--list --verbose') {
                $global:LASTEXITCODE = 0
                return @(
                    '  NAME            STATE           VERSION'
                    '* Ubuntu-24.04    Stopped         2'
                )
            }
        }
    }

    $global:LASTEXITCODE = 99
    return "Unexpected mocked wsl.exe invocation: $command"
}

function Assert-True {
    param(
        [Parameter(Mandatory)]
        [bool]$Condition,
        [Parameter(Mandatory)]
        [string]$Message
    )
    if (-not $Condition) {
        throw "Assertion failed: $Message"
    }
}

function Invoke-TestInstaller {
    param(
        [Parameter(Mandatory)]
        [ValidateSet('absent', 'staged', 'present')]
        [string]$Mode
    )

    $script:MockMode = $Mode
    $script:MockCalls = @()
    $messages = [System.Collections.Generic.List[string]]::new()
    $writer = {
        param($Message)
        $messages.Add([string]$Message) | Out-Null
    }
    $exitCode = Invoke-WslInstaller -NoLaunch -AdministratorCheck { $true } -MessageWriter $writer

    [pscustomobject]@{
        ExitCode = $exitCode
        Calls    = @($script:MockCalls)
        Messages = @($messages)
    }
}

$absent = Invoke-TestInstaller -Mode absent
Assert-True ($absent.ExitCode -eq 0) 'WSL-absent probe returns success after staging install'
Assert-True (@($absent.Calls | ForEach-Object { @($_) -join ' ' }) -contains '--install --distribution Ubuntu-24.04 --no-launch') 'WSL-absent state invokes --install'

$staged = Invoke-TestInstaller -Mode staged
Assert-True ($staged.ExitCode -eq 0) 'staged/reboot state exits 0'
Assert-True (@($staged.Messages | Where-Object { $_ -match 'WSL installation is staged' }).Count -gt 0) 'staged/reboot state prints staged message'
Assert-True (@($staged.Messages | Where-Object { $_ -match 'Restart Windows' }).Count -gt 0) 'staged/reboot state prints one concrete continuation instruction'

$present = Invoke-TestInstaller -Mode present
Assert-True ($present.ExitCode -eq 0) 'Ubuntu-24.04 WSL2 state exits 0'
Assert-True (-not (@($present.Calls | ForEach-Object { @($_) -join ' ' }) -match '^--install')) 'present WSL2 state does not reinstall'
Assert-True (@($present.Calls | ForEach-Object { @($_) -join ' ' }) -contains '--set-default-version 2') 'present WSL2 state checks default version'
Assert-True (@($present.Messages | Where-Object { $_ -match 'installed as WSL 2' }).Count -gt 0) 'present WSL2 state reports ready'

Write-Output 'PASS: WSL absent, reboot-staged, and existing WSL2 installer states'
