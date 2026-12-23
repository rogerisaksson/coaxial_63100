<#
.SYNOPSIS
    The terminal: the front page and the board's live views, one process.
.DESCRIPTION
    `python -m terminal` (host/terminal/), its arguments passed on as given - `-h` lists them;
    system_terminal.sh is the same on Linux and macOS. The loader reads the pages under
    host/terminal/pages/, lists them on the front page and runs the picked one in this process. Where
    COAXIAL_LAID is unsaid (env.ps1) setup's page comes first (setup.ps1 -Page): INSTALL on a machine with nothing
    laid, UPDATE where setup is behind the checkout, nothing asked where nothing is. Where scripts are not let run
    yet, as on a new Windows: system_terminal.cmd.
.EXAMPLE
    .\system_terminal.ps1
.EXAMPLE
    .\system_terminal.ps1 adc --simulated --frames 300
#>
# Continue, not Stop: python writes to stderr, which PowerShell 5.1 would raise as a NativeCommandError.
$ErrorActionPreference = 'Continue'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
. (Join-Path $PSScriptRoot 'env.ps1') -Quiet
if (-not $env:COAXIAL_LAID) {
    & (Join-Path $PSScriptRoot 'setup.ps1') -Page
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    . (Join-Path $PSScriptRoot 'env.ps1') -Quiet
}
Push-Location (Join-Path $PSScriptRoot 'host')
$code = 1
try {
    & python -X utf8 -m terminal @args
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
