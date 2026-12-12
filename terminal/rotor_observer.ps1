<#
.SYNOPSIS
    The rotor observer: the drive watched live, on the model or the converters:
    terminal/views/show_rotor_observer.py, its arguments passed on as given (-h lists them).
#>
# Continue, not Stop: python writes to stderr, which PowerShell 5.1 would raise as a NativeCommandError.
$ErrorActionPreference = 'Continue'
$root = Split-Path -Parent $PSScriptRoot
. (Join-Path $root 'env.ps1') -Quiet
Push-Location (Join-Path $root 'host')
$code = 1
try {
    & python -X utf8 terminal/views/show_rotor_observer.py @args
    # the view's own exit code: 64 is ESC asking system_terminal.ps1 for the menu
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
