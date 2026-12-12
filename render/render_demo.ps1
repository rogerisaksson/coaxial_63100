<#
.SYNOPSIS
    The 3D engine's demo and bench: python -m tools.render.demo, its arguments passed on as given (-h lists
    them) - the live console with none, or --test, --calibration, --show and --fit in turn.
.EXAMPLE
    .\render_demo.ps1 --model board
#>
# Continue, not Stop: python writes to stderr, which PowerShell 5.1 would raise as a NativeCommandError.
$ErrorActionPreference = 'Continue'
Push-Location (Join-Path (Split-Path -Parent $PSScriptRoot) 'host')
$code = 1
try {
    & python -X utf8 -m tools.render.demo @args
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
