<#
.SYNOPSIS
    The relay: tools/dev/run_tests.py, its arguments passed on as given (-h lists them) - the same on Linux
    and macOS run as python -X utf8 tools/dev/run_tests.py.
.EXAMPLE
    .\run_tests.ps1 --coverage 25
.EXAMPLE
    .\run_tests.ps1 --linux --file test_errands.py --python 3.12
#>
# Continue, not Stop: python writes to stderr, which PowerShell 5.1 would raise as a NativeCommandError.
$ErrorActionPreference = 'Continue'
. (Join-Path (Split-Path -Parent $PSScriptRoot) 'env.ps1') -Quiet
Push-Location $PSScriptRoot
$code = 1
try {
    & python -X utf8 tools/dev/run_tests.py @args
    # 130 is run_tests.py's STOPPED: Ctrl+C, not a suite saying no
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
