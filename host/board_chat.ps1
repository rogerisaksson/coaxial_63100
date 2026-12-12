<#
.SYNOPSIS
    The bench prompt, the model and the board in one window: python -m coaxial_ollama.bench, its arguments
    passed on as given (-h lists them) - the same on Linux and macOS through env.sh's board_chat.
.EXAMPLE
    .\board_chat.ps1 --simulated --ask "what does the NTC read?"
#>
# Continue, not Stop: python writes to stderr, which PowerShell 5.1 would raise as a NativeCommandError.
$ErrorActionPreference = 'Continue'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
. (Join-Path (Split-Path -Parent $PSScriptRoot) 'env.ps1') -Quiet
Push-Location $PSScriptRoot
$code = 1
try {
    & python -X utf8 -m coaxial_ollama.bench @args
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
