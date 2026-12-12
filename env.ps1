<#
.SYNOPSIS
    Puts this project's tools on PATH for the current shell, and its commands.
.DESCRIPTION
    host/tools/dev/shell.py says what - the STM32 bundles, cube and cube-cmake, ollama and claude before
    PATH; cbuild, cflash, cube-cmake, cube-release, cubemx, cubemx-script, board, dbg and board_chat as
    functions - and this runs it; env.sh is the same on Linux and macOS. Only python itself is found here,
    which python cannot do.
.PARAMETER Quiet
    Print nothing on success.
#>
[CmdletBinding()]
param([switch]$Quiet)

$env:PYTHONUTF8 = '1'
# python: a per-user python.org or pymanager install, the newest, where PATH has none that runs - the
# Store's alias is an empty file.
$python = Get-Command 'python' -ErrorAction SilentlyContinue
if (($null -eq $python) -or ((Get-Item $python.Source -ErrorAction SilentlyContinue).Length -eq 0)) {
    $found = @((Join-Path $env:LOCALAPPDATA 'Programs\Python'), (Join-Path $env:LOCALAPPDATA 'Python')) |
        Where-Object { Test-Path $_ } |
        ForEach-Object { Get-ChildItem $_ -Directory -ErrorAction SilentlyContinue } |
        Where-Object { Test-Path (Join-Path $_.FullName 'python.exe') } |
        Sort-Object Name -Descending | Select-Object -First 1
    if ($null -ne $found) { $env:Path = "$($found.FullName);$env:Path" }
}
$told = @('--pwsh')
if ($Quiet) { $told += '--quiet' }
Invoke-Expression ((& python -X utf8 (Join-Path $PSScriptRoot 'host\tools\dev\shell.py') @told) -join "`n")
