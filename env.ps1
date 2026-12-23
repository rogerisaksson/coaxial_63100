<#
.SYNOPSIS
    Puts this project's tools on PATH for the current shell, and its commands.
.DESCRIPTION
    host/tools/dev/shell.py says what - the STM32 bundles, cube and cube-cmake, ollama and claude before
    PATH; cbuild, cflash, cube-cmake, cube-release, cubemx, cubemx-script, board, dbg and board_chat as
    functions; COAXIAL_LAID where all the terminal runs on is here as setup laid it last (tools/setup/
    current.py) - and this runs it; env.sh is the same on Linux and macOS. Only python itself is found here,
    which python cannot do.
.PARAMETER Quiet
    Print nothing on success.
#>
[CmdletBinding()]
param([switch]$Quiet)

$env:PYTHONUTF8 = '1'
$env:COAXIAL_LAID = ''
# python: the one setup laid into (.cache\setup\python), another being first on the machine's own PATH; else PATH's,
# and where that has none that runs - the Store's alias is an empty file - a per-user python.org or pymanager
# install, the newest.
$kept = Join-Path $PSScriptRoot '.cache\setup\python'
$laid = $(if (Test-Path $kept) { Get-Content $kept -TotalCount 1 } else { '' })
$python = Get-Command 'python' -ErrorAction SilentlyContinue
if ($laid -and (Test-Path $laid)) {
    $folder = Split-Path $laid
    if (($null -eq $python) -or ((Split-Path $python.Source) -ne $folder)) {
        $env:Path = "$folder;$(Join-Path $folder 'Scripts');$env:Path"
    }
} elseif (($null -eq $python) -or ((Get-Item $python.Source -ErrorAction SilentlyContinue).Length -eq 0)) {
    $found = @((Join-Path $env:LOCALAPPDATA 'Programs\Python'), (Join-Path $env:LOCALAPPDATA 'Python')) |
        Where-Object { Test-Path $_ } |
        ForEach-Object { Get-ChildItem $_ -Directory -ErrorAction SilentlyContinue } |
        Where-Object { Test-Path (Join-Path $_.FullName 'python.exe') } |
        Sort-Object Name -Descending | Select-Object -First 1
    if ($null -eq $found) {
        if (-not $Quiet) { Write-Host 'no python here: run .\setup.ps1' -ForegroundColor Yellow }
        return
    }
    $env:Path = "$($found.FullName);$env:Path"
}
$told = @('--pwsh')
if ($Quiet) { $told += '--quiet' }
$says = (& python -X utf8 (Join-Path $PSScriptRoot 'host\tools\dev\shell.py') @told) -join "`n"
if ($says) { Invoke-Expression $says }
