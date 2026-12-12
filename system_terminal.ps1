<#
.SYNOPSIS
    The terminal: the front page and the board's live views.
.DESCRIPTION
    One process, `python -m terminal` (host/terminal/): the loader reads the
    pages under host/terminal/pages/, lists them on the front page, preloads
    the model into memory and runs the picked page there - so a second page
    opens on what the first already loaded.
.PARAMETER Name
    Skip the front page and go straight to a page or an item by name:
    session, imu, angle, adc, gate_drivers, rotor_observer,
    thermal_observer, humanoid, quad, helicopter, ornithopter, aerobat, chat, claude, atlas.
.PARAMETER Port
    The board: native://, the firmware's cores built for this host, in real time; emulator://
    the image on Renode (host/tools/emu), a VCP the bench's - COM4. None named, the tier the
    front page keeps (L: SIM native://, EMU emulator://, NAT the board's port).
.PARAMETER Simulated
    No cable: the stand-in.
.PARAMETER Frames
    Stop after this many rather than running until closed - the smoke.
.EXAMPLE
    .\system_terminal.ps1
.EXAMPLE
    .\system_terminal.ps1 -Port COM4
#>
param(
    [ValidateSet('session', 'imu', 'angle', 'adc', 'gate_drivers',
                 'rotor_observer', 'thermal_observer', 'humanoid', 'quad', 'helicopter',
                 'ornithopter', 'aerobat', 'chat', 'claude', 'atlas')]
    [string]$Name,
    [string]$Port = '',
    [switch]$Simulated,
    [int]$Frames = 0
)

# Continue, not Stop: a native exe writing to stderr becomes a
# NativeCommandError in PowerShell 5.1, and python does write there.
$ErrorActionPreference = 'Continue'

# The frames are box drawing; a console left on the OEM codepage prints them as
# mojibake.
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

. (Join-Path $PSScriptRoot 'env.ps1') -Quiet

$argv = @('-X', 'utf8', '-m', 'terminal')
if ($Name) { $argv += $Name }
if ($Port) { $argv += @('--port', $Port) }
if ($Simulated) { $argv += '--simulated' }
if ($Frames -gt 0) { $argv += @('--frames', [string]$Frames) }

Push-Location (Join-Path $PSScriptRoot 'host')
# A python that never started leaves no exit code: that is a failure, not 0.
$code = 1
try {
    & python @argv
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
