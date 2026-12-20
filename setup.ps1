<#
.SYNOPSIS
    From a clone to a built image answering on the emulator, in one run.
.DESCRIPTION
    update    git pull --ff-only; the pulled setup instead, if changed       setup\update.ps1
    check     every dependency, nothing fetched: the plan                    setup\<area>.ps1
    install   the plan, after one yes (-Yes: none)                           setup\<area>.ps1
    build     the C cores, both images, zero warnings                        host\tools\setup\shared.py
    emulate   the Debug image on Renode, answering the library               host\tools\setup\shared.py
    notebooks the papers behind their sources, written and run               host\tools\setup\shared.py
    Areas: machine, toolchain, emulator, ollama, linux; what is alike on every system - the packages, Renode, the
    model, the gate in containers - is host\tools\setup\shared.py's, setup.sh's too. Exit 0: nothing outstanding.
    Every shell afterwards: . .\env.ps1
.PARAMETER Check
    Report only: no pull, no install, no build.
.PARAMETER Page
    The terminal's install page (host/tools/setup/page.py), as system_terminal.ps1 opens it on a new machine.
.PARAMETER Yes
    Install the plan without asking.
.PARAMETER NoPull
    Leave the checkout as it is.
.PARAMETER NoBuild
    Stop after the install.
.PARAMETER Tests
    After the emulator, the offline gate (host: tools/dev/run_tests.py --offline).
.PARAMETER Upgrade
    Also upgrade VS Code through winget: the STM32 pack is version-matched to it.
.PARAMETER Model
    The ollama tag to pull.
.PARAMETER Prefer
    What the automatic model choice optimises for.
.PARAMETER SkipOllama
    Leave the model side alone - a machine that only builds and flashes.
.PARAMETER SkipLinux
    Leave the gate on Linux out: no container engine, no runner images (run_tests.py --linux), no arm64
    QEMU with SVE2 and SME2 nor arm64 images (--arch arm64).
.PARAMETER SkipRenode
    Leave the emulator out.
.PARAMETER SkipCubeMX
    Do not install STM32CubeMX.
.PARAMETER SkipDriver
    Do not touch the ST-Link USB driver.
.PARAMETER SkipFirmware
    Do not look for the STM32Cube FW_H7 package.
.PARAMETER FirmwarePackage
    A STM32Cube_FW_H7_Vx.y.z.zip, or an unpacked copy, into the CubeMX repository.
.PARAMETER CubeMXInstaller
    An STM32CubeMX installer already on disk, instead of the bundle.
.PARAMETER SkipCubeIDE
    Do not look for or offer STM32CubeIDE.
.PARAMETER CubeIDEInstaller
    An STM32CubeIDE installer already on disk.
.PARAMETER Repository
    Where CubeMX keeps its firmware packages.
.PARAMETER WingetToolchain
    cmake, ninja and arm-none-eabi-gcc from winget instead of the VS Code bundles.
.PARAMETER PythonVersion
    The CPython release to install from python.org when python is absent, e.g. '3.13.1'.
.PARAMETER AllowScripts
    Set the CurrentUser execution policy to RemoteSigned, so env.ps1 loads.
.PARAMETER Mesh3D
    Include the optional 3D mesh export, GLB and visual diff/delta toolchain (host/requirements-3d.txt).
.PARAMETER Leaks
    Include the optional memory and resource leak analysis toolchain (host/requirements-leaks.txt).
.PARAMETER Hangs
    Include the optional deadlock and infinite-loop analysis toolchain (host/requirements-hangs.txt).
#>
[CmdletBinding()]
param(
    [switch]$Check,
    [switch]$Page,
    [switch]$Yes,
    [switch]$NoPull,
    [switch]$NoBuild,
    [switch]$Tests,
    [switch]$Upgrade,
    [string]$Model,
    [ValidateSet('speed', 'capability')]
    [string]$Prefer = 'speed',
    [switch]$SkipOllama,
    [switch]$SkipLinux,
    [switch]$SkipRenode,
    [switch]$SkipCubeMX,
    [switch]$SkipDriver,
    [switch]$SkipFirmware,
    [string]$FirmwarePackage,
    [string]$CubeMXInstaller,
    [switch]$SkipCubeIDE,
    [string]$CubeIDEInstaller,
    [string]$Repository = (Join-Path $env:USERPROFILE 'STM32Cube\Repository'),
    [switch]$WingetToolchain,
    [string]$PythonVersion,
    [switch]$AllowScripts,
    [switch]$Mesh3D,
    [switch]$Leaks,
    [switch]$Hangs
)

$ErrorActionPreference = 'Continue'
$ProgressPreference = 'SilentlyContinue'           # its bar slows a download many times over in PowerShell 5.1
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
try { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8 } catch { $null = $_ }     # no console: a pipe's own
$Root = $PSScriptRoot
$Host_ = Join-Path $Root 'host'
$script:Todo = @()
$script:Optional = @()
$script:Python = $null
$script:Argv = $PSBoundParameters

foreach ($part in 'report', 'machine', 'shared', 'toolchain', 'emulator', 'ollama', 'linux', 'checks',
                  'update', 'build') {
    . (Join-Path $Root "setup\$part.ps1")
}

function Open-Page {
    <#
  The terminal's install page. Python draws it; where none is here its still picture stands for it
        (setup/front.ans), INSTALL and QUIT its two choices, till the python it is drawn by is laid.
#>
    $words = @()
    $python = Find-Python
    if ($null -eq $python) {
        if ([Console]::IsInputRedirected -or [Console]::IsOutputRedirected) {
            Write-Host 'nothing laid here yet: run .\setup.ps1'
            exit 1
        }
        Clear-Host
        [Console]::Write([IO.File]::ReadAllText((Join-Path $Root 'setup\front.ans')))
        do { $key = [Console]::ReadKey($true).Key } until ($key -in 'I', 'Enter', 'Q', 'Escape')
        Clear-Host
        if ($key -in 'Q', 'Escape') { exit 1 }
        $script:Yes = $true
        $python = Get-Python
        if ($null -eq $python) { exit 1 }
        $words = @('--go')
    }
    # Not read by this script: the page asks the console itself, and a stream taken here is none.
    & $python -X utf8 (Join-Path $Host_ 'tools\setup\page.py') @words
    exit $LASTEXITCODE
}

function Invoke-Dependencies {
    <#
  Every dependency, each after what it needs: checked with $Check set, installed without.
#>
    $script:Python = Test-Machine
    $sets = @()
    if ($Mesh3D) { $sets += @('--with', 'mesh3d') }
    if ($Leaks) { $sets += @('--with', 'leaks') }
    if ($Hangs) { $sets += @('--with', 'hangs') }
    Invoke-Shared @('hooks', 'path', 'packages') $sets
    if ($WingetToolchain) {
        Install-WingetToolchain
    } else {
        Install-VsCodeExtensions -Absent (Test-Bundles)
        Install-StLinkDriver
    }
    Install-CubeMXFromInstaller
    Install-FirmwarePackage
    Install-CubeIDE
    if (-not $SkipRenode) { Invoke-Shared @('emulator') }
    Install-Simulations
    if (-not $SkipOllama) { Install-Ollama }
    if (-not $SkipLinux) { Install-Linux }
}

if ($Page) { Open-Page }

Write-Banner

if (-not ($Check -or $NoPull)) { Update-Checkout }

# Everything checked before anything is fetched; the misses are the plan.
$asked = $Check
$Check = $true
Invoke-Dependencies
$Check = $asked
if (($script:Todo.Count -gt 0) -and (-not $Check) -and (Approve-Plan $script:Todo)) {
    $script:Todo = @()
    $script:Optional = @()
    $Yes = $true
    $script:OnlyChanges = $true
    Invoke-Dependencies
    $script:OnlyChanges = $false
}

if (-not ($Check -or $NoBuild)) {
    Invoke-Shared @('cores', 'firmware', 'emulated')
    if ($Tests) { Test-Gate }
}
Invoke-Shared @('notebooks', 'suite')
Test-Setup
Write-Summary

exit $(if ($script:Todo.Count -gt 0) { 1 } else { 0 })
