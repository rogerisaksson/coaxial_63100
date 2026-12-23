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
    Areas: $Areas below, each laid, built and asked beside the others once what it waits for is there (host\tools\
    setup\tasks.py); what is alike on every system - the packages, Renode, the model, the gate in containers - is
    host\tools\setup\shared.py's, setup.sh's too. Exit 0: nothing outstanding.
    Every shell afterwards: . .\env.ps1
.PARAMETER Check
    Report only: no pull, no install, no build.
.PARAMETER Page
    The terminal's install page (host/tools/setup/page.py), as system_terminal.ps1 opens it on a new machine.
.PARAMETER Area
    One area alone, laid and told to the setup that runs it: a task's (host/tools/setup/tasks.py), not a person's.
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
    [string]$Area,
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

foreach ($part in 'report', 'python', 'machine', 'shared', 'toolchain', 'emulator', 'ollama', 'linux', 'checks',
                  'update', 'build', 'page') {
    . (Join-Path $Root "setup\$part.ps1")
}

# The areas by name, in the report's order: what each lays, looked at with $Check set. Those that lack something are
# laid side by side, each by a setup.ps1 of its own (-Area); host/tools/setup/tasks.py says what each waits for.
$Areas = [ordered]@{
    manager = { Install-Manager }
    python = { Install-Python }
    git = { Install-Git }
    compiler = { Install-Compiler; Install-Runtime }
    policy = { Set-ShellPolicy }
}
if ($WingetToolchain) {
    $Areas.toolchain = { Install-WingetToolchain }
} else {
    $Areas.editor = { Install-Editor }
    $Areas.extensions = { Install-Extensions }
    $Areas.bundles = { Install-Bundles -Absent (Test-Bundles); Install-ProjectBundles }
    if (-not $SkipDriver) { $Areas.driver = { Install-StLinkDriver } }
}
# What both systems lay by the same steps, and what is built of all of it.
$Shared = @('hooks', 'path', 'packages') + @(if (-not $SkipRenode) { 'emulator' })
$Built = @(if (-not $NoBuild) { 'cores', 'meshes', 'firmware', 'emulated' }) + @('notebooks', 'suite')

function Test-Dependencies {
    <#
  Every dependency looked at, nothing laid; what lacks something is $script:Wanted.
#>
    $script:Wanted = @($Shared) + @(if ($Upgrade) { 'editor' })
    foreach ($name in $Areas.Keys) {
        $before = $script:Todo.Count
        & $Areas[$name]
        if ($script:Todo.Count -gt $before) { $script:Wanted += $name }
    }
    Invoke-Shared $Shared $Sets
}

function Invoke-Rest {
    <#
  What nothing here waits for, one after another: ST's installers, the simulations, the model, the gate on Linux.
#>
    Install-CubeMXFromInstaller
    Install-FirmwarePackage
    Install-CubeIDE
    Install-Simulations
    if (-not $SkipOllama) { Install-Ollama }
    if (-not $SkipLinux) { Install-Linux }
}

if ($Page) { Open-Page }

$Sets = @(if ($Mesh3D) { '--with', 'mesh3d' }) + @(if ($Leaks) { '--with', 'leaks' }) + @(if ($Hangs) { '--with', 'hangs' })

if ($Area) {
    $Yes = $true
    $script:Child = $true
    $script:OnlyChanges = $true
    & $Areas[$Area]
    exit 0
}

Write-Banner

if (-not ($Check -or $NoPull)) { Update-Checkout }

# Everything checked before anything is fetched; the misses are the plan.
$asked = $Check
$Check = $true
Test-Dependencies
Invoke-Rest
$Check = $asked
$laying = ($script:Todo.Count -gt 0) -and (-not $Check) -and (Approve-Plan $script:Todo)
if ($laying) {
    $script:Todo = @()
    $script:Optional = @()
    $Yes = $true
    $script:OnlyChanges = $true
}
if ($Check) {
    Invoke-Shared @('notebooks', 'suite')
} elseif ($laying -or $script:Python) {         # no python and no yes: nothing is fetched, nothing built
    if (-not (Get-Runner)) {
        Write-Item 'python to run setup by' 'doing' 'fetched into .cache\setup'
        $why = Invoke-Fetch
        if ($why) { Write-Item 'python to run setup by' 'failed' $why; exit 1 }
        Write-Item 'python to run setup by' 'done' (Get-Runner)
    }
    Invoke-Tasks (@(if ($laying) { $script:Wanted }) + $Built) $Sets
    $script:Python = Find-Python
    if ($laying) { Invoke-Rest }
    $script:OnlyChanges = $false
    if ($Tests -and -not $NoBuild) { Test-Gate }
}
Test-Setup
# Whole: what setup laid kept as its inputs stand, so the launcher asks nothing till one moves.
if ((-not $Check) -and ($script:Todo.Count -eq 0)) { Invoke-Shared @('kept') }
Write-Summary

exit $(if ($script:Todo.Count -gt 0) { 1 } else { 0 })
