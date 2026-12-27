# machine.ps1 - Windows, winget, python (found, or installed from python.org), git, gh, node,
# a host gcc with Microsoft's C++ runtime, the execution policy, each an area of setup.ps1's. Which python a new shell finds
# is tools/setup/shells.py's.
#
# What host/ looks up or runs that no step of setup installs, and what each comes with - a commit
# waits (host/tools/dev/depends.py) till setup names every program the tree seeks: objdump and nm with
# gcc; arm-none-eabi-objdump and arm-none-eabi-size with gnu-tools-for-stm32; powershell, taskkill
# and tasklist are Windows' own, and curl.exe; nvidia-smi a card's driver's; clang and cc another system's
# compilers, sought where gcc is not (tools/cores/build.py).

function Get-PythonGate {
    <#
  The minors CI runs host/ on (.github/workflows/gate.yml), oldest first: the floor, and last
        the one it is developed on. Setup takes and installs only these: a newer python is one
        no suite has run on.
#>
    # $script:, not $Root: Find-Python's own $root is the same name to PowerShell. The list
    # workflow job's one stated default: PYTHONS: ${{ inputs.pythons || '3.12 3.14' }}.
    $ci = Get-Content (Join-Path $script:Root '.github\workflows\gate.yml') -Raw -ErrorAction SilentlyContinue
    $matrix = [regex]::Match([string]$ci,
                             'PYTHONS:.*?''([\d. ]+)''').Groups[1].Value
    return @([regex]::Matches($matrix, '\d+\.\d+') | ForEach-Object { [version]$_.Value } | Sort-Object)
}

function Test-PythonRuns {
    <#
  Whether the python at $Exe runs, is between the minors CI runs and is an x86-64 one. The Store's alias
        is a zero-byte file that prints "Python was not found" and exits 49; an Anaconda's 3.8 and a Visual Studio's
        3.6 stood on the machine this was measured on. x86-64 on an ARM64 Windows too, which runs it emulated:
        VTK, cadquery-ocp and casadi have no win_arm64 wheel (an arm64 Python builds MuJoCo's of its source,
        host/tools/setup/physics.py), and the C cores are built beside them.
#>
    param([string]$Exe)

    if ([string]::IsNullOrWhiteSpace($Exe)) { return $false }
    $item = Get-Item $Exe -ErrorAction SilentlyContinue
    if (($null -eq $item) -or ($item.Length -eq 0)) { return $false }
    # No double quote in the snippet: PowerShell 5.1 rewrites their quoting on the way to a native program.
    $code = 'import sys, sysconfig; print(sys.version_info[0], sys.version_info[1], sysconfig.get_platform())'
    $line = ''
    try { $line = "$(& $Exe -c $code 2>$null | Select-Object -First 1)" } catch { return $false }
    if ($line -notmatch '^(\d+) (\d+) win-amd64$') { return $false }

    $gate = Get-PythonGate
    $minor = [version]"$($Matches[1]).$($Matches[2])"
    return (($gate.Count -gt 0) -and ($minor -ge $gate[0]) -and ($minor -le $gate[-1]))
}


function Find-Python {
    <#
  python.exe, from a python.org per-user install.
        The installer writes under %LOCALAPPDATA%\Programs\Python\PythonXXX
        and
        only adds itself to the *user* PATH - which, like every PATH edit in
        this script, reaches shells opened after it and not this one.
        the well-known install directory before concluding python is absent,
        so
        an install this same run just performed does not get reported as
        missing a moment later.
        Every candidate is run before it is believed - see Test-PythonRuns
        for
        what was on the bench machine that made that necessary.
#>
    $found = Get-Tool 'python'
    if (Test-PythonRuns $found) { return $found }

    foreach ($root in @((Join-Path $env:LOCALAPPDATA 'Programs\Python'),
                        (Join-Path $env:LOCALAPPDATA 'Python'))) {
        if (-not (Test-Path $root)) { continue }
        # Sorted on the number, not the name: as strings Python39 comes after
        # Python314, which is exactly the pair this project sits between.
        $dirs = Get-ChildItem $root -Directory -ErrorAction SilentlyContinue |
            Sort-Object {
                $m = [regex]::Match($_.Name, '^Python3(\d+)$|^pythoncore-3\.(\d+)')
                if ($m.Success) {
                    [int]$(if ($m.Groups[1].Success) { $m.Groups[1].Value } else { $m.Groups[2].Value })
                } else { -1 }
            } -Descending
        foreach ($dir in $dirs) {
            $exe = Join-Path $dir.FullName 'python.exe'
            if (Test-PythonRuns $exe) {
                $env:PATH = $dir.FullName + ';' + (Join-Path $dir.FullName 'Scripts') + ';' + $env:PATH
                return $exe
            }
        }
    }

    # Last, the launcher: it knows about installs this script did not make - an
    # all-users one, or a path nobody would guess.
    $launcher = Get-Tool 'py'
    if ($null -ne $launcher) {
        $listed = @()
        try { $listed = (& $launcher -0p 2>$null) } catch { $listed = @() }
        foreach ($line in $listed) {
            if ($line -match '([A-Za-z]:\\[^"]+python\.exe)') {
                $exe = $Matches[1].Trim()
                if (Test-PythonRuns $exe) {
                    $dir = Split-Path $exe
                    $env:PATH = $dir + ';' + (Join-Path $dir 'Scripts') + ';' + $env:PATH
                    return $exe
                }
            }
        }
    }

    return $null
}

function Resolve-PythonVersion {
    <#
  The newest release of the minor CI develops on (Get-PythonGate) with a Windows x86-64
        installer (Test-PythonRuns: on an ARM64 machine too), asked of python.org's own ftp index rather than pinned as a constant here
        -
        the same reasoning as Resolve-Model: one source of truth, asked
        live,
        rather than a version number that goes stale the day it is written.
        -PythonVersion overrides this outright, which is also the fallback
        when the index cannot be reached at all - a bench with no internet
        to
        python.org has nowhere else this number could come from.
#>

    if ($PythonVersion) { return $PythonVersion }
    $minor = (Get-PythonGate)[-1]

    try {
        $index = Invoke-WebRequest -Uri 'https://www.python.org/ftp/python/' -UseBasicParsing -TimeoutSec 15
    } catch {
        Write-Item 'python.org index' 'failed' $_.Exception.Message
        return "$minor.0"
    }
    $versions = [regex]::Matches($index.Content, 'href="(3\.\d+\.\d+)/"') |
        ForEach-Object { $_.Groups[1].Value } |
        Where-Object { $_ -like "$minor.*" } |
        Sort-Object -Property @{ Expression = { [version]$_ } } -Descending

    foreach ($v in $versions) {
        $url = "https://www.python.org/ftp/python/$v/python-$v-amd64.exe"
        try {
            $head = Invoke-WebRequest -Uri $url -Method Head -UseBasicParsing -TimeoutSec 15
            if ($head.StatusCode -eq 200) { return $v }
        } catch {
            continue
        }
    }
    return "$minor.0"
}

function Install-PythonFromOrg {
    <#
  Python, from python.org rather than winget.
        A per-user install (InstallAllUsers=0) needs no administrator, which
        matters here because nothing else in this script does either.
        PrependPath=1 is what makes `python` resolve in shells opened after
        this one; Include_test=0 skips the standard library test suite,
        which
        this project never imports.
#>

    $version = Resolve-PythonVersion
    $url = "https://www.python.org/ftp/python/$version/python-$version-amd64.exe"
    $installer = Join-Path $env:TEMP "python-$version-amd64.exe"
    $gate = Get-PythonGate
    $minor = [version](($version -split '\.')[0..1] -join '.')
    if (($minor -lt $gate[0]) -or ($minor -gt $gate[-1])) {
        Write-Item 'python' 'failed' ('-PythonVersion {0}: CI runs {1}-{2}, and setup takes no other' -f $version, $gate[0], $gate[-1])
        Add-Todo ('setup.ps1 -PythonVersion {0}.x, or without it for the newest {0}' -f $gate[-1])
        return $null
    }

    Write-Item 'python' 'missing' "python.org $version"
    if (-not (Confirm-Step "download and run the python.org $version installer ?  (per-user, no admin)")) {
        Add-Todo "download $url and run it, or: setup.ps1 -Yes -PythonVersion $version"
        return $null
    }

    try {
        Invoke-WebRequest -Uri $url -OutFile $installer -UseBasicParsing
    } catch {
        # a download cut short left its part of the installer in TEMP
        Remove-Item $installer -Force -ErrorAction SilentlyContinue
        Write-Item 'python' 'failed' ('download failed: ' + $_.Exception.Message)
        Add-Todo "download $url by hand and run it with: /quiet InstallAllUsers=0 PrependPath=1"
        return $null
    }

    try {
        $proc = Start-Process -FilePath $installer -ArgumentList @(
            '/quiet', 'InstallAllUsers=0', 'PrependPath=1', 'Include_test=0'
        ) -Wait -PassThru
    } catch {
        Write-Item 'python' 'failed' $_.Exception.Message
        Add-Todo "run $installer by hand: /quiet InstallAllUsers=0 PrependPath=1"
        return $null
    } finally {
        Remove-Item $installer -Force -ErrorAction SilentlyContinue
    }

    if ($proc.ExitCode -ne 0) {
        Write-Item 'python' 'failed' ("installer exit " + $proc.ExitCode)
        Add-Todo "run the python.org $version installer by hand - it exited $($proc.ExitCode)"
        return $null
    }

    $python = Find-Python
    if ($null -eq $python) {
        Write-Item 'python' 'failed' 'installer reported success but python.exe was not found'
        Add-Todo "python installed but not found under $(Join-Path $env:LOCALAPPDATA 'Programs\Python') - check the install"
        return $null
    }
    Write-Item 'python' 'done' $python
    return $python
}


function Get-Python {
    <#
  The python setup lays into: found, or installed from python.org where none of CI's minors is here - its path,
        $null where there is none.
#>
    $gate = Get-PythonGate
    if ($gate.Count -eq 0) {
        Write-Item 'python' 'failed' '.github/workflows/gate.yml names no python matrix: no minor to take'
        Add-Todo 'give .github/workflows/gate.yml its python matrix back - setup takes the minors CI runs'
        return $null
    }
    $python = Find-Python
    if ($null -eq $python) {
        if ($Check) {
            $want = $(if ($PythonVersion) { $PythonVersion } else { [string]$gate[-1] })
            Write-Item 'python' 'missing' ('none of {0}-{1}, what CI runs - would install python.org {2}' -f $gate[0], $gate[-1], $want)
            Add-Todo ('run without -Check to install python {0} from python.org, or install it by hand' -f $want)
            return $null
        }
        return Install-PythonFromOrg               # Find-Python put its folder on this process's PATH: no new shell
    }
    Write-Item 'python' 'ok' ("$(& $python --version)  $python" -replace '^Python ', '')
    return $python
}


function Install-Winget {
    <#
  winget where it is not: registered for this account - a new one has App Installer provisioned, not registered
        yet -, else by Microsoft's own repair, its module from the PowerShell Gallery (a Server, an ARM64 image).
#>
    Add-AppxPackage -RegisterByFamilyName -MainPackage Microsoft.DesktopAppInstaller_8wekyb3d8bbwe `
                    -ErrorAction SilentlyContinue
    if ($null -ne (Get-Tool 'winget')) { return $true }
    try {
        Install-PackageProvider -Name NuGet -MinimumVersion 2.8.5.201 -Scope CurrentUser -Force -ErrorAction Stop | Out-Null
        Install-Module -Name Microsoft.WinGet.Client -Repository PSGallery -Scope CurrentUser -Force -ErrorAction Stop
        Repair-WinGetPackageManager -Latest -ErrorAction Stop | Out-Null
    } catch {
        Write-Host "$($_.Exception.Message)"
    }
    $env:PATH = $env:PATH + ';' + (Join-Path $env:LOCALAPPDATA 'Microsoft\WindowsApps')
    return ($null -ne (Get-Tool 'winget'))
}


function Install-Manager {
    <#
  Windows as it is, and winget: the rest is asked of it.
#>
    Write-Head 'machine'
    Write-Item 'windows' 'ok' ((Get-CimInstance Win32_OperatingSystem).Caption)
    Write-Item 'powershell' 'ok' $PSVersionTable.PSVersion.ToString()
    if ($null -ne (Get-Tool 'winget')) {
        Write-Item 'winget' 'ok' ''
        return
    }
    Write-Item 'winget' 'missing' 'App Installer - what installs the compiler, the editor and the rest'
    if ((Confirm-Step 'register App Installer, else lay it by Microsoft''s own repair ?') -and (Install-Winget)) {
        Write-Item 'winget' 'done' (Get-Tool 'winget')
    } else {
        if (-not $Check) { Write-Item 'winget' 'failed' 'neither registered nor repaired' }
        Add-Todo 'App Installer from the Microsoft Store, to get winget'
    }
}

function Install-Python {
    <#
  The python setup lays into, its path kept (.cache\setup\python) where it is laid now: the page's own runs the rest.
#>
    Write-Head 'machine'
    $script:Python = Get-Python
    if ((-not $Check) -and $script:Python) {
        [IO.File]::WriteAllText((Join-Path $Root '.cache\setup\python'), $script:Python)
    }
}

function Find-Git {
    <#
  git, on PATH or where its installer puts it, that folder on this process's PATH then.
#>
    $git = Get-Tool 'git'
    if ($null -ne $git) { return $git }
    foreach ($c in @((Join-Path $env:ProgramFiles 'Git\cmd\git.exe'),
                     (Join-Path $env:LOCALAPPDATA 'Programs\Git\cmd\git.exe'))) {
        if (Test-Path $c) {
            $env:PATH = (Split-Path $c) + ';' + $env:PATH
            return $c
        }
    }
    return $null
}

function Install-Git {
    Write-Head 'machine'
    $git = Find-Git
    if ($null -ne $git) {
        Write-Item 'git' 'ok' $git
    } else {
        Write-Item 'git' 'missing' 'Git.Git'
        if (Install-WingetPackage -Id 'Git.Git' -Why 'to update this checkout') {
            $git = Find-Git
            Write-Item 'git' 'done' $(if ($git) { $git } else { 'installed - new shells only' })
        }
    }

    # gh reads what CI could not say in public.
    $gh = Get-Tool 'gh'
    if ($null -eq $gh) {
        $ghExe = Join-Path $env:ProgramFiles 'GitHub CLI\gh.exe'
        if (Test-Path $ghExe) { $gh = $ghExe }
    }
    if ($null -eq $gh) {
        Write-Item 'gh' 'missing' 'optional - GitHub.cli, for watching CI runs'
        Add-Todo -Optional 'winget install --id GitHub.cli --exact, then once: gh auth login'
    } elseif (((& $gh auth status 2>&1) -join ' ') -match 'Logged in') {
        Write-Item 'gh' 'ok' $gh
    } else {
        Write-Item 'gh' 'ok' 'installed - `gh auth login` once to watch CI runs'
        Add-Todo -Optional 'gh auth login   (one time - lets `gh run watch` follow CI)'
    }

    # node runs the Markdown linter (host/tools/dev/lint.py: markdownlint-cli2, fetched at its first use).
    $node = Get-Tool 'node'
    if ($null -eq $node) {
        Write-Item 'node' 'missing' 'optional - OpenJS.NodeJS.LTS, for linting Markdown'
        Add-Todo -Optional 'winget install --id OpenJS.NodeJS.LTS --exact   (tools/dev/lint.py lints Markdown with it)'
    } else {
        Write-Item 'node' 'ok' $node
    }
}

function Find-Compiler {
    <#
  The host's C compiler, as the cores' own build finds it (host/tools/cores/compiler.py), PATH's where no python is.
#>
    $runner = Get-Runner
    if ($null -eq $runner) { return (Get-Tool 'gcc') }
    $code = 'import sys; sys.path.insert(0, sys.argv[1]); from tools.cores import compiler; print(compiler.find_cc() or str())'
    return "$(& $runner -c $code $Host_ 2>$null | Select-Object -First 1)"
}

function Install-Compiler {
    Write-Head 'machine'
    $cc = Find-Compiler
    if ($cc) {
        Write-Item 'host gcc' 'ok' $cc
        return
    }
    Write-Item 'host gcc' 'missing' 'BrechtSanders.WinLibs.POSIX.UCRT - test_modbus_core.py skips without it'
    if (Install-WingetPackage -Id 'BrechtSanders.WinLibs.POSIX.UCRT' -Architecture 'x64' `
                              -Why 'to build the Modbus core on this machine') {
        $cc = Find-Compiler
        Write-Item 'host gcc' 'done' $(if ($cc) { $cc } else { 'installed - new shells only' })
    }
}

function Install-Runtime {
    <#
  Microsoft's C++ runtime, which MuJoCo's library is loaded by (MSVCP140.dll, VCRUNTIME140.dll): its wheel carries
        none of it and a new Windows has none - `import mujoco` ended in "Could not find module ... mujoco.dll (or
        one of its dependencies)" on a Windows Server as it comes, where a machine that ever had Visual Studio or
        a runner's image has it.
#>
    Write-Head 'machine'
    $runtime = Join-Path $env:SystemRoot 'System32\msvcp140.dll'
    if (Test-Path $runtime) {
        Write-Item 'c++ runtime' 'ok' $runtime
        return
    }
    Write-Item 'c++ runtime' 'missing' 'Microsoft.VCRedist.2015+.x64 - MuJoCo''s library is loaded by it'
    if (Install-WingetPackage -Id 'Microsoft.VCRedist.2015+.x64' -Why 'to load MuJoCo''s library') {
        if (Test-Path $runtime) {
            Write-Item 'c++ runtime' 'done' $runtime
        } else {
            Write-Item 'c++ runtime' 'failed' "installed, and no $runtime"
            Add-Todo 'winget install --id Microsoft.VCRedist.2015+.x64 --exact   (MuJoCo''s library is loaded by it)'
        }
    }
}

function Set-ShellPolicy {
    <#
  What a new shell obeys: the first scope that sets a policy, this run's own Process one (Bypass, from the command
        line) apart; none set is Restricted on Windows 11. The plan's yes sets CurrentUser: a new machine's env.ps1
        would not load otherwise.
#>
    Write-Head 'machine'
    $policy, $where = Get-ShellPolicy
    if ($policy -notin 'Restricted', 'AllSigned') {
        Write-Item 'script execution' 'ok' "$where=$policy"
        return
    }
    Write-Item 'script execution' 'missing' "$where=$policy - env.ps1 will not load"
    if ($Check -or -not ($AllowScripts -or $script:OnlyChanges)) {
        Add-Todo 'Set-ExecutionPolicy -Scope CurrentUser RemoteSigned - env.ps1 loads in a normal shell (the plan''s yes sets it)'
        return
    }
    # this process's own Bypass outranks it and that is said as an error, though it is set
    Set-ExecutionPolicy -Scope CurrentUser RemoteSigned -Force -ErrorAction SilentlyContinue
    $policy, $where = Get-ShellPolicy
    if ($policy -in 'Restricted', 'AllSigned') {
        Write-Item 'script execution' 'failed' "$where=$policy outranks CurrentUser - a group policy"
        Add-Todo "a group policy sets ${where}=${policy} - env.ps1 needs RemoteSigned"
    } else {
        Write-Item 'script execution' 'done' "$where=$policy"
    }
}

function Get-ShellPolicy {
    <#
  (policy, scope) a new shell obeys: the first of MachinePolicy, UserPolicy, CurrentUser,
        LocalMachine that sets one; ('Restricted', 'default') where none does.
#>
    $set = @(Get-ExecutionPolicy -List | Where-Object {
        ($_.Scope -ne 'Process') -and ($_.ExecutionPolicy -ne 'Undefined') })
    if ($set.Count -eq 0) { return @('Restricted', 'default') }
    return @([string]$set[0].ExecutionPolicy, [string]$set[0].Scope)
}
