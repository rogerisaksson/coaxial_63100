# toolchain.ps1 - the ST toolchain: VS Code and its extensions, the cube bundles (gcc,
# cmake, ninja, programmer, gdb, CubeMX), the ST-Link driver, CubeMX and CubeIDE installers,
# the FW_H7 package; or the winget toolchain.

$BundleRoot = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles'
$CubeH7Url = 'https://www.st.com/en/embedded-software/stm32cubeh7.html'
$CubeMXUrl = 'https://www.st.com/en/development-tools/stm32cubemx.html'
$CubeIDEUrl = 'https://www.st.com/en/development-tools/stm32cubeide.html'

function Find-Cube {
    <#
  cube.exe is the bundle manager, and it is the whole reason this script
        can install the ST toolchain without a browser.
        itself: it ships inside the stm32cube-ide-core VS Code extension,
        which
        is why the extension has to be installed before the toolchain can
        be.
#>
    $roots = @(
        (Join-Path $env:USERPROFILE '.vscode\extensions'),
        (Join-Path $env:USERPROFILE '.vscode-insiders\extensions'),
        (Join-Path $env:USERPROFILE '.vscode-server\extensions')
    )
    foreach ($root in $roots) {
        if (-not (Test-Path $root)) { continue }
        $ext = Get-ChildItem $root -Directory -Filter 'stmicroelectronics.stm32cube-ide-core-*' `
                             -ErrorAction SilentlyContinue |
               Sort-Object Name -Descending | Select-Object -First 1
        if ($null -eq $ext) { continue }
        $exe = Join-Path $ext.FullName 'resources\binaries\win32\x86_64\cube.exe'
        if (Test-Path $exe) { return $exe }
    }
    return $null
}

function Get-NewestBundle {
    param([string]$Name)
    $dir = Join-Path $BundleRoot $Name
    if (-not (Test-Path $dir)) { return $null }
    return Get-ChildItem $dir -Directory -ErrorAction SilentlyContinue |
        Sort-Object -Property @{Expression = {
            $stem = ($_.Name -split '\+')[0]
            try { [version]$stem } catch { [version]'0.0.0' }
        }} -Descending | Select-Object -First 1
}


$ToolchainHead = 'ST toolchain (bundles under %LOCALAPPDATA%\stm32cube)'

# Bundle name -> the executable that proves it arrived whole.
$BundleNeeds = [ordered]@{
    'gnu-tools-for-stm32' = 'arm-none-eabi-gcc.exe'
    'cmake'               = 'cmake.exe'
    'ninja'               = 'ninja.exe'
    'programmer'          = 'STM32_Programmer_CLI.exe'
    'gnu-gdb-for-stm32'   = 'arm-none-eabi-gdb.exe'
    'stlink-gdbserver'    = ''
    'stlink-server'       = ''
    'stlink-usb-driver'   = ''
}

# Not in the table above because it is 835 MB on disk and nothing in the build
# reaches for it: CubeMX regenerates core/ from the .ioc and is otherwise idle.
if (-not $SkipCubeMX) { $BundleNeeds['stm32cubemx-application'] = '' }

# ONE EXTENSION LIST, the same way pyproject.toml has one dependency list.
$ExtensionWhy = @{
    'stmicroelectronics.stm32-vscode-extension' = 'the toolchain, the debuggers and cube.exe'
    'ms-vscode.cpptools'                        = 'IntelliSense over the HAL'
    'ms-python.python'                          = 'host/'
    'ms-toolsai.jupyter'                        = 'notebook_examples/ in the editor'
    'ollama.ollama'                             = "the local model in VS Code's chat picker"
    'anthropic.claude-code'                     = "the chooser's BOARD CHAT page; .mcp.json wires it to the board"
}

function Get-RecommendedExtensions {
    <#
  The ids out of .vscode/extensions.json.
        ConvertFrom-Json will not read that file as it stands - it is JSONC,
        VS Code allows // comments and this repository uses them to say why
        each id is there.
        file puts one after code, and a // inside a string would have to be
        a
        URL, which an extension id cannot contain.
        Ollama.ollama is dropped here on purpose.
        editor half of the same daemon - so -SkipOllama still leaves the two
        out together, which is what that switch promises.
        A tree without the file still gets the three without which nothing
        in
        this repository resolves, rather than a setup that installs nothing.
#>

    $fallback = @(
        'stmicroelectronics.stm32-vscode-extension',
        'ms-vscode.cpptools',
        'ms-python.python'
    )

    $path = Join-Path $Root '.vscode\extensions.json'
    if (-not (Test-Path $path)) { return $fallback }

    try {
        $stripped = (Get-Content $path) | Where-Object { $_ -notmatch '^\s*//' }
        $json = ($stripped -join "`n") | ConvertFrom-Json
    } catch {
        Write-Item 'extensions.json' 'failed' ('unreadable: ' + $_.Exception.Message)
        return $fallback
    }

    $ids = @($json.recommendations)
    if ($ids.Count -eq 0) { return $fallback }
    return @($ids | Where-Object { $_ -ne 'ollama.ollama' })
}

$Extensions = Get-RecommendedExtensions

function Test-Bundles {
    Write-Head $ToolchainHead
    $absent = @()
    foreach ($name in $BundleNeeds.Keys) {
        $bundle = Get-NewestBundle $name

        # CubeMX is the one entry here that has a second, equally valid home:
        # st.com's installer puts it under Program Files.
        if (($null -eq $bundle) -and ($name -eq 'stm32cubemx-application')) {
            $standalone = Find-CubeMX
            if ($null -ne $standalone) {
                Write-Item $name 'ok' ('installed from st.com: ' + $standalone)
                continue
            }
        }

        if ($null -eq $bundle) {
            if (-not $script:OnlyChanges) { Write-Item $name 'missing' '' }     # laid one by one, each said then
            $absent += $name
            continue
        }
        $exe = $BundleNeeds[$name]
        $detail = $bundle.Name
        if ($exe -ne '') {
            $path = Join-Path $bundle.FullName ('bin\' + $exe)
            if (-not (Test-Path $path)) { $detail = $bundle.Name + ' (no ' + $exe + ')' }
        }
        Write-Item $name 'ok' $detail
    }
    return $absent
}

# The extension that carries cube.exe, laid with the editor: the bundles wait for it, not for the rest.
$CubeExtension = 'stmicroelectronics.stm32-vscode-extension'

function Install-Editor {
    <#
  VS Code, and the extension that carries cube.exe.
#>
    Write-Head $ToolchainHead
    $code = Find-Code
    if ($null -eq $code) {
        Write-Item 'vs code' 'missing' 'Microsoft.VisualStudioCode'
        if (-not (Install-WingetPackage -Id 'Microsoft.VisualStudioCode' `
                                        -Why 'it carries cube.exe, which fetches the ST toolchain')) { return }
        $code = Find-Code
        if ($null -eq $code) {
            Write-Item 'vs code' 'failed' 'installed, but not where it is looked for'
            Add-Todo 'open a new shell for VS Code on PATH, then run again'
            return
        }
        Write-Item 'vs code' 'done' (Get-CodeVersion $code)
    } else {
        Write-Item 'vs code' 'ok' (Get-CodeVersion $code)

        # Installed is not current, and here that is not cosmetic: the STM32
        # pack is version-matched to the editor, and an editor left behind gets
        # extensions that decline to load rather than an error saying why.
        # -Upgrade only: an install pass must not restart the editor it runs in.
        if ($Upgrade) {
            Update-WingetPackage -Id 'Microsoft.VisualStudioCode' -What 'vs code' `
                                 -Why 'the STM32 pack is version-matched to the editor' | Out-Null
        }
    }
    Install-ExtensionSet @($CubeExtension)
}

function Install-ExtensionSet {
    param([string[]]$Ids)

    # --list-extensions is one call and it is not a fast one, so it is asked
    # once here rather than per extension.
    $code = Find-Code
    $installed = $(if ($code) { & $code --list-extensions 2>$null } else { @() })
    foreach ($id in $Ids) {
        $why = $ExtensionWhy[$id]
        if ($null -eq $why) { $why = '' }
        if ($installed -contains $id) {
            Write-Item $id 'ok' $why
            continue
        }
        Write-Item $id 'missing' $why
        $prompt = "code --install-extension $id ?"
        if ($why -ne '') { $prompt = $prompt + "  ($why)" }
        if ($code -and (Confirm-Step $prompt)) {
            & $code --install-extension $id --force
            if ($LASTEXITCODE -eq 0) {
                Write-Item $id 'done' 'installed'
            } else {
                Write-Item $id 'failed' "code exit $LASTEXITCODE"
                Add-Todo "code --install-extension $id"
            }
        } else {
            Add-Todo "code --install-extension $id"
        }
    }
}

function Install-Extensions {
    <#
  The other extensions .vscode/extensions.json recommends, and whether the checked-in configuration is here.
#>
    Write-Head $ToolchainHead
    Install-ExtensionSet @($Extensions | Where-Object { $_ -ne $CubeExtension })

    # The editor's configuration is checked in, so on a full clone it is
    # already right and there is nothing to install: the Board chat terminal
    # profile, Ctrl+Shift+B, IntelliSense over the HAL and the MCP server all
    # arrive with the repository.
    $config = @(
        '.vscode\settings.json',
        '.vscode\tasks.json',
        '.vscode\extensions.json',
        '.vscode\c_cpp_properties.json',
        '.mcp.json'
    )
    $gone = @($config | Where-Object { -not (Test-Path (Join-Path $Root $_)) })
    if ($gone.Count -eq 0) {
        Write-Item 'workspace config' 'ok' 'terminal profile, tasks, IntelliSense, MCP server'
    } else {
        Write-Item 'workspace config' 'missing' ($gone -join ', ')
        Add-Todo ('these are checked in and absent here - restore them with ' +
                  '`git checkout -- ' + ($gone -join ' ') + '`')
    }
}

function Install-Bundles {
    <#
  The ST toolchain, without a browser.
        `cube bundle install --yes NAME` downloads from developer.st.com and
        unpacks under %LOCALAPPDATA%, no account and no click-through, and
        the
        --yes answers the licence question the same way opening the bundles
        manager in VS Code would.
        set up and not finish; it finishes it now.
        One bundle at a time on purpose.
        fails whole, and the failure that matters here is a 300 MB download
        dropping at 90% on bench wifi - the other seven should still be in
        place afterwards.
#>
    param([string[]]$Absent)

    if ($Absent.Count -eq 0) { return }

    $cube = Find-Cube
    if ($Check) {
        Write-Item 'cube' $(if ($cube) { 'ok' } else { 'note' }) $(if ($cube) { $cube } else { 'comes with the editor''s extension' })
        Add-Todo ('cube bundle install --yes ' + ($Absent -join ' '))
        return
    }
    if (($null -eq $cube) -and ($code = Find-Code)) {
        & $code --install-extension stmicroelectronics.stm32cube-ide-core --force 2>$null | Out-Null
        $cube = Find-Cube
    }
    if ($null -eq $cube) {
        Write-Item 'cube' 'failed' 'comes with the stm32cube-ide-core extension'
        Add-Todo ('the STM32 extension was just installed but its cube.exe is not ' +
                  'on disk yet - open VS Code once to let it unpack, then run this ' +
                  'script again to fetch: ' + ($Absent -join ', '))
        return
    }
    Write-Item 'cube' 'ok' $cube

    foreach ($name in $Absent) {
        Write-Item $name 'doing' 'developer.st.com'
        $size = ''
        if ($name -eq 'stm32cubemx-application') { $size = '308 MB down, 835 MB on disk' }
        $prompt = "cube bundle install $name ?"
        if ($size -ne '') { $prompt = $prompt + "  ($size)" }
        if (-not (Confirm-Step $prompt)) {
            Add-Todo "cube bundle install --yes $name"
            continue
        }
        & $cube bundle install --yes $name
        # cube's exit code is not the whole answer: it is 0 for "nothing to do"
        # as well as for a completed install.
        if ($null -ne (Get-NewestBundle $name)) {
            Write-Item $name 'done' (Get-NewestBundle $name).Name
        } else {
            Write-Item $name 'failed' "cube exit $LASTEXITCODE"
            Add-Todo "cube bundle install --yes $name   (failed once already)"
        }
    }
}

function Find-CubeCmake {
    <#
  cube-cmake, the editor extension's: it builds with the bundles the project pins. $null where the extension
        carries none for this processor; cmake builds then, with the same.
#>
    $ext = Get-ChildItem (Join-Path $env:USERPROFILE '.vscode\extensions') -Directory `
                         -Filter 'stmicroelectronics.stm32cube-ide-build-cmake-*' -ErrorAction SilentlyContinue |
           Sort-Object Name -Descending | Select-Object -First 1
    if ($null -ne $ext) {
        $exe = Join-Path $ext.FullName 'resources\cube-cmake\win32\x86_64\cube-cmake.exe'
        if (Test-Path $exe) { return $exe }
    }
    return (Get-Tool 'cube-cmake')
}

function Install-ProjectBundles {
    <#
  The bundles at the versions the project pins (.settings/bundles-lock.store.json): every build takes those
        alone (tools/dev/shell.py chosen), cube-cmake's and, where the editor's extension carries none for this
        processor, cmake's.
#>
    $pins = Join-Path $Root '.settings\bundles-lock.store.json'
    if (-not (Test-Path $pins)) { return }
    $lock = Get-Content $pins -Raw | ConvertFrom-Json
    $pinned = @($lock.resolved | Where-Object { $_.platform -in 'x86_64-windows', 'all' })
    $lacks = { @($pinned | Where-Object { -not (Test-Path (Join-Path $BundleRoot "$($_.name)\$($_.version)")) } |
                 ForEach-Object { "$($_.name) $($_.version)" }) }
    $absent = & $lacks
    if ($absent.Count -eq 0) {
        Write-Item 'project bundles' 'ok' "$($pinned.Count) at the versions .settings pins"
        return
    }
    Write-Item 'project bundles' 'missing' ($absent -join ', ')
    $cube = Find-Cube
    if (($null -eq $cube) -or -not (Confirm-Step 'cube bundle install --project ?  (the versions .settings pins)')) {
        Add-Todo 'cube bundle install --yes --project   (in the checkout)'
        return
    }
    Push-Location $Root
    try { & $cube bundle install --yes --project } finally { Pop-Location }
    $absent = & $lacks
    if ($absent.Count -eq 0) {
        Write-Item 'project bundles' 'done' "$($pinned.Count) at the versions .settings pins"
    } else {
        Write-Item 'project bundles' 'failed' ($absent -join ', ')
        Add-Todo 'cube bundle install --yes --project   (in the checkout; failed once already)'
    }
}

function Install-StLinkDriver {
    <#
  The USB driver, which is the one thing here that needs administrator
        rights - so it is asked for on its own rather than folded into the
        bundle loop above, and -SkipDriver turns it off outright.
        Without it Windows enumerates the ST-Link as an unknown device: the
        VCP
        appears, so `board all` finds a COM port, while SWD does not, so
        flashing fails with a probe error that reads like a cable fault.
        the elevation prompt.
#>

    if ($SkipDriver) { return }

    Write-Head $ToolchainHead
    $cube = Find-Cube
    if (($null -eq $cube) -or ($null -eq (Get-NewestBundle 'stlink-usb-driver'))) {
        if ($Check) {
            Write-Item 'st-link usb driver' 'missing' 'after its bundle; needs administrator'
            Add-Todo 'cube stlink-usb-driver-adm-install   (after the bundles; an elevation prompt)'
        }
        return
    }

    $out = (& $cube stlink-usb-driver-install-check 2>&1) -join "`n"
    if ($out -match 'stlink') {
        Write-Item 'st-link usb driver' 'ok' 'installed'
        return
    }
    Write-Item 'st-link usb driver' 'missing' 'needs administrator'
    if (-not (Confirm-Step 'install the ST-Link USB driver ?  (elevation prompt)')) {
        Add-Todo "cube stlink-usb-driver-adm-install   (run from an elevated shell)"
        return
    }
    try {
        $proc = Start-Process -FilePath $cube -ArgumentList 'stlink-usb-driver-adm-install' `
                              -Verb RunAs -Wait -PassThru
        if ($proc.ExitCode -eq 0) {
            Write-Item 'st-link usb driver' 'done' 'installed'
        } else {
            Write-Item 'st-link usb driver' 'failed' ("exit " + $proc.ExitCode)
            Add-Todo 'cube stlink-usb-driver-adm-install   (run from an elevated shell)'
        }
    } catch {
        Write-Item 'st-link usb driver' 'failed' $_.Exception.Message
        Add-Todo 'cube stlink-usb-driver-adm-install   (run from an elevated shell)'
    }
}

. (Join-Path $PSScriptRoot 'toolchain_st.ps1')
