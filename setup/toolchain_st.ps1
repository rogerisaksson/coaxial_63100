# toolchain_st.ps1 - STM32CubeMX, STM32CubeIDE, FW_H7 firmware package, and winget toolchain.

function Find-CubeMX {
    <#
  STM32CubeMX.exe, from either kind of install.
        The bundle is the tidy one and what this script installs.
        who took the installer from st.com has it under Program Files
        instead,
        and telling that machine CubeMX is missing would be this script
        being
        wrong in a way the user can see.
#>

    $bundle = Get-NewestBundle 'stm32cubemx-application'
    if ($null -ne $bundle) {
        $exe = Get-ChildItem $bundle.FullName -Recurse -Filter 'STM32CubeMX*.exe' `
                             -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($null -ne $exe) { return $exe.FullName }
    }
    $candidates = @(
        (Join-Path $env:ProgramFiles 'STMicroelectronics\STM32Cube\STM32CubeMX\STM32CubeMX.exe'),
        (Join-Path ${env:ProgramFiles(x86)} 'STMicroelectronics\STM32Cube\STM32CubeMX\STM32CubeMX.exe'),
        (Join-Path $env:LOCALAPPDATA 'Programs\STMicroelectronics\STM32Cube\STM32CubeMX\STM32CubeMX.exe')
    )
    foreach ($c in $candidates) {
        if (($null -ne $c) -and (Test-Path $c)) { return $c }
    }
    return $null
}

function Install-CubeMXFromInstaller {
    <#
  The other way to get CubeMX: st.com's own installer.
        The bundle above is 308 MB and needs nothing but cube.exe, so it is
        what this script reaches for first.
        where that failed, or where the bundle is not wanted - and for the
        person who would rather see the licence they are agreeing to.
        -CubeMXInstaller runs an installer already on disk.
        download page is opened and the run carries on: a missing CubeMX
        stops
        nothing here.
        model - only to regenerate core/ from the .ioc.
#>

    if ($SkipCubeMX) { return }
    if ($null -ne (Find-CubeMX)) { return }
    if ($Check -and (-not $WingetToolchain) -and (-not $CubeMXInstaller)) { return }

    if ($CubeMXInstaller) {
        if (-not (Test-Path $CubeMXInstaller)) {
            Write-Item 'STM32CubeMX' 'failed' ('no such path: ' + $CubeMXInstaller)
            Add-Todo ('-CubeMXInstaller pointed at ' + $CubeMXInstaller + ', which does not exist')
            return
        }
        if ($Check) {
            Write-Item 'STM32CubeMX' 'missing' ('would run ' + $CubeMXInstaller)
            return
        }
        # ST's installer is a GUI with a licence page in it.
        Write-Item 'STM32CubeMX' 'missing' ('running ' + $CubeMXInstaller)
        try {
            Start-Process -FilePath $CubeMXInstaller -Wait
        } catch {
            Write-Item 'STM32CubeMX' 'failed' $_.Exception.Message
            Add-Todo ('running ' + $CubeMXInstaller + ' failed - read the error above')
            return
        }
        $found = Find-CubeMX
        if ($null -ne $found) {
            Write-Item 'STM32CubeMX' 'done' $found
        } else {
            Write-Item 'STM32CubeMX' 'failed' 'the installer ran, but no STM32CubeMX.exe was found'
            Add-Todo 'STM32CubeMX still not found after running the installer - check where it put itself'
        }
        return
    }

    Write-Item 'STM32CubeMX' 'missing' 'not as a bundle, not under Program Files'
    if (Confirm-Step -Attended 'open the STM32CubeMX download page in a browser ?') {
        Start-Process $CubeMXUrl
        Write-Item 'download page' 'done' $CubeMXUrl
    }
    Add-Todo ($CubeMXUrl + '  -> download the installer, then: setup.ps1 -CubeMXInstaller <the exe>' +
              '   (or let the bundle route fetch it: cube bundle install --yes stm32cubemx-application)')
}

function Find-CubeIDE {
    <#
  stm32cubeide.exe, the Eclipse-based IDE - not the STM32 VS Code
        extension, and not a cube.exe bundle.
        it, which defaults to C:\ST\STM32CubeIDE_x.y.z but lets the user
        pick
        anywhere, so this searches rather than assumes a single path.
#>

    $roots = @(
        'C:\ST',
        $env:ProgramFiles,
        ${env:ProgramFiles(x86)}
    )
    foreach ($root in $roots) {
        if (($null -eq $root) -or (-not (Test-Path $root))) { continue }
        $exe = Get-ChildItem $root -Recurse -Depth 3 -Filter 'stm32cubeide.exe' `
                             -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($null -ne $exe) { return $exe.FullName }
    }
    return $null
}

function Install-CubeIDE {
    <#
  STM32CubeIDE, which nothing in this project's own workflow needs - the
        documented route is VS Code plus cube-cmake.
        it was asked for: whoever wants the Eclipse-based IDE alongside that
        workflow can have this step fetch it, the same way
        Install-CubeMXFromInstaller
        does for CubeMX.
        ST puts this behind a login and a click-through licence on st.com,
        the
        same as CubeMX, so there is no unattended download here either: the
        page opens, a human takes it from there, and -CubeIDEInstaller is
        the
        way back in once the installer is on disk.
#>

    if ($SkipCubeIDE) { return }

    Write-Head 'STM32CubeIDE (optional - not part of this project''s own workflow)'

    $found = Find-CubeIDE
    if ($null -ne $found) {
        Write-Item 'STM32CubeIDE' 'ok' $found
        return
    }

    if ($CubeIDEInstaller) {
        if (-not (Test-Path $CubeIDEInstaller)) {
            Write-Item 'STM32CubeIDE' 'failed' ('no such path: ' + $CubeIDEInstaller)
            Add-Todo ('-CubeIDEInstaller pointed at ' + $CubeIDEInstaller + ', which does not exist')
            return
        }
        if ($Check) {
            Write-Item 'STM32CubeIDE' 'missing' ('would run ' + $CubeIDEInstaller)
            return
        }
        # ST's installer is a GUI with a licence page in it.
        Write-Item 'STM32CubeIDE' 'missing' ('running ' + $CubeIDEInstaller)
        try {
            Start-Process -FilePath $CubeIDEInstaller -Wait
        } catch {
            Write-Item 'STM32CubeIDE' 'failed' $_.Exception.Message
            Add-Todo ('running ' + $CubeIDEInstaller + ' failed - read the error above')
            return
        }
        $found = Find-CubeIDE
        if ($null -ne $found) {
            Write-Item 'STM32CubeIDE' 'done' $found
        } else {
            Write-Item 'STM32CubeIDE' 'failed' 'the installer ran, but no stm32cubeide.exe was found'
            Add-Todo 'STM32CubeIDE still not found after running the installer - check where it put itself'
        }
        return
    }

    Write-Item 'STM32CubeIDE' 'missing' 'needs a login on st.com'
    if ($Check) {
        Add-Todo -Optional ($CubeIDEUrl + '  -> download the installer, then: setup.ps1 -CubeIDEInstaller <the exe>')
        return
    }
    if (Confirm-Step -Attended 'open the STM32CubeIDE download page in a browser ?') {
        Start-Process $CubeIDEUrl
        Write-Item 'download page' 'done' $CubeIDEUrl
    }
    Add-Todo -Optional ($CubeIDEUrl + '  -> download the installer, then: setup.ps1 -CubeIDEInstaller <the exe>')
}

function Get-FirmwareVersion {
    <#
  Which FW_H7 the .ioc was generated against.
        Read from the project rather than pinned here, because CubeMX writes
        it
        and CubeMX is the thing that will complain about it.
            ProjectManager.FirmwarePackage=STM32Cube FW_H7 V1.13.0
#>

    $ioc = Join-Path $Root 'coaxial_63100.ioc'
    if (-not (Test-Path $ioc)) { return $null }
    $line = Select-String -Path $ioc -Pattern '^ProjectManager\.FirmwarePackage=' `
                          -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($null -eq $line) { return $null }
    if ($line.Line -match 'V([0-9]+\.[0-9]+\.[0-9]+)') { return $Matches[1] }
    return $null
}

function Install-FirmwarePackage {
    <#
  The STM32Cube FW_H7 package, which is the one thing here that ST still
        puts behind a login.
        First, what it is and is not for.
        is in this repository, so gcc has its HAL and CMSIS whether or not
        this
        step ever runs.
        repository that has no FW_H7 V1.13.0 in it means CubeMX offers to
        download one, and regenerating against a different version is a
        different core/ than the one in git.
        Three ways in, in the order they are worth trying:
          1.
             share, a stick or another bench, this needs no browser and no
             account.
          2.
             is already installed by the bundle step above.
             st.com account; if it does, so be it - that is ST's decision,
             not
             this script's.
          3.
             licence, downloads the zip, and hands it back through 1.
        What this function will not do is scrape a download out of st.com
        with
        a fabricated user agent.
        (sw-center.st.com) answer 404 now, and the GitHub mirror is
        submodules -
        `drivers/STM32H7xx_HAL_Driver` is a gitlink there, so a zipball of
        the
        tag contains none of the sources that matter.
#>

    if ($SkipFirmware) { return }

    Write-Head 'STM32Cube FW_H7 (CubeMX only - the build does not need it)'

    $version = Get-FirmwareVersion
    if ($null -eq $version) {
        Write-Item 'firmware package' 'ok' 'the .ioc names none'
        return
    }
    $name = 'STM32Cube_FW_H7_V' + $version
    $target = Join-Path $Repository $name

    if (Test-Path $target) {
        Write-Item $name 'ok' $target
        return
    }
    Write-Item $name 'missing' ('optional - not in ' + $Repository)

    # 1. handed to us
    if ($FirmwarePackage) {
        if (-not (Test-Path $FirmwarePackage)) {
            Write-Item 'firmware package' 'failed' ('no such path: ' + $FirmwarePackage)
            Add-Todo ('-FirmwarePackage pointed at ' + $FirmwarePackage + ', which does not exist')
            return
        }
        if ($Check) {
            Write-Item 'firmware package' 'missing' ('would install from ' + $FirmwarePackage)
            return
        }
        if (-not (Test-Path $Repository)) {
            New-Item -ItemType Directory -Path $Repository -Force | Out-Null
        }
        try {
            if ((Get-Item $FirmwarePackage) -is [System.IO.DirectoryInfo]) {
                Copy-Item $FirmwarePackage -Destination $target -Recurse -Force
            } else {
                # The zip carries its own STM32Cube_FW_H7_Vx.y.z top directory,
                # so it expands into the repository rather than into the
                # target.
                Expand-Archive -Path $FirmwarePackage -DestinationPath $Repository -Force
            }
        } catch {
            Write-Item 'firmware package' 'failed' $_.Exception.Message
            Add-Todo ('unpacking ' + $FirmwarePackage + ' failed - read the error above')
            return
        }
        if (Test-Path $target) {
            Write-Item $name 'done' $target
        } else {
            Write-Item $name 'failed' ('unpacked, but there is no ' + $name + ' in ' + $Repository)
            Add-Todo ('the package unpacked under a different name - rename it to ' + $name)
        }
        return
    }

    # 2.
    $mx = Get-NewestBundle 'stm32cubemx-application'
    if ($null -ne $mx) {
        Write-Item 'STM32CubeMX' 'ok' 'its package manager can fetch this one'
        Add-Todo -Optional ('open CubeMX (the `cubemx` command) and let it install ' + $name +
                            ' - Help > Manage embedded software packages')
    }

    # 3. the page
    if (Confirm-Step -Attended 'open the STM32CubeH7 download page in a browser ?') {
        Start-Process $CubeH7Url
        Write-Item 'download page' 'done' $CubeH7Url
    }
    Add-Todo -Optional ($CubeH7Url + '  -> download ' + $name +
                        ', then: setup.ps1 -FirmwarePackage <the zip>')
}

function Install-WingetToolchain {
    Write-Head 'toolchain from winget'
    $packages = [ordered]@{
        'Kitware.CMake'               = 'cmake'
        'Ninja-build.Ninja'           = 'ninja'
        'Arm.GnuArmEmbeddedToolchain' = 'arm-none-eabi-gcc'
    }
    foreach ($id in $packages.Keys) {
        $exe = $packages[$id]
        if ($null -ne (Get-Tool $exe)) {
            Write-Item $exe 'ok' (Get-Tool $exe)
            continue
        }
        Write-Item $exe 'missing' $id
        if (Confirm-Step "winget install $id ?") {
            winget install --id $id --exact --accept-package-agreements --accept-source-agreements
            Write-Item $exe 'done' 'installed - open a new shell for PATH'
        } else {
            Add-Todo "winget install --id $id --exact"
        }
    }
    # No winget package publishes STM32CubeProgrammer.
    $programmer = Get-NewestBundle 'programmer'
    if ($null -ne $programmer) {
        Write-Item 'STM32_Programmer_CLI' 'ok' $programmer.Name
    } elseif ($null -ne (Find-Cube)) {
        Install-Bundles -Absent @('programmer')
    } else {
        Write-Item 'STM32_Programmer_CLI' 'manual' 'not on winget, and no cube.exe here'
        Add-Todo ('STM32CubeProgrammer has to come from st.com by hand (free ' +
                  'account, click-through licence). Install it, then add its bin ' +
                  'directory to PATH - or drop -WingetToolchain and let the ' +
                  'bundle manager fetch it.')
    }
}
