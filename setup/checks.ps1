# checks.ps1 - what a bench has beside the host suite (tools/setup/shared.py suite): the serial ports, cube-cmake,
# CubeMX.

function Test-Setup {
    $ports = @()
    try {
        $ports = [System.IO.Ports.SerialPort]::GetPortNames()
    } catch {
        $ports = @()
    }
    if ($ports.Count -gt 0) {
        Write-Item 'serial ports' 'ok' ($ports -join ', ')
    } else {
        Write-Item 'serial ports' 'note' 'no COM port - is the ST-Link plugged in?'
    }

    $cmake = Find-CubeCmake
    if ($null -eq $cmake) {
        Write-Item 'cube-cmake' 'note' 'none in the VS Code extension here - cmake builds the images'
    } else {
        Write-Item 'cube-cmake' 'ok' $cmake
    }

    if (-not $SkipCubeMX) {
        # Find-CubeMX, so a standalone install from st.com counts as much as
        # the bundle.
        $mxExe = Find-CubeMX
        if ($null -eq $mxExe) {
            Write-Item 'STM32CubeMX' 'missing' 'cube bundle install --yes stm32cubemx-application'
        } else {
            Write-Item 'STM32CubeMX' 'ok' $mxExe
        }
    }
}
