# emulator.ps1 - the electronic_simulations the emulated front end is fitted from; Renode itself is
# tools/setup/renode.py's.

function Install-Simulations {
    <#
  The electronic_simulations submodule: the LTspice runs the emulator's front end is fitted
        from (host/tools/emu/afe_spice.py). Over HTTPS - .gitmodules names it by SSH, and a
        machine without a GitLab key cannot clone that; HTTPS asks for a GitLab login. LTspice itself is only needed to
        refit; the fit is checked in.
#>
    Write-Head 'emulator'
    $sims = Join-Path $Root 'electronic_simulations'
    if (Test-Path (Join-Path $sims 'afe\amplifiers.asc')) {
        Write-Item 'electronic_simulations' 'ok' $sims
    } elseif (Confirm-Step -Attended 'git submodule update --init electronic_simulations (over HTTPS) ?') {
        & git -C $Root -c 'url.https://gitlab.com/.insteadOf=git@gitlab.com:' `
            submodule update --init electronic_simulations 2>&1 | Out-Null
        if (Test-Path (Join-Path $sims 'afe\amplifiers.asc')) {
            Write-Item 'electronic_simulations' 'done' $sims
        } else {
            Write-Item 'electronic_simulations' 'failed' 'the clone did not land'
            Add-Todo 'git submodule update --init electronic_simulations' -Optional
        }
    } else {
        Write-Item 'electronic_simulations' 'missing' 'optional - only afe_spice.py; the traced constants are in coaxial/model/inverter.py'
        Add-Todo 'git submodule update --init electronic_simulations' -Optional
    }

    $ltspice = Join-Path $env:ProgramFiles 'ADI\LTspice\LTspice.exe'
    if (Test-Path $ltspice) {
        Write-Item 'LTspice' 'ok' $ltspice
    } else {
        Write-Item 'LTspice' 'missing' 'optional - only to refit the front end (analog.com, LTspice)'
        Add-Todo 'LTspice, to refit the emulator''s front end from the simulations' -Optional
    }
}
