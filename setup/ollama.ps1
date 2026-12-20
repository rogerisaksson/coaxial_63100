# ollama.ps1 - ollama itself and the editor's extension; the daemon's tuning and the model this machine can carry
# are tools/setup/model.py's, alike on every system.

function Find-Ollama {
    <#
  Both installers put ollama.exe under LOCALAPPDATA, and neither reaches
        the PATH of a shell that was already open.
        before concluding it is absent, and splice whatever we find into
        this
        process's PATH so the model pull below works without a new shell.
#>
    $found = Get-Tool 'ollama'
    if ($null -ne $found) { return $found }

    $candidates = @(
        (Join-Path $env:LOCALAPPDATA 'Programs\Ollama\ollama.exe'),
        (Join-Path $env:LOCALAPPDATA 'Microsoft\WinGet\Links\ollama.exe')
    )
    foreach ($c in $candidates) {
        if (Test-Path $c) {
            $env:PATH = (Split-Path $c) + ';' + $env:PATH
            return $c
        }
    }
    return $null
}

function Install-OllamaBinary {
    <#
  Two ways in, and the order is deliberate.
        winget is the tidy one: a known package, an uninstall entry, no code
        off
        the internet through iex.
        source index, and the winget install wants elevation.
        Ollama's own installer script is the fallback.
        under %LOCALAPPDATA%\Programs\Ollama and needs no administrator -
        which
        is also why it is worth having when winget declines.
        remote script, so it is behind its own confirmation rather than
        folded
        into the first one.
#>

    if ($null -ne (Get-Tool 'winget')) {
        if (Confirm-Step 'winget install Ollama.Ollama ?') {
            # Out-Host: winget's lines on the pipeline made this return an array, not the path.
            winget install --id Ollama.Ollama --exact --accept-package-agreements --accept-source-agreements |
                Out-Host
            $found = Find-Ollama
            if ($null -ne $found) { return $found }
            Write-Item 'ollama' 'note' 'winget did not produce an ollama on PATH'
        }
    } else {
        Write-Item 'winget' 'missing' 'falling back to the ollama installer script'
    }

    if (Confirm-Step 'irm https://ollama.com/install.ps1 | iex   ?  (per-user, no admin)') {
        try {
            Invoke-RestMethod -Uri 'https://ollama.com/install.ps1' | Invoke-Expression | Out-Host
        } catch {
            Write-Item 'ollama' 'failed' $_.Exception.Message
            return $null
        }
        return (Find-Ollama)
    }

    return $null
}

function Install-OllamaExtension {
    <#
  The editor half of the same daemon.
        extension: it registers the locally pulled models with VS Code's
        chat
        model picker, so the model answering in the editor is the one on
        11434
        that dbg.py and the runner already talk to - no second copy of the
        weights, no second configuration to keep in step.
        Nothing in this repository needs it.
        server all speak HTTP, so a machine with no VS Code gets a note here
        and not a failure.
#>

    # Find-Code, not Get-Tool: an editor installed a minute ago by the step
    # above is on disk but not on this shell's PATH, and reporting it missing
    # here would be this script disagreeing with itself.
    $code = Find-Code
    if ($null -eq $code) {
        Write-Item 'vs code' 'missing' 'no editor to install Ollama.ollama into'
        Add-Todo 'code --install-extension Ollama.ollama   (once VS Code is installed)'
        return
    }

    $id = 'Ollama.ollama'
    if ((& $code --list-extensions 2>$null) -contains $id) {
        Write-Item $id 'ok' ''
        return
    }
    Write-Item $id 'missing' ''
    if (Confirm-Step "code --install-extension $id ?") {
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

function Install-Ollama {
    Write-Head 'ollama'
    $ollama = Find-Ollama
    if ($null -eq $ollama) {
        Write-Item 'ollama' 'missing' 'Ollama.Ollama, or ollama.com/install.ps1'
        if (-not $Check) { $ollama = Install-OllamaBinary }
        if ($null -eq $ollama) {
            Add-Todo 'winget install --id Ollama.Ollama --exact   (or: irm https://ollama.com/install.ps1 | iex)'
        } else {
            Write-Item 'ollama' 'done' $ollama
        }
    } else {
        Write-Item 'ollama' 'ok' $ollama
    }
    # Which model, the daemon's tuning, whether it answers, the model pulled: tools/setup/model.py.
    $words = @('--prefer', $Prefer)
    if ($Model) { $words += @('--model', $Model) }
    Invoke-Shared @('model') $words
    Install-OllamaExtension
}
