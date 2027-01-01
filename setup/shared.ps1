# shared.ps1 - the steps alike on every system, run by a python (host/tools/setup/shared.py): the hooks, the user's
# PATH, the packages, Renode, the model, the gate in containers, the cores, the images, the papers; and the tasks, those
# steps and this setup's own areas side by side (host/tools/setup/tasks.py). Their rows and what they leave to do are
# taken into this report; host/requirements.txt and its optional sets (requirements-cuda13.txt, requirements-cuda12.txt, requirements-gpu.txt, requirements-3d.txt,
# requirements-leaks.txt, requirements-hangs.txt, requirements-face.txt, requirements-linux.txt) are laid there.

function Get-Runner {
    <#
  The python that runs setup's own steps: the one found, else the one fetched for the page (setup/python.txt), which
        needs none of the packages; $null where neither is.
#>
    if ($script:Python) { return $script:Python }
    $own = (Get-OwnPython).Exe
    if (Test-Path $own) { return $own }
    return $null
}

function Read-Report {
    <#
  A step's lines as they come, taken into this report: its rows, its heads, what it leaves; its other words passed on.
#>
    process {
        $line = "$_"
        if ($line -match '^-- (.+?) -*$') {
            Write-Head $Matches[1]
        } elseif ($line -match '^  (todo|later) +(.*)$') {
            Add-Todo $Matches[2] -Optional:($Matches[1] -eq 'later')
        } elseif ($line -match '^  (ok|done|missing|doing|failed|manual|note|waiting) ') {
            $cells = $line.PadRight(37)                # the cells of Write-Item: the state's 8, the name's 26
            $state, $name, $detail = $Matches[1], $cells.Substring(10, 26).Trim(), $cells.Substring(37).Trim()
            if ($cells[36] -ne ' ') { $name, $detail = $cells.Substring(10).Trim() -split ' +', 2 }     # one past its cells
            Write-Item $name $state "$detail"
        } elseif ($line -ne '') {
            Write-Host $line
        }
    }
}

function Invoke-Shared {
    param([string[]]$Steps, [string[]]$Words = @())
    $runner = Get-Runner
    if (-not $runner) { return }
    if ($Check) { $Words += '--check' } elseif ($script:OnlyChanges) { $Words += '--changes' }
    & $runner -X utf8 (Join-Path $Host_ 'tools\setup\shared.py') @Steps @Words 2>&1 | Read-Report
    if ($LASTEXITCODE -ne 0) {
        Write-Item ($Steps -join ', ') 'failed' "host/tools/setup/shared.py exit $LASTEXITCODE"
        Add-Todo "python host/tools/setup/shared.py $($Steps -join ' ') failed - read its output"
    }
}

function Invoke-Tasks {
    <#
  The tasks of $Names side by side, each once what it waits for is laid; an area among them is this setup run again for
        it alone (-Area), on the same words.
#>
    param([string[]]$Names, [string[]]$Words = @())
    $own = @(Get-Words @('Check', 'Page', 'Yes', 'NoPull', 'NoBuild', 'Tests', 'Area'))
    $argv = @($Names | Select-Object -Unique) + $Words + @('--') + $own
    & (Get-Runner) -X utf8 (Join-Path $Host_ 'tools\setup\tasks.py') @argv 2>&1 | Read-Report
    if ($LASTEXITCODE -ne 0) {
        Write-Item 'setup tasks' 'failed' "host/tools/setup/tasks.py exit $LASTEXITCODE"
        Add-Todo 'python host/tools/setup/tasks.py failed - read its output'
    }
}
