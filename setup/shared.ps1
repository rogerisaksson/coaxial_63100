# shared.ps1 - the steps alike on every system, run by the python setup found (host/tools/setup/shared.py): the
# hooks, the user's PATH, the packages, Renode, the model, the gate in containers, the cores, the images, the papers.
# Their rows and what they leave to do are taken into this report; host/requirements.txt and its optional sets
# (requirements-gpu.txt, requirements-3d.txt, requirements-leaks.txt, requirements-hangs.txt, requirements-face.txt,
# requirements-linux.txt) are laid there.

function Invoke-Shared {
    param([string[]]$Steps, [string[]]$Words = @())
    if (-not $script:Python) { return }
    if ($Check) { $Words += '--check' } elseif ($script:OnlyChanges) { $Words += '--changes' }
    & $script:Python -X utf8 (Join-Path $Host_ 'tools\setup\shared.py') @Steps @Words 2>&1 | ForEach-Object {
        $line = "$_"
        if ($line -match '^-- (.+?) -*$') {
            Write-Head $Matches[1]
        } elseif ($line -match '^  (todo|later) +(.*)$') {
            Add-Todo $Matches[2] -Optional:($Matches[1] -eq 'later')
        } elseif ($line -match '^  (ok|done|missing|doing|failed|manual|note) ') {
            $cells = $line.PadRight(37)                # the cells of Write-Item: the state's 8, the name's 26
            Write-Item $cells.Substring(10, 26).Trim() $cells.Substring(2, 8).Trim() $cells.Substring(37).Trim()
        } elseif ($line -ne '') {
            Write-Host $line
        }
    }
    if ($LASTEXITCODE -ne 0) {
        Write-Item ($Steps -join ', ') 'failed' "host/tools/setup/shared.py exit $LASTEXITCODE"
        Add-Todo "python host/tools/setup/shared.py $($Steps -join ' ') failed - read its output"
    }
}
