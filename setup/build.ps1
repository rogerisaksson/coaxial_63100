# build.ps1 - with -Tests, the offline gate. The cores, the images and the papers are tools/setup/shared.py's.

function Test-Gate {
    Write-Head 'tests'
    Push-Location $Host_
    try {
        $output = @(& $script:Python -X utf8 'tools\dev\run_tests.py' --offline 2>&1)
    } finally {
        Pop-Location
    }
    $line = "$($output | Where-Object { "$_" -match '^Total:' } | Select-Object -Last 1)"
    if ($LASTEXITCODE -eq 0) {
        Write-Item 'offline gate' 'ok' $line
    } else {
        Write-Item 'offline gate' 'failed' $line
        Add-Todo 'python tools/dev/run_tests.py --offline (from host/) - read its output'
    }
}
