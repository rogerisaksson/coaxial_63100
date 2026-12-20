# python.ps1 - the python setup fetches where a machine has none CI runs: the Windows row of setup/python.txt, some
# 13 MB, kept in .cache\setup in the checkout - nothing installed, nothing on PATH. The install page is drawn by it and
# setup's tasks are run by it while the machine's own is laid among them, which the packages go into.

function Get-OwnPython {
    <#
  Windows' row: its bytes, its sum, where it is, the folder it is kept in and its python.exe there.
#>
    $row = @(Get-Content (Join-Path $Root 'setup\python.txt') | Where-Object { $_ -like 'Windows *' })[0] -split ' '
    $folder = Join-Path $Root ('.cache\setup\python-' + $row[3].Substring(0, 12))
    return @{ Bytes = [long]$row[2]; Digest = $row[3]; Url = $row[4]; Folder = $folder; Exe = (Join-Path $folder 'python.exe') }
}

# Fetched and unpacked beside its place, held to its sum, then put there whole. Told in $Told as it goes: the bytes
# that are here, and why it ends where it does, nothing where it is laid. Run in a runspace of its own (Invoke-Fetch).
$Fetch = {
    param($Own, $Part, $Told)
    $ErrorActionPreference = 'Stop'
    $ProgressPreference = 'SilentlyContinue'
    $archive, $fresh = (Join-Path $Part 'archive.zip'), (Join-Path $Part 'python')
    Remove-Item $Part, $Own.Folder -Recurse -Force -ErrorAction SilentlyContinue
    New-Item $Part -ItemType Directory -Force | Out-Null
    $Told.Why = "NO ANSWER FROM $(([uri]$Own.Url).Host): IS THERE A NETWORK?"
    $asked = [Net.WebRequest]::Create($Own.Url)
    $asked.Timeout = $asked.ReadWriteTimeout = 15000    # ms: what does not answer by then does not
    $source = $asked.GetResponse().GetResponseStream()
    $kept = [IO.File]::Create($archive)
    try {
        $chunk = New-Object byte[] 131072
        while (($n = $source.Read($chunk, 0, $chunk.Length)) -gt 0) {
            $kept.Write($chunk, 0, $n)
            $Told.Here += $n
        }
    } finally {
        $kept.Close()
        $source.Close()
    }
    $Told.Why = 'NOT THE BYTES ITS SUM SAYS: FETCHED WRONG'
    if ((Get-FileHash $archive -Algorithm SHA256).Hash -ne $Own.Digest) { return }
    $Told.Why = 'IT DOES NOT UNPACK: IS THE DISK FULL?'
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [IO.Compression.ZipFile]::ExtractToDirectory($archive, $fresh)
    for ($n = 0; Test-Path $fresh; $n++) {              # held a moment by what looks through new files
        try { Move-Item $fresh $Own.Folder } catch { if ($n -ge 20) { throw }; Start-Sleep -Milliseconds 250 }
    }
    $Told.Why = 'IT DOES NOT RUN HERE: LAY ONE FROM python.org'
    & $Own.Exe -c 'import ctypes, ssl, subprocess'
    if ($LASTEXITCODE -eq 0) { $Told.Why = '' }
}

function Invoke-Fetch {
    <#
  That python fetched: '' where it is laid, else why not. $Each is run some ten times a second on the bytes that are
        here and all of them; where it says $false the fetch is stopped, and $null said.
#>
    param([scriptblock]$Each = { $true })

    $own = Get-OwnPython
    $part = "$($own.Folder).part"
    $told = [hashtable]::Synchronized(@{ Here = [long]0; Why = 'NOT BEGUN' })
    $work = [PowerShell]::Create().AddScript($Fetch).AddArgument($own).AddArgument($part).AddArgument($told)
    $going = $work.BeginInvoke()
    try {
        while (-not $going.IsCompleted) {
            if (-not (& $Each $told.Here $own.Bytes)) { return $null }
            Start-Sleep -Milliseconds 80
        }
        return $told.Why
    } finally {
        $work.Stop()
        $work.Dispose()
        Remove-Item $part -Recurse -Force -ErrorAction SilentlyContinue
        if ($told.Why) { Remove-Item $own.Folder -Recurse -Force -ErrorAction SilentlyContinue }
    }
}
