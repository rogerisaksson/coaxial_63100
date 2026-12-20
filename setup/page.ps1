# page.ps1 - the terminal's install page before there is a python to draw it: its box, then the panel that says how far
# the python of its own is, both still pictures of host/tools/setup/front.py's in the terminal's middle. A spinner and a
# bar are all that moves; host/tools/setup/page.py draws its first frame over the panel. setup/page.sh is Linux' and macOS'.

$Esc = [string][char]27
$Spins = 0x0B, 0x19, 0x39, 0x38, 0x3C, 0x34, 0x26, 0x27, 0x07, 0x0F
$script:Turn = 0

function Show-Picture {
    <#
  A picture in the terminal's middle: its first line its cells, then where its words and its bar stand.
#>
    param([string]$Name)
    $lines = [IO.File]::ReadAllLines((Join-Path $Root "setup\$Name"), [Text.Encoding]::UTF8)
    $wide, $tall, $word, $bar, $x, $cells = [int[]]($lines[0] -split ' ')
    $top = 1 + [Math]::Max(0, [Math]::Floor(([Console]::WindowHeight - 1 - $tall) / 2))
    $side = 1 + [Math]::Max(0, [Math]::Floor(([Console]::WindowWidth - $wide) / 2))
    $script:Place = @{ Word = $top + $word; Bar = $top + $bar; X = $side + $x; Cells = $cells }
    $drawn = "$Esc[2J"
    for ($k = 1; $k -lt $lines.Count; $k++) { $drawn += "$Esc[$($top + $k - 1);${side}H" + $lines[$k] }
    [Console]::Write($drawn)
}

function Write-Word {
    param([string]$Mark, [string]$Tint, [string]$Text, [string]$TextTint)
    [Console]::Write("$Esc[$($Place.Word);$($Place.X)H$Esc[${Tint}m$Mark $Esc[${TextTint}m$($Text.PadRight(46))$Esc[0m")
}

function Test-Left {
    <#
  Whether Q was pressed since the last look.
#>
    while ([Console]::KeyAvailable) {
        if ([Console]::ReadKey($true).Key -in 'Q', 'Escape') { return $true }
    }
    return $false
}

function Show-Fetch {
    <#
  The panel as it stands: the spinner and the bar by the bytes that are here. $false where Q was pressed.
#>
    param([long]$Here, [long]$Whole)
    $script:Turn = ($script:Turn + 1) % $Spins.Count
    $word = $(if ($Here -lt $Whole) { "FETCHING PYTHON $((Get-PythonGate)[-1])" } else { 'CHECKING AND UNPACKING IT' })
    Write-Word ([string][char](0x2800 + $Spins[$script:Turn])) '1;38;5;51' $word '1;38;5;44'
    $lit = [string][char]0x28FF * [Math]::Floor($Place.Cells * $Here / $Whole)
    $said = [string]::Format([Globalization.CultureInfo]::InvariantCulture, '{0,3}%  {1:0.0} OF {2:0.0} MB',
                             [Math]::Floor(100 * $Here / $Whole), $Here / 1e6, $Whole / 1e6)
    [Console]::Write("$Esc[$($Place.Bar);$($Place.X)H$Esc[38;5;214m$lit" +
                     "$Esc[$($Place.Bar);$($Place.X + $Place.Cells + 1)H$Esc[38;5;66m$said$Esc[0m")
    return (-not (Test-Left))
}

function Watch-Fetch {
    <#
  The page's python fetched under its panel, again at Enter where it failed: whether it is there.
#>
    while ($true) {
        Show-Picture 'fetch.ans'
        $why = Invoke-Fetch { param($Here, $Whole) Show-Fetch $Here $Whole }
        if ($null -eq $why) { return $false }
        if ($why -eq '') { return $true }
        Write-Word ([string][char]0x2717) '1;38;5;196' $why '38;5;214'
        [Console]::Write("$Esc[$($Place.Bar);$($Place.X)H$Esc[38;5;66m$('ENTER: AGAIN  |  Q: EXIT'.PadRight(50))$Esc[0m")
        do { $key = [Console]::ReadKey($true).Key } until ($key -in 'Enter', 'Q', 'Escape')
        if ($key -ne 'Enter') { return $false }
    }
}

function Open-Page {
    <#
  The install page, on the python found; where none is, its box shown still, and its own python fetched after the yes.
#>
    $words = @()
    $python = Find-Python
    if ($null -eq $python) { $python = Get-Runner }
    if ($null -eq $python) {
        if ([Console]::IsInputRedirected -or [Console]::IsOutputRedirected) {
            Write-Host 'nothing laid here yet: run .\setup.ps1'
            exit 1
        }
        $there = $false
        [Console]::Write("$Esc[?1049h$Esc[?25l")
        try {
            Show-Picture 'front.ans'
            do { $key = [Console]::ReadKey($true).Key } until ($key -in 'I', 'Enter', 'Q', 'Escape')
            $there = ($key -in 'I', 'Enter') -and (Watch-Fetch)
        } finally {
            if (-not $there) { [Console]::Write("$Esc[?25h$Esc[?1049l") }
        }
        if (-not $there) { exit 1 }
        $python = (Get-OwnPython).Exe
        $words = @('--go')
    }
    # Not read by this script: the page asks the console itself, and a stream taken here is none.
    & $python -X utf8 (Join-Path $Host_ 'tools\setup\page.py') @words
    exit $LASTEXITCODE
}
