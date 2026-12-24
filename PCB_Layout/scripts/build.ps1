# Builds the schematic, the board and the manufacturing files with KiCad 7. Any failure stops the run.
$ErrorActionPreference = 'Stop'
$KiCad = 'C:\Program Files\KiCad\7.0'
$Name = 'GarageDoorBoard'
$Scripts = Split-Path -Parent $MyInvocation.MyCommand.Path
$Out = Split-Path -Parent $Scripts
$Fab = "$Out\manufacturing"
$Py = "$KiCad\bin\python.exe"
$Cli = "$KiCad\bin\kicad-cli.exe"
$Work = "$Out\build"
New-Item -ItemType Directory -Force $Work | Out-Null
$Log = "$Work\build.log"
Set-Content $Log "Build started $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
function Run {
    param([string]$exe, [string[]]$list)
    $quoted = ($list | ForEach-Object { '"' + ($_ -replace '\\$', '\\') + '"' }) -join ' '
    $p = Start-Process -FilePath $exe -ArgumentList $quoted -NoNewWindow -Wait -PassThru -RedirectStandardOutput "$Work\out.tmp" -RedirectStandardError "$Work\err.tmp"
    Get-Content "$Work\out.tmp", "$Work\err.tmp" | Add-Content $Log
    Remove-Item "$Work\out.tmp", "$Work\err.tmp"
    if ($p.ExitCode -ne 0) { "FAILED (exit $($p.ExitCode)): $exe $quoted - see build.log"; exit 1 }
}
Set-Location $Scripts
$env:PYTHONDONTWRITEBYTECODE = '1'
Run $Py @('make_schematic.py', "$KiCad\share\kicad", $Out)
Run $Cli @('sch', 'export', 'netlist', '--format', 'kicadxml', '-o', "$Work\$Name.net.xml", "$Out\$Name.kicad_sch")
Run $Py @('check_netlist.py', "$Scripts\perfboard_layout.py", "$Work\$Name.net.xml")
Run $Py @('make_board.py', "$KiCad\share\kicad", $Out, "$Work\$Name.net.xml")
if (Test-Path $Fab) { Remove-Item -Recurse -Force $Fab }
New-Item -ItemType Directory $Fab | Out-Null
Run $Cli @('pcb', 'export', 'gerbers', '--layers', 'B.Cu,B.Mask,F.SilkS,Edge.Cuts', '--subtract-soldermask', '-o', "$Fab\", "$Out\$Name.kicad_pcb")
Run $Cli @('pcb', 'export', 'drill', '--format', 'excellon', '--excellon-separate-th', '--excellon-units', 'mm', '-o', "$Fab\", "$Out\$Name.kicad_pcb")
Run $Cli @('sch', 'export', 'svg', '-o', "$Out\preview", "$Out\$Name.kicad_sch")
Run $Cli @('pcb', 'export', 'svg', '--layers', 'B.Cu,B.Mask,Edge.Cuts', '--page-size-mode', '2', '--exclude-drawing-sheet', '-o', "$Out\preview\copper.svg", "$Out\$Name.kicad_pcb")
Run $Cli @('pcb', 'export', 'svg', '--layers', 'B.Cu,F.SilkS,Edge.Cuts', '--page-size-mode', '2', '--exclude-drawing-sheet', '-o', "$Out\preview\board.svg", "$Out\$Name.kicad_pcb")
$Version = ([regex]::Match((Get-Content -Raw "$Scripts\design.py"), 'VERSION = "([\d.]+)"').Groups[1].Value) -replace '\.', '_'
if (-not $Version) { "FAILED: no VERSION in design.py"; exit 1 }
$Zip = "$Out\${Name}_${Version}_manufacturing.zip"
if (Test-Path $Zip) { Remove-Item -Force $Zip }
Get-ChildItem "$Fab\*.gbrjob" | Remove-Item
Compress-Archive -Path "$Fab\*.gbl", "$Fab\*.gbs", "$Fab\*.gto", "$Fab\*.gm1", "$Fab\*.drl" -DestinationPath $Zip
Get-ChildItem -Recurse $Out -File | ForEach-Object { "$($_.FullName.Substring($Out.Length)) $($_.Length)" }
"BUILD DONE"
