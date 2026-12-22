# Opens the whole simulation: one window for each drone, one for the laptop, Gazebo and Mission Planner.
# Nothing takes off by itself. Start the mission in the desktop GCS.
#
#   sim\start.ps1                 everything
#   sim\start.ps1 -NoPlanner      without Mission Planner
#   sim\start.ps1 -NoWindow       without the Gazebo window. Closing that window does not stop the simulation
#   sim\start.ps1 -Hard           the limit test: storm village, wind, GPS errors, broken links, and a score at the end
param([switch]$NoPlanner, [switch]$NoWindow, [switch]$Hard)

$root = Split-Path $PSScriptRoot
$desktop = Join-Path $root 'desktop'
$electron = Join-Path $desktop 'node_modules\electron\dist\electron.exe'
if (-not (Test-Path -LiteralPath $electron)) { throw 'Run npm ci --prefix desktop first.' }
if (-not (Test-Path -LiteralPath "$root\.venv\Scripts\python.exe")) { throw 'Set up the Windows GCS virtual environment first.' }

# Generate sim\config_lan from config\ so simulator settings never drift.
$configDir = Join-Path $root 'config'
$lanConfigDir = Join-Path $PSScriptRoot 'config_lan'
$utf8NoBom = New-Object System.Text.UTF8Encoding($false, $true)
$wifiIpPattern = '(?m)^([ \t]*wifi_ip:)[ \t]*[^#\r\n]*?([ \t]*(?:#[^\r\n]*)?)(?=\r?$)'
$yamlFiles = @(Get-ChildItem -LiteralPath $configDir -Filter '*.yaml' -File -ErrorAction Stop)
if ($yamlFiles.Count -eq 0) { throw "No YAML files found in $configDir." }
$rendered = foreach ($file in $yamlFiles) {
    $text = [System.IO.File]::ReadAllText($file.FullName, $utf8NoBom)
    if ($file.Name -like 'drone_*.yaml' -and -not [regex]::IsMatch($text, $wifiIpPattern)) {
        throw "Missing wifi_ip line in $($file.FullName)."
    }
    [pscustomobject]@{
        Name = $file.Name
        Text = [regex]::Replace($text, $wifiIpPattern, '${1} null${2}')
    }
}
New-Item -ItemType Directory -Path $lanConfigDir -Force | Out-Null
Get-ChildItem -LiteralPath $lanConfigDir -Filter '*.yaml' -File | Remove-Item -Force
foreach ($item in $rendered) {
    [System.IO.File]::WriteAllText((Join-Path $lanConfigDir $item.Name), $item.Text, $utf8NoBom)
}

$run = Get-Date -Format HHmmss  # new windows every time, so tabs of an earlier start never mix in

function Open-Window($name, $colour, $tabs) {
    $parts = foreach ($tab in $tabs) {
        "new-tab --title `"$($tab[0])`" --suppressApplicationTitle --tabColor $colour wsl.exe --cd `"$root`" -e bash sim/tab.sh $($tab[1])"
    }
    Start-Process wt.exe "-w nidar-$name-$run $($parts -join ' ; ')"
    Start-Sleep 2  # two windows at the same time get mixed up
    Start-Process wt.exe "-w nidar-$name-$run focus-tab -t 0"
}

& "$PSScriptRoot\stop.ps1"  # nothing may run twice
wsl.exe -e python3 -c "import pathlib,time; (pathlib.Path.home() / 'nidar-sim/epoch').write_text(str(time.time()-time.monotonic()))"
if ($LASTEXITCODE) { throw 'Could not initialise the simulation clock' }

$mode = if ($Hard) { ' hard' } else { '' }
if ($Hard -and -not (Test-Path -LiteralPath "$PSScriptRoot\world\hard_truth.json")) {
    Push-Location $root
    & "$root\.venv\Scripts\python.exe" -m sim.world.hard
    $failed = $LASTEXITCODE
    Pop-Location
    if ($failed) { throw 'Could not build the hard world' }
}
foreach ($part in @("gazebo$mode") + @(if (-not $NoWindow) { 'gazebo-window' })) {
    Start-Process -WindowStyle Hidden wsl.exe "--cd `"$root`" -e bash -c `"bash sim/tab.sh $part > /tmp/nidar-$($part.Split(' ')[0]).log 2>&1 < /dev/null`""
}

Open-Window 'laptop' '#E8E8E8' (@(
    @('Wi-Fi layer', 'laptop-wifi'), @('LoRa layer', 'laptop-lora')) + @(if ($Hard) { , @('Referee', 'referee') }))
Start-Process -WindowStyle Hidden "$root\.venv\Scripts\python.exe" '-m sim.crew' -WorkingDirectory $root
Start-Process -FilePath $electron -WorkingDirectory $desktop -ArgumentList '.', '"--profile=..\sim\desktop.json"'
foreach ($drone in @(@(1, '9-inch', '#35D7FF'), @(2, '7-inch', '#FF7BE5'), @(3, 'X8', '#FF9A2E'))) {
    $n, $name, $colour = $drone
    Open-Window "drone$n" $colour @(
        @("$name  Rotor $n + drone program", "rotor $n"), @("ArduCopter $n", "arducopter $n$mode"), @('TELEM2 layer', "telem2 $n"),
        @('Webcam layer', "webcam $n"), @('Wi-Fi layer', "wifi $n"), @('LoRa layer', "lora $n"), @('Battery layer', "battery $n"))
}

$planner = 'C:\Program Files (x86)\Mission Planner\MissionPlanner.exe'
if (-not $NoPlanner -and (Test-Path $planner) -and -not (Get-Process MissionPlanner -ErrorAction SilentlyContinue)) {
    Start-Process $planner
}
