# Opens the whole simulation: one window for each drone, one for the laptop, Gazebo and Mission Planner.
# Nothing takes off by itself. Start the mission in the desktop GCS.
#
#   sim\start.ps1                 everything
#   sim\start.ps1 -NoPlanner      without Mission Planner
#   sim\start.ps1 -NoWindow       without the Gazebo window. Closing that window does not stop the simulation
param([switch]$NoPlanner, [switch]$NoWindow)

$root = Split-Path $PSScriptRoot
$desktop = Join-Path $root 'desktop'
$electron = Join-Path $desktop 'node_modules\electron\dist\electron.exe'
if (-not (Test-Path -LiteralPath $electron)) { throw 'Run npm ci --prefix desktop first.' }
if (-not (Test-Path -LiteralPath "$root\.venv\Scripts\python.exe")) { throw 'Set up the Windows GCS virtual environment first.' }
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

foreach ($part in @('gazebo') + @(if (-not $NoWindow) { 'gazebo-window' })) {
    Start-Process -WindowStyle Hidden wsl.exe "--cd `"$root`" -e bash -c `"bash sim/tab.sh $part > /tmp/nidar-$part.log 2>&1 < /dev/null`""
}

Open-Window 'laptop' '#E8E8E8' @(
    @('Wi-Fi layer', 'laptop-wifi'), @('LoRa layer', 'laptop-lora'))
Start-Process -FilePath $electron -WorkingDirectory $desktop -ArgumentList '.', '"--profile=..\sim\desktop.json"'
foreach ($drone in @(@(1, '9-inch', '#35D7FF'), @(2, '7-inch', '#FF7BE5'), @(3, 'X8', '#FF9A2E'))) {
    $n, $name, $colour = $drone
    Open-Window "drone$n" $colour @(
        @("$name  Rotor $n + drone program", "rotor $n"), @("ArduCopter $n", "arducopter $n"), @('TELEM2 layer', "telem2 $n"),
        @('Webcam layer', "webcam $n"), @('Wi-Fi layer', "wifi $n"), @('LoRa layer', "lora $n"))
}

$planner = 'C:\Program Files (x86)\Mission Planner\MissionPlanner.exe'
if (-not $NoPlanner -and (Test-Path $planner) -and -not (Get-Process MissionPlanner -ErrorAction SilentlyContinue)) {
    Start-Process $planner
}
