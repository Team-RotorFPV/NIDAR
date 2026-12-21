# Stops everything that start.ps1 started, and closes its windows. The desktop GCS and Mission Planner stay open.
wsl.exe --cd (Split-Path $PSScriptRoot) -e bash sim/stop.sh
