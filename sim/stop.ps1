# Stops everything that start.ps1 started, and closes its windows. The desktop GCS and Mission Planner stay open.
Get-CimInstance Win32_Process -Filter "Name='python.exe'" | Where-Object CommandLine -Match '-m sim\.crew' | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
wsl.exe --cd (Split-Path $PSScriptRoot) -e bash sim/stop.sh
