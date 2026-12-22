#!/bin/bash
# One tab of a simulation window. Opened by start.ps1:  tab.sh NAME [DRONE] [hard]
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
python=~/nidar-sim/env/bin/python
start() {
  case "$1" in
    rotor) $python -m sim.rotor "$2" ;;
    arducopter) $python -m sim.arducopter "${@:2}" ;;
    telem2 | webcam | wifi | lora | battery) $python -m sim.layers "$1" --drone "$2" ;;
    laptop-wifi)
      windows=$(ip route | awk '/default/ {print $3; exit}')
      $python -m sim.layers wifi --laptop --gcs "$windows" --mission-planner "$windows" ;;
    laptop-lora) $python -m sim.layers lora --laptop ;;
    referee) $python -m sim.referee --gcs "http://$(ip route | awk '/default/ {print $3; exit}'):8000" ;;
    gazebo)
      $python -m sim.drones ${2:-} || return
      export GZ_SIM_RESOURCE_PATH=~/addc-sim/ardupilot_gazebo/models GZ_SIM_SYSTEM_PLUGIN_PATH=~/addc-sim/ardupilot_gazebo/build
      # The WSL D3D12 driver retains memory every frame, even with shadows off.
      GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=8 gz sim -s -r sim/world/flight.sdf ;;
    gazebo-window)  # drawn by the processor: drawn by the graphics card it fills the memory in minutes
      sleep 10
      GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=4 exec gz sim -g ;;
  esac
}
trap : INT
trap 'exit 0' TERM  # stop.ps1, and then the tab closes
while true; do
  start "$@"
  printf '\n%s stopped. Press Enter to start it again, or close this tab.\n' "$1"
  read -r || exit
done
