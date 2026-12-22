#!/bin/bash
# A whole mission without windows and without an operator, in WSL:  bash sim/headless.sh [hard]
# Logs in /tmp/nidar-run. Ends by itself when the mission is over. Takes as long as a real mission.
cd "$(dirname "$0")/.."
python=~/nidar-sim/env/bin/python
bash sim/stop.sh
mkdir -p /tmp/nidar-run sim/config_lan
for file in config/*.yaml; do sed -E 's/^( *wifi_ip:)[^#\r]*/\1 null /' "$file" > "sim/config_lan/$(basename "$file")"; done
$python -c "import pathlib,time; (pathlib.Path.home() / 'nidar-sim/epoch').write_text(str(time.time()-time.monotonic()))"
run() { bash sim/tab.sh "${@:2}" > "/tmp/nidar-run/$1.log" 2>&1 < /dev/null & }
run gazebo gazebo $1
$python -m sim.layers wifi --laptop > /tmp/nidar-run/wifi.log 2>&1 &
run lora laptop-lora
for n in 1 2 3; do
  for part in battery arducopter telem2 webcam wifi lora rotor; do
    if [ $part = arducopter ]; then run $part$n $part $n $1; else run $part$n $part $n; fi
  done
done
PYTHONPATH=sim/stub $python -m gcs.main --config sim/config_lan --lora socket://127.0.0.1:19100 \
  --model ~/nidar-sim/models/yolo26s-aerialperson.pt --folder ~/nidar-sim/gcs/$(date +%F_%H-%M-%S) > /tmp/nidar-run/gcs.log 2>&1 &
trap 'bash sim/stop.sh' EXIT
$python -u -m sim.referee --fly
