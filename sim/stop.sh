#!/bin/bash
# Tells every tab to end, then ends what runs in them. Also ends any other Gazebo in WSL.
pkill -f 'bash sim/tab.sh'
pkill -f 'nidar-sim/(env|bin)/'
pkill -f 'gz sim'
sleep 2
pkill -9 -f 'gz sim|nidar-sim/bin/'
exit 0
