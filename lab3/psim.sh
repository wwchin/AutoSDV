#!/bin/bash
# Step 3: practise the lap in the planning simulator.
cd "$(git rev-parse --show-toplevel)"
# Extra launch arguments pass through, e.g. lab3/psim.sh enable_object_recognition:=true
# (dummy obstacles reach planning; lab3/add_obstacle.sh places one).
play_launch launch autosdv_lab3 lab3_planning_sim.launch.xml map_path:=$PWD/lab3/map "$@"
