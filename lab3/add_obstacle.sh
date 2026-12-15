#!/bin/bash
# Final project, Segment 3: put a static UNKNOWN obstacle (a box) into a running planning
# simulator, the kind of object the car's LiDAR clustering reports.
#
#     lab3/psim.sh enable_object_recognition:=true     # terminal 1: the simulator
#     lab3/add_obstacle.sh                             # terminal 2: the default box
#     lab3/add_obstacle.sh -21.8 8.0                   # a box at map x, y
#     lab3/add_obstacle.sh -21.8 8.0 90 0.3 0.3 0.4    # ... yaw (deg), length, width, height (m)
#     lab3/add_obstacle.sh clear                       # remove every dummy object
#
# The default is the middle of the Segment 3 corridor's wide section (lanelet 456,
# y 11.9 .. 17.6, 2.1 - 2.3 m wide against 1.3 - 1.4 m before and after it), on its
# centreline, 0.3 x 0.3 x 0.4 m. RViz's Publish Point tool and
# `ros2 topic echo /clicked_point` give the x, y of any other spot.
#
# Two things this script takes care of, both found the hard way:
# - The stamp must be the simulator's current time (/clock). A zero stamp is accepted on
#   the topic and the object never appears.
# - The simulator must run with enable_object_recognition:=true. Without it the box shows
#   up only in the obstacle point cloud and /perception/object_recognition/objects stays
#   empty, so static_obstacle_avoidance never sees it. The script checks and says so.
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"

# The environment psim.sh runs in (direnv's .envrc), for a terminal without direnv.
if ! command -v ros2 >/dev/null; then
    source scripts/env.sh >/dev/null
fi
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
if [ "$RMW_IMPLEMENTATION" = rmw_cyclonedds_cpp ] && [ -z "${CYCLONEDDS_URI:-}" ]; then
    export CYCLONEDDS_URI="file://$PWD/cyclonedds.xml"
fi

topic=/simulation/dummy_perception_publisher/object_info
type=tier4_simulation_msgs/msg/DummyObject

publish() {  # one message, after the dummy perception publisher has matched
    timeout 20 ros2 topic pub -t 1 -w 1 --keep-alive 1 "$topic" "$type" "$1" >/dev/null ||
        { echo "no subscriber on $topic: is psim running?" >&2; exit 1; }
}

if [ "${1:-}" = clear ]; then
    publish "{header: {frame_id: map}, action: 3}"
    echo "removed every dummy object"
    exit 0
fi

x=${1:--21.27}
y=${2:-14.72}
yaw_deg=${3:-90}
length=${4:-0.3}
width=${5:-0.3}
height=${6:-0.4}

read -r qz qw < <(python3 -c "import math; h=math.radians($yaw_deg)/2; print(math.sin(h), math.cos(h))")
uuid=$(od -An -N16 -tu1 /dev/urandom | xargs | tr ' ' ',')

clock=$(timeout 5 ros2 topic echo --once /clock --field clock 2>/dev/null | head -2) ||
    { echo "no /clock: is psim running?" >&2; exit 1; }
sec=$(awk '/sec:/ && !/nanosec/ {print $2}' <<<"$clock")
nsec=$(awk '/nanosec:/ {print $2}' <<<"$clock")

publish "{header: {stamp: {sec: $sec, nanosec: $nsec}, frame_id: map},
  id: {uuid: [$uuid]},
  initial_state: {pose_covariance: {pose: {
    position: {x: $x, y: $y, z: 0.0}, orientation: {z: $qz, w: $qw}}}},
  classification: {label: 0, probability: 1.0},
  shape: {type: 0, dimensions: {x: $length, y: $width, z: $height}},
  max_velocity: 0.0, min_velocity: 0.0, action: 0}"
echo "UNKNOWN box ${length} x ${width} x ${height} m at map ($x, $y), yaw ${yaw_deg} deg"

# Did it reach planning? The tracker needs a few frames before it reports the object.
sleep 2
if timeout 5 ros2 topic info -v /perception/object_recognition/objects 2>/dev/null |
        grep -q empty_objects_publisher; then
    echo "WARNING: psim runs without object recognition, so planning will not see the box." >&2
    echo "         Restart it with: lab3/psim.sh enable_object_recognition:=true" >&2
    exit 1
fi
n=$(timeout 5 ros2 topic echo --once /perception/object_recognition/objects 2>/dev/null |
    grep -c "label: 0" || true)
echo "objects planning sees now: $n UNKNOWN"
