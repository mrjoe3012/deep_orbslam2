#!/bin/bash
set -x
set -e

cd Examples/Stereo
./stereo_kitti \
    /orbslam2/Vocabulary/ORBvoc.txt \
    KITTI04-12.yaml \
    /kitti/sequences/07 \
    0

SCRIPT="python3 ../../scripts/eval_traj.py"
GTFILE="/kitti/poses/07.txt"
FILE1="CameraTrajectoryTUM.txt"
FILE2="/kitti/trajectories/07/CameraTrajectoryTUM.txt"
TOL="0.1"
$SCRIPT "$GTFILE" "$FILE1"
$SCRIPT "$GTFILE" "$FILE2"
# Run script on each file and extract numeric value
v1=$($SCRIPT "$GTFILE" "$FILE1" | grep -oE '[0-9]+(\.[0-9]+)?%' | tr -d '%')
v2=$($SCRIPT "$GTFILE" "$FILE2" | grep -oE '[0-9]+(\.[0-9]+)?%' | tr -d '%')

# Compute absolute difference and compare
awk -v v1="$v1" -v v2="$v2" -v tol="$TOL" '
BEGIN {
    diff = v1 - v2
    if (diff < 0) diff = -diff

    if (diff > tol) {
        printf "Error difference too high: |%.2f - %.2f| = %.2f%% (tolerance %.2f%%)\n",
               v1, v2, diff, tol
        exit 1
    }

    exit 0
}'
