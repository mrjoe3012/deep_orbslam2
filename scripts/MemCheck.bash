#!/bin/bash

VALGRIND_LOG="valgrind.log"

valgrind \
  --tool=memcheck \
  --leak-check=full \
  --show-leak-kinds=all \
  --track-origins=yes \
  --num-callers=30 \
  --error-limit=no \
  --gen-suppressions=all \
  --show-below-main=yes \
  --log-file="$VALGRIND_LOG" \
  ./Examples/Stereo/stereo_kitti \
    Vocabulary/ORBvoc.txt \
    Examples/Stereo/KITTI04-12.yaml \
    /kitti/sequences/07 \
    0

echo "Valgrind output written to $VALGRIND_LOG"
