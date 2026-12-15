#!/bin/bash
set -e
d=$(realpath "$(dirname "$0")")
export ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$d/$1/ros" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
out="$d/$1"
mkdir -p "$ROS_LOG_DIR"
shift
date -u -Iseconds > "$out/run.txt"
printf '%q ' "$@" >> "$out/run.txt"
printf '\n' >> "$out/run.txt"
rc=0
"$@" > "$out/console.txt" 2>&1 || rc=$?
date -u -Iseconds >> "$out/run.txt"
echo "exit=$rc" >> "$out/run.txt"
cat "$out/run.txt"
tail -15 "$out/console.txt"
exit "$rc"
