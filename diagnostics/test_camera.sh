#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
    echo "Usage: bash test_camera.sh PATH_TO_CAMERA_CAPTURE_TEST" >&2
    exit 2
fi

script_dir="$(cd "$(dirname "$0")" && pwd)"
session="$(mktemp -d)"
echo "Capturing three frames to $session/frames"
"$1" "$session/frames" 3
python3 "$script_dir/replay.py" "$session/frames"
shopt -s nullglob
frames=("$session/frames"/frame_*.ppm)
[[ ${#frames[@]} -eq 3 ]]
echo "PASS: all three captured frames decoded"

