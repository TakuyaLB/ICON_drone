#!/usr/bin/env bash
# Bounded simulated takeoff, INDI hover with position-commanded arm motion, and landing.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python_bin="${ICON_CONTROL_PYTHON:-/usr/bin/python3}"
"$script_dir/run.sh" --model cad --cad-arm-demo --duration 70 &
sim_pid=$!
cleanup() {
    if kill -0 "$sim_pid" 2>/dev/null; then
        kill "$sim_pid" 2>/dev/null || true
        wait "$sim_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM
"$python_bin" "$script_dir/indi_mavlink.py" --height 3 --duration 15
wait "$sim_pid"
trap - EXIT INT TERM
