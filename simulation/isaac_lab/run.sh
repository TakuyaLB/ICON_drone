#!/usr/bin/env bash
# Execute the ICON Lab scripts with the locally prepared, tested dependencies.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
lab="${ISAACLAB_PATH:-$HOME/IsaacLab}"
deps="$root/build/isaac_lab_deps"
if [[ ! -d "$deps/core" || ! -d "$deps/tensordict" ]]; then
    echo "Missing locally prepared Lab dependencies in $deps; see docs/isaac_lab_icon.md." >&2
    exit 1
fi
export PYTHONPATH="$deps/tensordict:$deps/core:$lab/source/isaaclab:$lab/source/isaaclab_assets:$lab/source/isaaclab_tasks:$lab/source/isaaclab_rl${PYTHONPATH:+:$PYTHONPATH}"
unset CONDA_PREFIX
script="${1:?Specify smoke.py or train.py}"
shift
exec "$lab/isaaclab.sh" -p "$root/simulation/isaac_lab/$script" "$@"
