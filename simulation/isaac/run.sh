#!/usr/bin/env bash
# Run with Isaac's Python; ROS nodes run separately in the ICON ROS environment.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
isaac_root="${ISAAC_SIM_PATH:-$HOME/isaacsim}"
pegasus_root="${PEGASUS_PATH:-$HOME/PegasusSimulator}"
px4_root="${PX4_DIR:-$HOME/PX4-Autopilot}"
if [[ ! -x "$isaac_root/python.sh" ]]; then
    echo "Isaac Python not found: $isaac_root/python.sh. Set ISAAC_SIM_PATH." >&2
    exit 1
fi
# Isaac 5.1 bundles Python 3.11 ROS libraries. ICON's Humble nodes can use
# their normal system Python in another terminal; do not import those here.
# Pegasus imports its ROS backend while loading the extension, enabling the
# bridge even without --ros2. Prepare its native libraries before Kit starts;
# --ros2 still controls whether ICON publishes sensor and odometry topics.
export ROS_DISTRO="${ROS_DISTRO:-humble}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
ros_lib="$isaac_root/exts/isaacsim.ros2.bridge/$ROS_DISTRO/lib"
if [[ ! -d "$ros_lib" ]]; then
    echo "Isaac ROS libraries not found: $ros_lib" >&2
    exit 1
fi
export LD_LIBRARY_PATH="$ros_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$isaac_root/python.sh" "$script_dir/run.py" \
    --pegasus-dir "$pegasus_root" --px4-dir "$px4_root" "$@"
