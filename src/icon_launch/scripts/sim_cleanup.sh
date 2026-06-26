#!/usr/bin/env bash
# sim_cleanup.sh — reset the machine after a Crazyflie sim (sim_crazyflie / CrazySim).
#
# ── HOW TO USE ────────────────────────────────────────────────────────────────
#   Run from the ICON workspace root (no build/sourcing needed):
#       bash src/icon_launch/scripts/sim_cleanup.sh
#   …or chain it right before a launch to guarantee a clean start:
#       bash src/icon_launch/scripts/sim_cleanup.sh && \
#           ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=sim_crazyflie
#
# ── WHEN TO RUN IT ────────────────────────────────────────────────────────────
#   • After every sim_crazyflie test — leftover nodes leak FastDDS shared memory,
#     which eventually breaks EVERY ROS sim on the machine (including x500).
#   • Before relaunching if a sim misbehaves: cflib "scans but hangs on connect",
#     gz "Bind socket CfFirm failed", or RViz/nodes from a previous run still around.
#     A stale session is the #1 cause of a sim that won't start.
#
#   ⚠️  ONE SAFETY RULE: do NOT run it while an x500 (PX4) sim is up — it kills nodes
#       (controller_manager, traj_server, …) the x500 sim also uses. The shared-memory
#       cleanup at the end is x500-safe regardless (removes only ORPHANED segments).
# ──────────────────────────────────────────────────────────────────────────────
#
# WHAT IT KILLS: gz ('ruby'/'gz sim'), cf2 firmware, crazyflie_server, the cflib_*
# adapters, and the ICON nodes the crazyflie launch starts; then it clears orphaned
# /dev/shm FastDDS segments. (pkill -f is safe here — a script's cmdline is its PATH,
# not the search patterns, so it can't self-match the way interactive use can.)
set -u

echo "[sim_cleanup] killing CrazySim / sim_crazyflie processes..."
# CrazySim-specific (always safe — never part of an x500 sim):
pkill -x cf2  2>/dev/null && echo "  killed cf2 (firmware)"
pkill -x ruby 2>/dev/null && echo "  killed ruby (gz launcher)"
# the gz server/gui run as 'gz sim ...' (process name is not 'ruby') — match the cmdline.
# Safe inside a script: pkill excludes its own PID, and this script's cmdline is the
# script PATH, not the pattern, so it can't self-match (the trap that bites interactive use).
# gz IGNORES SIGTERM — must SIGKILL it or it survives the cleanup and holds the UDP ports.
pkill -9 -f "gz sim"  2>/dev/null && echo "  killed gz sim (gazebo, SIGKILL)"
# crazyswarm2 + our adapters (names unique to the CF stack):
for p in crazyflie_server cf_command_node cf_odom_node; do
  pkill -f "$p" 2>/dev/null && echo "  killed $p"
done
# ICON nodes started by the crazyflie launch (SHARED names — x500 must be down):
# (rviz2/waypoint_generator/static_transform_publisher leaked badly until added here —
#  they don't match any pattern above and survived earlier cleanups, holding /dev/shm.)
for p in bringup.launch sim_crazyflie.launch navigation_algorithms.launch controller_manager \
         traj_server parameter_bridge multiranger_scan_to_cloud exploration_node \
         max_thrust_calibrator rviz2 waypoint_generator static_transform_publisher; do
  pkill -f "$p" 2>/dev/null && echo "  killed $p"
done
# Stuck CLI clients (e.g. a hung `ros2 service call /crazyflie_0/icon_takeoff`) also
# hold /dev/shm — match the sim's namespace (safe inside this script, no self-match).
pkill -f "service call /crazyflie_0" 2>/dev/null && echo "  killed stuck crazyflie_0 service call"

sleep 1  # let the dying processes release their /dev/shm segments

# SIGKILL escalation: anything that ignored SIGTERM above (gz is the usual culprit).
for p in "gz sim" cf2 ruby crazyflie_server cf_command_node cf_odom_node \
         controller_manager traj_server parameter_bridge multiranger_scan_to_cloud \
         exploration_node rviz2 waypoint_generator static_transform_publisher; do
  pkill -9 -f "$p" 2>/dev/null && echo "  SIGKILL leftover: $p"
done
sleep 1

echo "[sim_cleanup] clearing ORPHANED FastDDS shared memory (live segments preserved)..."
removed=0
for f in /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*; do
  [ -e "$f" ] || continue
  if fuser -s "$f" 2>/dev/null; then
    :  # still held by a LIVE process (e.g. a running x500) — leave it alone
  else
    rm -f "$f" && removed=$((removed + 1))
  fi
done
remain=$(ls /dev/shm/fastrtps_* 2>/dev/null | wc -l)
echo "[sim_cleanup] removed $removed orphan shm file(s); $remain remain (still live)."

# Prune EMPTY per-process ROS logs — 0-byte *_<pid>_<ts>.log files left behind by transient
# `ros2` CLI commands (service call / topic echo / …). Resolve the log dir the SAME way ROS does
# (ROS_LOG_DIR > $ROS_HOME/log > ~/.ros/log) so this works wherever logs are configured; the
# [ -d ] guard makes it a no-op (no error) if that dir doesn't exist on this machine.
log_dir="${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}"
if [ -d "$log_dir" ]; then
  pruned=$(find "$log_dir" -maxdepth 1 -type f -name '*.log' -size 0 -print -delete 2>/dev/null | wc -l)
  echo "[sim_cleanup] pruned $pruned empty log file(s) from $log_dir"
fi

echo "[sim_cleanup] done."
