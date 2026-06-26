# ICON — deferred work / TODO

Running list of planned refactors and features intentionally deferred (to keep diffs
small and testable). Each item notes scope and any linked design note.

---

## 1. Config file organization

- **Decide single-file vs core+overlay for drone YAMLs.** Today each drone is one file
  (`crazyflie.yaml`, `x500_depth.yaml`) that holds sim + hardware params, with the
  `hw_` prefix selecting hardware overrides (e.g. `hw_odometry_topic`). Works fine; the
  convention is documented in the header of `crazyflie.yaml`.
  - Option (later): split into `core` + per-mode overlays
    (`<drone>.gz_sim.yaml`, `<drone>.hardware_crazyflie.yaml`, …) and drop the `hw_`
    prefix (the overlay's plain key wins). Launch would merge
    `shared_params ← core ← <drone>.<mode>.yaml`. Pros: no prefix magic, one purpose
    per file, scales as sim/hardware diverge. Cons: more files, two files to read a
    mode's effective config.
- **`crazyflie_hw_crazyswarm2.yaml` stays separate.** Consumed by the external
  `crazyflie_server` (different node + nested schema, merged with crazyswarm2's own
  `server.yaml`). Folding it into `crazyflie.yaml` is possible but adds coupling
  (section extraction + filtering from ICON nodes) for little gain. Revisit only if
  the config refactor above makes it natural.

---

## 2. Odom frame synchronization

Refactor to normalize every odom source in its own adapter node (own branch).

### The contract controller_manager expects

`topic_manager::getOdom()` returns a 9-D state, `head<9>()` of the 12-D vector built by
`convertToState`:

| idx | meaning | frame |
|-----|---------|-------|
| 0–2 | position | world ENU |
| 3–5 | linear velocity | world ENU |
| 6–8 | orientation as roll, pitch, yaw (Euler, rad) | — |
| 9–11 | body-frame angular velocity = gyro rates (p,q,r) | **dropped** by `head<9>()` |

So the controller uses **position + linear velocity + orientation**, all in **world ENU**
(NOT PX4/NED). Angular velocity is computed but unused — which is why the differing body
conventions (PX4 FRD vs ROS/Gazebo FLU) don't matter today.

### How each source is handled (current state)

| Source | Where framed | Velocity correct? |
|--------|--------------|-------------------|
| PX4 / sim EKF2 | `px4_odom_node` does NED→ENU; velocity is world | ✅ (`px4OdomCallback`, no rotation) |
| Gazebo ground truth | **inside `topic_manager::gazeboOdomCallback`** (body-FLU→world rotation) | ✅ but "hidden" in shared code |
| Real Crazyflie | `cflib_odom_node` — **TEMP FIX applied**: now rotates body→world | ✅ (was ❌: body velocity read as world) |

Crazyflie velocity is body-frame — confirmed from firmware:
`crazyflie-firmware/.../kalman_core/kalman_core.h:74-75` ("PX,PY,PZ: velocity in its body
frame"), logged raw as `kalman.statePX` (`estimator_kalman.c:434`). crazyswarm2 copies these
into `twist.linear` (child_frame_id = drone). The `/<cf>/odom` and `/<cf>/scan` topics come
from the EXTERNAL crazyswarm2 `crazyflie_server`, not ICON.

### Goal

One documented **odom contract**, enforced in a per-source **adapter node** (in
`flight_controller/`), so `topic_manager`/`controller_manager` consume blindly with **no frame
math in shared code**, and each source has a **distinct, self-describing topic name**.

### Steps (branch)

1. **New `gazebo_odom_node`** in `flight_controller`: subscribe raw Gazebo odom, rotate
   body-FLU `twist.linear` → world (move the math OUT of `gazeboOdomCallback`), republish on a
   distinct topic, e.g. `/odom_gazebo`.
2. **Rename CF hardware odom** `/odom` → `/odom_hardware_crazyflie`. Requires `topic_manager`
   to stop hardcoding `/odom` (make the subscribed topic a parameter) and the launch to wire it.
3. **Simplify `topic_manager`**: collapse the two odom callbacks into one identical
   "trust-the-contract" handler (no rotation), and document the contract at the top of the file.
4. **Preserve the dual-source switch** `controller_use_gazebo_odom` (Gazebo ground truth vs
   EKF2) — keep two subscriptions, both contract-compliant; only the source differs.
5. **Angular velocity**: keep passing body gyro rates through (document as unused), OR if a
   future controller needs it, normalize it to one body convention in the adapters too.

### Caveats / regression test

- Sim currently works *because of* the rotation inside `gazeboOdomCallback`. Moving it must be
  exact — regression-test sim **before/after**: hover, plus a **yaw-in-place** (the case that
  exposes body-vs-world velocity errors).
- The CF temp fix already lives in `cflib_odom_node` and becomes the CF adapter — not throwaway.
- Pairs naturally with the parked **fly-home / landing** feature (same branch-worthy scope).

### Status

- [x] Temp fix: `cflib_odom_node` rotates CF velocity body→world (on main).
- [x] Frame/angular-velocity comments added to `topic_manager.cpp` + `controller_manager_types.h`.
- [ ] Steps 1–5 above (separate branch).

---

## 3. Fly-home / landing feature (parked)

- Controller-owned descent + ROS services: `~/fly_home` (planner flies to a YAML
  `home_pos_and_yaw`, then controlled descent), `~/land` (descend in place),
  `~/emergency_stop` (motor cut). Reuses the existing planner for the horizontal leg.
  To be built on its own branch.

---

## 4. traj_server clock cleanup (colleague's code)

- Crash fixed on main (clock-type init). Deeper issue remains: traj_server uses
  freestanding `rclcpp::Clock(RCL_ROS_TIME)` (returns wall time, ignores
  `use_sim_time`) instead of `node->now()`. Flag to colleague.

---

## 5. Crazyflie sim uses PX4, not cflib_interface (sim-to-real gap)

- `gz_sim` mode runs `px4_interface` (`px4_command_node` + `px4_odom_node`) for ALL
  drones — the Crazyflie in sim is a Gazebo model driven by PX4 SITL, same stack as
  the x500. `cflib_interface` (`cflib_command_node` + `cflib_odom_node`) runs ONLY in
  `hardware_crazyflie` mode. So the real CF command/odom path (cmd_vel_legacy body
  rates, thrust→PWM, odom frame handling, the icon_takeoff gate) is **never exercised
  in simulation** — it can only be validated on hardware.
- Consider: a Crazyflie SITL/sim path that goes through `cflib_interface` (e.g. the
  crazyflie-firmware SITL + crazyswarm2 sim backend) so the hardware code path is
  testable without flying. Until then, treat cflib changes as hardware-only and test
  props-off/tethered.

---

## 6. VERIFY Crazyflie sign conventions (source-traced, NOT flight-confirmed)

These were derived by reading source on 2026-06-17 and may be wrong — verify before trusting.

- **Body-rate sign conventions — RESOLVED (original code is correct).** Full 3-layer trace
  shows all axes net out to the controller's +ω. Pitch: `cflib_command_node` sends
  `linear.x=+ωy` → crazyswarm2 `_cmd_vel_legacy_changed` `pitch=-linear.x` (=−ωy) → cflib
  `commander.send_setpoint` packs `-pitch` (=+ωy) → firmware `crtp_commander_rpyt.c` RATE mode
  straight (=+ωy). The two negations cancel; an earlier "pitch inverted" conclusion was WRONG
  (it missed the `send_setpoint` `-pitch` middle layer) and the attempted fix was reverted.
  Roll: straight everywhere → +ωx. Yaw: node negates, firmware negates (`attitudeRate.yaw =
  -values->yaw`) → cancel → +ωz. Still worth a props-off per-axis sanity check before free
  flight, but no change needed. (Velocity body→world item below is still open.)
- **Odom velocity body→world rotation.** `cflib_odom_node` rotates `twist.linear` body→world
  because `kalman.statePX/PY/PZ` are body-frame (`kalman_core.h:74-75`). Verify: yaw ~90° in
  place, watch `/odom` vx/vy track world axes (don't swap with heading).
- Where to look if something's off: crazyswarm2 `/opt/ros/humble/lib/crazyflie/crazyflie_server.py`
  (`_cmd_vel_legacy_changed`, `_log_odom_data_callback`); firmware
  `crazyflie-firmware/src/modules/src/crtp_commander_rpyt.c` and `.../kalman_core/kalman_core.h`;
  node `cflib_command_node.cpp::publishMpcCommand` + `cflib_odom_node.cpp`.

---

## 7. cflib_interface review findings (besides sign conventions)

From a full read of `cflib_command_node` + `cflib_odom_node` (2026-06-17). Structurally
consistent with crazyswarm2/firmware; these are the open items:

1. **Thrust→PWM is a linear approximation of a nonlinear relationship.**
   `normalizeThrustToPwm`: `pwm = (force/max_thrust)·60000`, but real CF motor thrust ≈ ∝ PWM²
   (quadratic). `max_thrust` is calibrated so hover lands at the right point (~0.74), so it's
   accurate NEAR hover but diverges away from it → climb/descent authority is off. Fix later:
   use a proper thrust↔PWM curve (sqrt/quadratic). Related: [hover thrust calibration in
   offboard-challenges].
2. **Dead code: the FUEL-waypoint subscription is unused.** `waypoint_sub_` / `waypoint_pos_` /
   `waypoint_yaw_` are subscribed + stored (controller_manager mode) but never read — leftover
   from the old "integrate ω → attitude, aim at waypoint" approach replaced by pure body-rate
   output. Safe to delete (sub + members + `waypointCallback` + header decls).
3. **Newer interface for thrust + body-rate control — FINDINGS.** `cmd_vel_legacy` wraps the
   legacy `send_setpoint` (CRTP `COMMANDER` port). The modern path is the generic setpoint
   framework (`COMMANDER_GENERIC` port): for collective-thrust + body-rates use
   `commander.send_setpoint_manual(roll, pitch, yawrate, thrust_percentage, rate=True)`
   (`TYPE_MANUAL`) — per-message rate flag (no global `flightmode.stabMode*` dependency),
   thrust as 0–100%. For trajectory: `send_full_state_setpoint` (`TYPE_FULL_STATE` = cmd_full_state
   = FUEL/Mellinger). **Catch:** crazyswarm2 `crazyflie_server` only exposes `cmd_vel_legacy`,
   `cmd_hover`, `cmd_full_state`, high-level — it does NOT expose `send_setpoint_manual`. To
   migrate, either add a topic to crazyswarm2 that calls `send_setpoint_manual`, or call cflib
   directly. (cmd_vel_legacy works correctly today — see item 6 — so this is an optional
   modernization, not a fix.)
4. **INVESTIGATE: cflib_odom_node frame vs child_frame_id.** It rotates `twist.linear`
   body→world (intended) but leaves `child_frame_id = <cf>` (body). Per REP-145, a body
   child_frame should carry body-frame twist. Either the rotation OR the frame label is
   inconsistent — confirm we actually want world-frame velocity on `/odom` (we do, to match
   `px4_odom_node` + how `topic_manager` consumes it) and then fix the label (e.g. set
   `child_frame_id` to the world/odom frame) so the message is self-consistent. Double-check the
   body→world rotation is correct while here.
5. **Better handling of out-of-range commands.** The safety gate (`kMaxOmeg` / `kMaxThrust`)
   currently `return`s without publishing → stream gap → firmware can re-lock thrust → motors
   cut mid-air (a hard cut, not a hover-hold). Want a safer fallback: e.g. hold the last good
   setpoint, command a controlled hover/descent, or ramp down — not an abrupt motor cut.

---

## 8. Rename `src/fuel/` → functionality name (navigation / algorithms — decide)

The `fuel` name is a provenance leftover (HKUST FUEL) and is now inconsistent with the other
functionality-named top-level folders (`flight_controller`, `icon_launch`). The subtree has
diverged substantially from upstream FUEL and also holds our own `controller_manager` /
`utilities`, so the provenance name is no longer even accurate.

- **Effort: low.** colcon/ros2 discover packages by `package.xml`, not folder name, so build
  and launch commands are unaffected. Only one hardcoded path references the folder:
  `icon_launch/launch/icon_core.launch.py:52` (`tsp_dir = os.path.join(..., "src", "fuel",
  "utils", "lkh_tsp_solver", "resource")`). Mechanics: `git mv src/fuel src/<newname>` + fix
  that path + clean rebuild (`rm -rf build install log && colcon build --symlink-install`).
  Double-check `.sh` scripts and IDE/debug configs too.
- **Do it as a STANDALONE commit on a quiet tree.** A top-folder rename touches git paths for
  the whole subtree (colleague's area) and will conflict with any in-flight branch/PR — notify
  colleague so they rebase rather than fight a merge. Nothing else in that diff.
- **Name: undecided** — `navigation` (most descriptive: exploration + mapping + planning + SFC +
  control) vs `algorithms` (generic). Pick at execution time.

## 9. Quicker simulation startup

- Add an option to use `HEADLESS=1` when launching PX4 SITL. This will make Gazebo run in the background instead of opening a window for it, which should speed up the launch.
- Change the startup delays (currently at 21 seconds for the ROS-Gazebo bridge and 51 seconds for ICON algorithm nodes).

## 10. Docker optimization

- Remove all uneeded packages installed by the `ubuntu.sh` script provided by PX4, including cross-compilation toolchain packages such as `gcc-arm-none-eabi`.
- Make `gnome-terminal` and RViz dark-themed inside of the Docker container.