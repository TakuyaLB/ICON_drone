# ICON — deferred work / TODO

Planned refactors and features intentionally deferred (to keep diffs small and testable).
Items are numbered for reference, but the numbers shift when one is removed — in long-lived
notes, cite items by name, not number.

---

## 1. Odom frame synchronization (own branch)

The odom framing currently **works** — every source is correctly framed already (PX4/EKF2 via
`px4_odom_node` NED→ENU; Gazebo ground-truth rotated *inside* `gazeboOdomCallback`; real CF
body→world via the `cf_odom_node` temp-fix on main). This item is the optional **refactor** to
move that per-source frame math out of the shared `topic_manager`/`gazeboOdomCallback` and into
dedicated adapter nodes, so shared code does no frame math and each source has a self-describing
topic name.

- **Contract the adapters must emit:** `topic_manager::getOdom()` = position + linear velocity +
  RPY, all **world ENU** (body angular velocity is computed but dropped).
- **Steps:** (1) new `gazebo_odom_node` — move the rotation out of `gazeboOdomCallback`, publish
  `/odom_gazebo`; (2) rename CF odom `/odom`→`/odom_hardware_crazyflie` (parametrize `topic_manager`'s
  hardcoded `/odom`); (3) collapse `topic_manager`'s two callbacks into one "trust-the-contract"
  handler; (4) keep the `controller_use_gazebo_odom` dual-source switch.
- **Regression test:** sim works *because of* the in-callback rotation — test hover + **yaw-in-place**
  before/after. Pairs with the fly-home feature (§2).

---

## 2. Fly-home / landing feature (parked)

Controller-owned descent + services: `~/fly_home` (plan to YAML `home_pos_and_yaw` + controlled
descent), `~/land` (descend in place), `~/emergency_stop` (motor cut). Reuses the planner for the
horizontal leg. Own branch.

---

## 3. traj_server clock source

The runtime crash is already fixed — this is the separate, deeper issue still open: `traj_server.cpp`
still timestamps with freestanding `rclcpp::Clock(RCL_ROS_TIME).now()` in ~8 places (e.g. lines
32/71/185/293) instead of `node->now()`, so its clock ignores `use_sim_time` (wall-time stamps even
in sim). It's colleague code (`src/fuel`), so flag it to them rather than editing it ourselves.

---

## 4. Crazyflie `sim_crazyflie` sim — remaining tuning

`sim_crazyflie` is implemented and flies a stable hover (done — see README + git history). Left to do:
- precise `max_thrust` calibration to kill the ~0.13 m steady-state z offset (`scripts/max_thrust_calibrator.py`);
- verify FUEL exploration end-to-end in the baylands obstacle world.

---

## 5. Crazyflie odom velocity body→world — verify on hardware

(Body-rate sign conventions are resolved + flight-confirmed: pitch negated, roll/yaw as-is. Per-axis
derivation is in `cf_command_node.cpp`.) Open: confirm `cf_odom_node`'s body→world velocity
rotation on **real hardware** (yaw ~90° in place, watch `/odom` vx/vy track world axes) — sim doesn't
exercise the real CF body-frame velocity.

---

## 6. cf_interface review findings

1. **Thrust→PWM linear approx.** `normalizeThrustToPwm` is linear, but real CF thrust ≈ ∝ PWM² —
   accurate near hover (where `max_thrust` is calibrated), off away from it. Fix later with a proper
   sqrt/quadratic curve.
2. **Dead code.** `waypoint_sub_`/`waypoint_pos_`/`waypoint_yaw_`/`waypointCallback` are set but
   never read (leftover from the old integrate-ω→attitude approach). Safe to delete.
3. **Modern setpoint interface (optional).** `cmd_vel_legacy` wraps legacy `send_setpoint`; the
   modern path is `send_setpoint_manual` (per-message rate flag, thrust %) / `send_full_state_setpoint`.
   crazyswarm2 exposes neither as a rate topic — would need a new topic or a direct cflib call. Not a
   fix (legacy works), a modernization.
4. **`cf_odom_node` frame label.** Rotates `twist.linear` body→world (intended) but leaves
   `child_frame_id=<cf>` (body) — violates REP-145. We want world velocity (matches `px4_odom_node`);
   fix the label to the world/odom frame.

---

## 7. Rename `src/fuel/` → functionality name (decide)

`fuel` is a provenance leftover (HKUST FUEL), inconsistent with `flight_controller`/`icon_launch`,
and the subtree now holds our own `controller_manager`/`utilities` too.

- **Low effort:** colcon discovers by `package.xml`, not folder. Only one hardcoded path:
  `navigation_algorithms.launch.py:53` (`tsp_dir … src/fuel/utils/lkh_tsp_solver/resource`). Mechanics:
  `git mv` + fix that path + clean rebuild; check `.sh`/IDE configs.
- **Standalone commit on a quiet tree** — a top-folder rename touches the whole subtree; notify them to rebase.
- **Name undecided:** `navigation` (descriptive) vs `algorithms` (generic).

## 9. Quicker simulation startup

- Add an option to use `HEADLESS=1` when launching PX4 SITL. This will make Gazebo run in the background instead of opening a window for it, which should speed up the launch.
- Change the startup delays (currently at 21 seconds for the ROS-Gazebo bridge and 51 seconds for ICON algorithm nodes).

## 10. Docker optimization

- Remove all uneeded packages installed by the `ubuntu.sh` script provided by PX4, including cross-compilation toolchain packages such as `gcc-arm-none-eabi`.
- Make `gnome-terminal` and RViz dark-themed inside of the Docker container.