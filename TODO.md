# ICON — deferred work / TODO

Work intentionally deferred. Cite items by **name**, not number — numbers shift when one is removed.

---

## 1. Odom frame synchronization (own branch)

Framing already **works**; this is the optional refactor to move per-source frame math out of
shared `topic_manager`/`gazeboOdomCallback` into dedicated adapter nodes.

- Contract adapters must emit: `topic_manager::getOdom()` = position + linear velocity + RPY, all **world ENU**.
- Steps: new `gazebo_odom_node` publishing `/odom_gazebo`; rename CF `/odom` → `/odom_hardware_crazyflie`
  (parametrize `topic_manager`'s hardcoded `/odom`); collapse the two callbacks into one; keep the
  `controller_use_gazebo_odom` switch.
- Regression test: sim works *because of* the in-callback rotation — test hover + **yaw-in-place** before/after.

## 2. Fly-home / landing feature (parked, own branch)

Controller-owned descent + services `~/fly_home`, `~/land`, `~/emergency_stop`. Reuses the planner
for the horizontal leg.

## 3. traj_server clock source

`traj_server.cpp` timestamps with freestanding `rclcpp::Clock(RCL_ROS_TIME).now()` in ~8 places
(lines 32/71/185/293) instead of `node->now()`, so it ignores `use_sim_time`. Colleague code in
`src/fuel` — **flag to them, don't edit**.

## 4. Crazyflie `sim_crazyflie` — remaining tuning

Flies a stable hover already. Left: calibrate `max_thrust` to kill the ~0.13 m steady-state z offset
(`scripts/max_thrust_calibrator.py`); verify FUEL exploration end-to-end in the baylands world.

## 5. Crazyflie odom velocity body→world — verify on hardware

Body-rate sign conventions are resolved and flight-confirmed (pitch negated, roll/yaw as-is; derivation
in `cf_command_node.cpp`). Open: confirm `cf_odom_node`'s body→world velocity rotation on **real
hardware** — yaw ~90° in place, watch `/odom` vx/vy track world axes. Sim doesn't exercise this.

## 6. cf_interface review findings

1. `normalizeThrustToPwm` is linear but real CF thrust ≈ ∝ PWM² — accurate near hover only.
2. Dead code: `waypoint_sub_`/`waypoint_pos_`/`waypoint_yaw_`/`waypointCallback` set, never read. Safe to delete.
3. Optional: `cmd_vel_legacy` wraps legacy `send_setpoint`; modern path is `send_setpoint_manual` /
   `send_full_state_setpoint`, but crazyswarm2 exposes neither as a rate topic. Modernization, not a fix.
4. `cf_odom_node` rotates `twist.linear` body→world but leaves `child_frame_id=<cf>` (body) — violates
   REP-145. Fix the label to the world/odom frame.

## 7. Rename `src/fuel/` → functionality name (decide)

Low effort: colcon discovers by `package.xml`, not folder. Only one hardcoded path,
`navigation_algorithms.launch.py:53`. Mechanics: `git mv` + fix that path + clean rebuild; check
`.sh`/IDE configs. **Standalone commit on a quiet tree** — notify colleagues to rebase.
Name undecided: `navigation` vs `algorithms`.

## 8. x500 Gazebo sim needs manual arming

## 9. Make Crazyflies fly in Docker

## 10. Clean up the architecture files inside each folder

## 11. Local map treats unknown as free — should it be occupied?

Not a simple fill-value flip: out-of-map and genuinely-unexplored share the same sentinel, so flipping
it would make every frontier an obstacle.

---

## 12. MPC warm start — primals (gated POSS) and duals

Both parts designed, neither implemented. Solver persists across cycles and `sqpmethod` is in use, so
nothing blocks either.

**Re-measure before investing, and do §13 first.** `sqpmethod` converges in **1 iteration on 94% of
cycles** (mean 4.47 ms) — nothing to win in the common case. The entire remaining value is on the
**tail** (six cycles overran in a ~150 s run, worst 109 ms vs a 100 ms period), and the 1 Hz
`[MPC solve]` log cannot see those cycles, so without §13b you cannot measure whether this helped.

**The cold guess is not the problem.** Measured: ipopt 5–7 iterations, `sqpmethod` 1. The constant-`x0`
guess is exactly feasible at hover and violates only the **linear** dynamics rows in flight
(`‖(A−I)x‖` = 0.10 at 1 m/s), which an SQP subproblem clears in one step. Warm start is a
constant-factor speedup on hard cycles, not a convergence fix.

### 12a. Gated POSS (primal warm start)

`MPCCasadi::POSS` exists and was verified structurally correct; it is simply never called.

- Gate (all three): `warm_start_enabled` YAML flag; `have_prev_solution_` set only after `Success`;
  `‖r_k − r_{k-1}‖ <= warm_start_ref_jump_tol` (YAML, ~0.5 m; a legitimate advance is ~`v·dt` ≈ 0.1 m).
- Fallback when the gate trips: the existing constant-`x0` guess. No new code path.
- What the gate catches: `PathFG::computePathFGRef` returns the **end of the path** whenever `DSM >= 0`,
  so `r` is usually pinned at the local goal and teleports on local replan (`prior_s_` reset to 0).
- **Prerequisite bug:** `prev_optimal_solution_` is stored unconditionally after every solve, including
  `Infeasible`. Move the store below status classification and guard on `Success`. Worth fixing alone.
- **Rejected — feeding the local path as the guess.** `pathTo9D` writes zero velocity and zero
  roll/pitch at every waypoint; waypoint spacing is geometric and unrelated to `v·dt`; and the terminal
  constraint is essentially non-binding since `x0` already satisfies it.

### 12b. Dual warm start (`lam_g0` / `lam_x0`)

**Do 12a first and measure.** On a synthetic NLP, warm primals halved iterations for both solvers and
passing duals on top added **exactly nothing** (`sqpmethod` 4→2→2; ipopt 12→6→6).

`nlpsol` returns `lam_x` (139 = `decision_var_dim_`) and `lam_g` (110 = `num_constraints_`); store both
under the same `Success` guard. `lam_x` shares the decision-variable layout so it shifts with the **same
index arithmetic as POSS** — factor that out. `lam_g` needs its own shift (`N=10`, `state_dim=9`):

| range | count | constraint | shift |
|---|---|---|---|
| `[0, N)` | 10 | obstacle, node `i` | `new[i] = old[i+1]`; `new[N-1] = 0` |
| `[N]` | 1 | terminal Lyapunov | keep |
| `[N+1, N+1+state_dim)` | 9 | initial condition | keep |
| `[N+1+state_dim, …)` | 90 | dynamics, block `i` | `new[i] = old[i+1]`; `new[N-1] = 0` |

- **Verify the sign convention first** — wrong-sign multipliers are worse than zeros. Test: feed back
  *unshifted* duals from a converged solve on an unchanged problem; `iter_count` should drop to ~1–2.
- If ever back on ipopt, duals do almost nothing without `warm_start_init_point=yes`, `mu_init` ~1e-4,
  and the four `warm_start_*_push`/`_frac` options at ~1e-6. These are baked into `nlpsol` at
  construction and **cannot be toggled per cycle** — the gate must work by what it feeds in.
- `sqpmethod` is the better beneficiary: active-set reuse warm starts cleanly, interior-point does not.

## 13. MPC solve-time tail — bound it, then measure it

Fallout from the ipopt → `sqpmethod` switch: typical case improved 4.1x (18.37 → 4.47 ms mean), but the
tail got worse and is currently both unbounded and invisible.

### 13a. Bound it — `sqp_max_iter`

`sqpmethod` exposes **no wall-clock option**, only `max_iter`, so nothing stops a bad cycle. Measured
overruns in a ~150 s run: 33.6 / 33.7 / 45.2 / 53.1 / 97.3 / **109.3** ms. At ~4–5 ms per iteration the
current `sqp_max_iter: 20` permits ~90–110 ms — exactly where the outliers land. **Set `sqp_max_iter: 6`**
to bound near the 30 ms budget; cost is a rare `Timeout` → one hover cycle. Re-check if `N`, `ctrl_freq`,
or the solver changes.

Note `timeout_controller_ms` still *detects* overruns (`controller_api.cpp` compares after the fact) but
no longer *prevents* them — it is a post-hoc detector now, not a cap.

### 13b. Measure it — the 1 Hz sample hides the tail

`[MPC solve]` is `RCLCPP_INFO_THROTTLE` at 1 Hz, so it reports whichever cycle lands on the tick: it
showed a max of 11.0 ms when the true max was 109.3 ms.

- Track a **windowed max and p95** of `solve_ms` and `iter_count` since the last report; log those
  alongside the mean instead of a point sample.
- Attach `iter_count` and `lastStatus()` to the `FAIL:` line in `controller_api.cpp` — expensive cycles
  currently carry no diagnostic information.

---

## 14. Unsigned local ESDF — the MPC obstacle constraint has no escape gradient

`SDFMap::updateLocalESDF3d` (`sdf_map.cpp:485`) runs **only** the positive Felzenszwalb pass — no
negative pass, no merge. (`signed_dist_` is gated only in the *global* `updateESDF3d`, `sdf_map.cpp:441`,
and `sdf_map/signed_dist` is `false` in `shared_params.yaml:18`.) So the field the MPC consumes is
**unsigned**: flat `0` throughout the inflated region and inside obstacles.
`distance_buffer_local_neg_` is allocated (`sdf_map.cpp:121`, filled with `default_dist_ = 5.0`) and
shipped in `GetLocalMapData.srv` but never written — it reads as "every cell 5 m clear".

**Why it matters now.** `MPC_safety_margin` went from a hardcoded `0.0` (which made
`SDF - margin >= 0` vacuous — an unsigned field is never negative) to a YAML value of one voxel on
2026-07-29, so the constraint now binds. But inside the inflated region the field is flat, so
`d(SDF)/dp = 0`: the constraint's Jacobian row is zero and the solver has no direction that reduces the
violation. A newly-seen obstacle inflating around the drone's current position ⇒ nodes 1..N-1 infeasible
⇒ `InternalError` ⇒ repeats next cycle. That is the `Infeasible_Problem_Detected` latch. The `xi_0`
exemption softens it but does not fix it — node 1 is one `dt` ahead and the reachable set is centimetres.

**Fix.** Add the negative pass + merge to `updateLocalESDF3d`, mirroring `VoxelMap::updateESDF3d` under
`signed_dist_`: seed *free* cells as the obstacle set, run the same three-axis transform into
`distance_buffer_local_neg_`, then merge (`dist += -dist_neg + resolution` where `dist_neg > 1e-3`).
Then `SDF < 0` inside and decreasing inward, so the gradient points outward. `MPC_safety_margin: 0.0`
becomes meaningful again if preferred over the current one voxel.

**Do together with `VoxelMapParam::signed_dist_`** (see §15) — the flag must flip in the same commit.

## 15. Client-side dynamic-obstacle path is dead code — delete it or revive it

`VoxelMap::updateMovingObstacles` → `updateOccupancyBuffer` + `VoxelMap::updateESDF3d` is
**unreachable**: its only caller (`controller_manager.cpp:350`) is gated on `anyActiveActor()` =
`!trajectories_.empty()` (`actor_trajectory.cpp:70`), and every `trajectories_.push_back(...)` in that
file is commented out (lines 8, 15, 22, 29).

Not to be confused with the **live** server-side handling: `map_ros/actor_topics` /
`map_ros/bearing_topics` (`x500_depth.yaml`) feed `map_ros.cpp`, and `sdf_map.cpp` injects those points
before `updateLocalESDF3d`. Two separate mechanisms; only the client-side one is dead — which is part of
the argument for deleting it rather than reviving it.

**What it hides.** `VoxelMapParam::signed_dist_` and `optimistic_` (`voxel_map.h:27`) have no
initializers and nothing on the client ever assigns them. `signed_dist_` is read at `voxel_map.cpp:406`
— **only reachable through this dead path**, so the indeterminate-value UB is latent, not live. It
starts biting the moment anyone re-enables an actor trajectory. `optimistic_` is read nowhere on the
client.

If keeping the path: initialize both `= false`. `signed_dist_ = false` is correct because it must
describe the buffer the client holds, and `updateLocalESDF3d` is unsigned — it flips only with §14.
**Do not copy the server's flag** from `GetMapParam.srv`: that describes the *global* map while the
client holds the local one.

## 16. `SDFMap::getDistWithGrad` poisons its stencil with -1.0 at map faces

`sdf_map.cpp:1075-1081` builds a 2x2x2 trilinear stencil over `idx` and `idx+1` via
`getDistance(current_idx)`, whose out-of-map sentinel is `-1` (`sdf_map.h:370`). In the outer half-voxel
of any face that sentinel enters the blend: measured on a constant 5 m field, the value collapsed to
2.04 m and `grad` hit 40 (a true distance field has `|grad| = 1`). The gradient is corrupted over a
wider band than the value — at exactly `centre(n-1)` the interpolation weight on the bad corner is zero
but `grad = (v1 - v0)/resolution` uses it regardless.

**Fixed in `VoxelMap::getDistWithGrad` on 2026-07-29** by clamping with `boundIndex` instead
(value correct, normal gradient → 0, tangential gradients preserved, field continuous). `SDFMap` still
has it; colleague code in `src/fuel`, so **flag to them** per §3.
