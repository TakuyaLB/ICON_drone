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

## 11. Fix problem with x500 Gazebo simulation needing manual arming

## 15. Make Crazyflies fly in Docker

## 11. Clean up the architecture files inside each folder.

---

## 16. Local map treats unknown as free, should it be occupied?

---

## 17. MPC warm start — primals (gated POSS) and duals

Both parts are **designed but not implemented**. The solver now persists across cycles and
`sqpmethod` is in use, so nothing blocks either one.

**Re-measure before investing.** These were planned when ipopt needed 5–7 iterations per solve.
`sqpmethod` converges in **1 iteration on 94% of cycles** (mean 4.47 ms), so there is nothing left
to win in the common case. The upside is entirely on the **tail**: six cycles in a ~150 s run
overran, worst at 109 ms against a 100 ms control period. Fewer iterations on exactly those cycles
is what warm start would buy. Do §18 (bound + instrument the tail) first — otherwise you cannot
measure whether this helped, because the 1 Hz `[MPC solve]` log samples only healthy cycles.

**The cold guess is not the problem — do not implement this expecting it to fix convergence.**
Measured from the live constant-`x0` guess: ipopt converged in 5–7 iterations, `sqpmethod` in 1.
The guess is in fact *exactly feasible at hover* — `A_c x = 0` requires only `v = 0` and
`roll = pitch = 0` (yaw is free), and in flight it violates **only the dynamics rows**, by
`‖(A−I)x‖ = 0.10` at 1 m/s and `0.13` at 1 m/s + 5° pitch. Those rows are **linear**, so an SQP
subproblem represents them exactly and clears them in one step. Warm start here is a
constant-factor speedup on hard cycles, not a correctness or convergence fix.

### 17a. Gated POSS (primal warm start)

`MPCCasadi::POSS` exists and its one-step shift was **verified structurally correct** — it produces
`[x_meas, u1, x2, u2, …, x_N, u_LQR, x_pad]`, the right layout with the measured state substituted
for `x1`. It is simply not called; the live guess is constant `x0` with zero inputs.

- **Gate** (all three): a `warm_start_enabled` YAML flag; a `have_prev_solution_` flag set only
  after a `Success`; and `‖r_k − r_{k-1}‖ <= warm_start_ref_jump_tol` (YAML, ~0.5 m starting point —
  a legitimate one-step advance is ~`v·dt` ≈ 0.1 m).
- **Fallback when the gate trips:** the existing constant-`x0` guess. No new code path.
- **Why `‖Δr‖` and not a replan flag from `controller_manager`:** the MPC's obstacle avoidance comes
  from the SDF, not from the path, so a replan that reshapes the path but leaves `r` in place does
  not invalidate the previous solution. Only reference *motion* matters. Keeps the `Controller` API
  unchanged.
- **What the gate is actually catching:** `PathFG::computePathFGRef` returns the **end of the path**
  whenever `DSM >= 0`, and only bisects when the endpoint is infeasible. So `r` is usually pinned at
  the local goal and teleports when the local path is replanned (`prior_s_` is reset to 0 in
  `controller_manager.cpp`, and `s` then indexes a different array).
- **Prerequisite bug:** `prev_optimal_solution_` is stored *unconditionally* after every solve,
  including `Infeasible` and `Maximum_*_Exceeded`. Move the store below the status classification
  and guard it on `Success`. Worth fixing on its own — caching a failed iterate is latent breakage
  whether or not anything reads it yet.
- **Rejected: feeding the local path as the initial guess.** Three reasons. (1) `pathTo9D` writes
  **zero velocity and zero roll/pitch** at every waypoint, so the guess is dynamically inconsistent
  by O(v) at every node and supplies no `u` at all. (2) Waypoint spacing is geometric and unrelated
  to `v·dt`; subdividing `x0→r` into `N` equal pieces implies whatever speed it takes to cover the
  whole gap in `N·dt`, which for a multi-metre `r` is far outside the velocity box. (3) The MPC is
  not required to reach `r` in `N` steps anyway — the terminal constraint is
  `V(x_N, r) <= lyapunov_threshold` with the *same* threshold the governor used to admit `r`, so
  `x0` already satisfies it and the constraint is essentially non-binding.

### 17b. Dual warm start (`lam_g0` / `lam_x0`)

> **Do 17a first and measure before starting this.** On a synthetic nonlinear NLP with active
> inequalities, warm primals halved the iteration count for both solvers — and **passing duals on
> top added exactly nothing**:
>
> | solver | perturbed, cold | + warm primals | + warm duals |
> |---|---|---|---|
> | `sqpmethod` + `qrqp` | 4 iters | **2** | 2 |
> | ipopt (no warm-start options set) | 12 iters | **6** | 6 |
>
> One synthetic problem is not proof for ours, and the ipopt row is expected (without the options
> listed below it largely discards supplied duals). But it is enough to say the value here is
> unproven and clearly *secondary* to 17a. Implement 17a, measure, and only continue if the
> remaining iteration count justifies it.

Never captured today. `nlpsol` returns `lam_x` (139 = `decision_var_dim_`) and `lam_g`
(110 = `num_constraints_`); store both under the same `Success` guard as 17a.

`lam_x` shares the decision-variable layout exactly, so it shifts with the **same index arithmetic
as POSS** — factor that out rather than duplicating it. New tail entries → zeros.

`lam_g` needs its own shift because `constraint_vec` is heterogeneous (`N=10`, `state_dim=9`):

| range | count | constraint | shift |
|---|---|---|---|
| `[0, N)` | 10 | obstacle, node `i` | `new[i] = old[i+1]`; `new[N-1] = 0` |
| `[N]` | 1 | terminal Lyapunov | keep |
| `[N+1, N+1+state_dim)` | 9 | initial condition | keep |
| `[N+1+state_dim, …)` | 10 × 9 | dynamics, block `i` | `new[i] = old[i+1]`; `new[N-1] = 0` |

Total `10 + 1 + 9 + 90 = 110` ✓.

- **Verify the sign convention before trusting the shift** — re-feeding multipliers with the wrong
  sign is worse than feeding zeros. Test: feed back the *unshifted* duals from a converged solve on
  an unchanged problem; `iter_count` should drop to ~1–2.
- **If ever back on ipopt**, duals alone do almost nothing without
  `ipopt.warm_start_init_point=yes`, a reduced `mu_init` (~1e-4), and
  `warm_start_bound_push` / `warm_start_slack_bound_push` / `warm_start_mult_bound_push` /
  `warm_start_bound_frac` all at ~1e-6. At their defaults ipopt shoves the supplied point away from
  every bound and discards most of the warm start. Note these are baked into the `nlpsol` object at
  construction — they **cannot be toggled per cycle** without a solver rebuild, so the gate must work
  by what it feeds in, never by changing options.
- **`sqpmethod` is the better beneficiary**: active-set reuse warm starts cleanly, whereas an
  interior-point method starts each cycle from a near-complementary point that is the worst possible
  start for a fresh barrier subproblem.

---

## 18. MPC solve-time tail — bound it, then measure it

Fallout from the ipopt -> `sqpmethod` switch. The typical case improved 4.1x (18.37 -> 4.47 ms
mean), but the **tail got worse**, and it is currently both unbounded and invisible.

### 18a. Bound it — `sqp_max_iter`

`ipopt.max_wall_time` used to cap the solve at 30 ms and return `Maximum_WallTime_Exceeded`.
`sqpmethod` exposes **no wall-clock option at all**, only `max_iter`, so nothing stops a bad cycle.
Measured in a ~150 s sim run: six cycles overran, at 33.6 / 33.7 / 45.2 / 53.1 / 97.3 / **109.3** ms
— the worst longer than the 100 ms control period.

At ~4–5 ms marginal per iteration, the current `sqp_max_iter: 20` permits roughly 90–110 ms, which
is exactly where the outliers land. **Setting `sqp_max_iter: 6` bounds the solve near the 30 ms
budget.** The cost is a rare cycle hitting the cap -> `Timeout` -> hover for one cycle; given 94% of
solves finish in a single iteration, that is close to free. Re-check the value if `N`, `ctrl_freq`,
or the solver changes.

Note `timeout_controller_ms` still *detects* overruns under `sqpmethod` — `controller_api.cpp`
compares measured `solve_ms` against it after the fact — but it no longer *prevents* them. It is a
post-hoc detector now, not a cap. The `T_delay` ceilings in the CHANGELOG tuning guide (§3) assume
the mean solve time and are only valid once this tail is bounded.

### 18b. Measure it — the 1 Hz sample hides the tail

`[MPC solve]` is `RCLCPP_INFO_THROTTLE` at 1 Hz, so it reports whichever cycle happens to land on
the tick. In the run above it showed a max of 11.0 ms while the true max was 109.3 ms — every logged
sample was a healthy one. Two fixes:

- Track a **windowed max and p95** of `solve_ms` and `iter_count` since the last report, and log
  those next to the mean instead of a point sample.
- Attach `iter_count` and `lastStatus()` to the `FAIL:` line in `controller_api.cpp`, which today
  reports timing but not iterations — so the expensive cycles carry no diagnostic information.

Without 18b there is no way to tell whether §17 (warm start) helped, since its entire remaining
value is on precisely the cycles the current logging cannot see.
