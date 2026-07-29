# Changelog

# Running VINS

VINS-Fusion was initially integrated as the odometry source for FUEL. For debugging simplicity, odometry was switched to come directly from PX4 instead. VINS is not used and can be ignored for now. The VINS node can still be launched manually if needed:

```sh
ros2 run vins vins_node <ROS-workspace>/src/VINS-Fusion-ROS2/config/gazebo_x500/realsense_stereo_imu_config.yaml
```

# Update July 20th 2025
- The PX4 odometry converter now publishes to a ROS 2 topic in ROS coordinates.
- A clock topic is outputted from Gazebo.
    > **Note:** make sure that all ROS time follows this timestamp.
- The FUEL pipeline is mostly debugged. To trigger the FUEL algorithm, use the same method as the original repo by clicking a navigation goal on RViz.


# Update March 29th 2026

- Added 3D lidar to the drone, please see `env/model_with_lidar.sdf`, put this in the px4 model folder to use, the lidar topic is named `/lidar_points/points`. Make sure only only one of `cloud_topic` and `depth_topic` gets valid topic input when launch or it will cause problem. For example, if using lidar point cloud, make sure `depth_topic` in launch file is some null depth topic like `/depth_camera11`.

- Added a local map inside `/src/fuel/plan_env/src/sdf_map.cpp` and `sdf_map.h`.
```sh
#Variables added:
md_->occupancy_buffer_local_ = std::vector<double>(buffer_size, 0.0); 
md_->occupancy_buffer_local_inflate_ = std::vector<char>(buffer_size, 0); 
md_->distance_buffer_local_ = std::vector<double>(buffer_size, mp_->default_dist_); 
md_->distance_buffer_local_neg_ = std::vector<double>(buffer_size, mp_->default_dist_); 

#Functions added:
int getLocalOccupancy(const Eigen::Vector3d& pos);
int getLocalOccupancy(const Eigen::Vector3i& id);
int getLocalInflateOccupancy(const Eigen::Vector3d& pos);
int getLocalInflateOccupancy(const Eigen::Vector3i& id);
double getLocalDistance(const Eigen::Vector3d& pos);
double getLocalDistance(const Eigen::Vector3i& id);
```
- The static map is now dynamic awared. 

# Guide — tuning the MPC `Q`/`R` matrices

How to choose the weight matrices for a new airframe against explicit criteria (damping, settling
time, bandwidth) instead of by trial and error.

## 1. What `Q` and `R` actually are

The MPC picks a trajectory by minimising a **cost**. Every control cycle it asks: "over the next
`N` steps, which sequence of inputs gives the lowest total score?" The score has two parts:

```
cost  =  Σ (how far each predicted state is from the target)²  weighted by Q
       + Σ (how big each control input is)²                    weighted by R
```

`Q` and `R` are diagonal, so each entry is an independent price tag:

- **A bigger `Q` entry** = "I care more about this state being wrong." Raising it makes the drone
  work harder to fix that error.
- **A bigger `R` entry** = "using this actuator is expensive." Raising it makes the drone gentler,
  slower, and smoother on that input.

Only the **ratio** matters. Doubling every entry in both `Q` and `R` changes nothing.

## 2. Which entry is which

**`Q_MPC_diagonal` — 9 entries, one per state:**

| index | state | physical meaning | shorthand |
|---|---|---|---|
| 0 | `x` | east position (m) | `q_x` |
| 1 | `y` | north position (m) | `q_y` |
| 2 | `z` | altitude (m) | **`q_z`** |
| 3 | `ẋ` | east velocity (m/s) | `q_vx` |
| 4 | `ẏ` | north velocity (m/s) | `q_vy` |
| 5 | `ż` | climb rate (m/s) | `q_vz` |
| 6 | `roll` | roll angle (rad) | `q_roll` |
| 7 | `pitch` | pitch angle (rad) | `q_pitch` |
| 8 | `yaw` | heading (rad) | `q_yaw` |

**`R_MPC_diagonal` — 4 entries, one per control input:**

| index | input | physical meaning | shorthand |
|---|---|---|---|
| 0 | thrust | total upward force (N) | **`r_T`** |
| 1 | `ω_x` | roll rate command (rad/s) | `r_wx` |
| 2 | `ω_y` | pitch rate command (rad/s) | `r_wy` |
| 3 | `ω_z` | yaw rate command (rad/s) | `r_wz` |

So for the x500, `Q_MPC_diagonal: [1.0, 1.0, 1.0, 1.5, 1.5, 1.5, 2.0, 2.0, 1.0]` means
`q_z = 1.0` (index 2) and `R_MPC_diagonal: [0.5, 2.0, 2.0, 1.0]` means `r_T = 0.5` (index 0).

## 3. What the output numbers mean

Tuning is judged by the **closed-loop poles** — the characteristic speeds of the controlled system.
The script in §7 prints three numbers derived from them:

- **`ω_n` (natural frequency, rad/s)** — how fast the loop is. Bigger = snappier. It counts *radians*
  per second, and one full cycle is `2π` radians, so `f [Hz] = ω_n / 2π`. The x500's current
  `ω_n = 0.729 rad/s` is `0.116 Hz` — one cycle every 8.6 s.
- **`ζ` (damping ratio, unitless)** — how the drone approaches its target.
  - `ζ < 0.7` → overshoots and rings
  - `ζ ≈ 0.7–0.9` → **the target range**: fast, essentially no overshoot
  - `ζ = 1.0` → no overshoot but sluggish
- **`t_s` (2% settling time, s)** — how long to get and stay within 2% of a step change. This is the
  number you feel when watching the drone.

They are related by `t_s ≈ 4 / |Re(pole)|`, and `|Re| = ζ · ω_n`.

### How fast should `ω_n` be?

Unlike `ζ`, which has a genuine universal target of 0.7-0.9, **`ω_n` has no universal value.** It is
whatever three ceilings allow, minus whatever settling time you can live with. Compute all three and
take the smallest.

**1. Delay margin — usually the binding one.** A pure delay costs `ω · T_delay` radians of phase, and
phase is what buys you stability. `T_delay` is roughly one control period plus the MPC solve time.

```
ω_n · T_delay  <=  0.30 rad     conservative, gives up ~17 deg of phase
ω_n · T_delay  <=  0.52 rad     aggressive,   gives up ~30 deg
```

**2. Sample rate.** Sample at 20x the closed-loop bandwidth or better: `ω_n <= 2π·f_ctrl / 20`.
At 10 Hz that is 3.14 rad/s.

**3. Inner-loop separation.** The MPC commands *angular rates* to the flight controller, so it must be
slower than the loop it drives. The repo's own geometric controller is tuned on exactly this basis —
`geo_hover_kx: [4.0, 4.0, 5.0]` gives `sqrt(kx/m) = sqrt(4.0/2.66) = 1.23 rad/s`, with the config
comment "so it stays below the inner attitude/rate loops it drives". A useful independent cross-check.

**Ceilings for the x500 at 10 Hz:**

| `T_delay` | conservative (0.30) | aggressive (0.52) | sampling | binding ceiling |
|---|---|---|---|---|
| 0.20 s — historical: ipopt + per-cycle `nlpsol` rebuild, ~100 ms solve | 1.50 rad/s | 2.60 | 3.14 | 1.50 |
| **0.105 s — today**: `sqpmethod` + `qrqp`, 4.5 ms mean solve | **2.86** rad/s | 4.95 | 3.14 | **2.86** |

**What each `ω_n` actually feels like** (`t_s = 4/(ζ·ω_n)`, at `ζ = 0.8`):

| `ω_n` rad/s | Hz | `t_s` | |
|---|---|---|---|
| **0.73** | 0.116 | 6.9 s | **current x500** — about a quarter of the available ceiling |
| 1.00 | 0.159 | 5.0 s | |
| 1.23 | 0.196 | 4.1 s | matches the geometric position loop |
| 1.50 | 0.239 | 3.3 s | old conservative ceiling, when the solve took ~100 ms |
| 2.00 | 0.318 | 2.5 s | |
| 2.60 | 0.414 | 1.9 s | |
| **2.86** | 0.455 | **1.7 s** | **conservative ceiling today** |

**Target range for the x500 as it stands: `ω_n` ≈ 1.5-2.5 rad/s.**

Both pieces of solver work this table used to be waiting on are **done**: the per-cycle `nlpsol`
rebuild was eliminated, and the solver was switched from ipopt to `sqpmethod` + `qrqp`. Measured
2026-07-28 in sim over ~400 solves: mean 4.47 ms, p50 4.00 ms, p95 7.40 ms, converging in a single
SQP iteration on 94% of cycles (ipopt previously needed 5-7 iterations at 18.37 ms mean). That moved
the conservative ceiling from 1.50 to 2.86 rad/s, i.e. the best achievable settling time from 3.3 s
to 1.7 s. **The weights are now the binding constraint, not the solver** — the current 0.73 rad/s
leaves most of that headroom unused, so tuning is worth doing.

> **Caveat on `T_delay = 0.105 s`.** That uses the *mean* solve time. `sqpmethod` has no wall-clock
> limit (unlike `ipopt.max_wall_time`), so rare hard cycles ran to 109 ms — longer than the 100 ms
> control period, which would momentarily double `T_delay`. Bounding that tail via `sqp_max_iter`
> is open work; see TODO.md. Until it is bounded, treat the 2.86 ceiling as the typical case and
> leave margin.

## 4. The model splits into three independent parts

The 9-state model decouples, so you tune three small problems instead of one big one. "Integrator"
just means "the input changes the *rate* of something, so effects accumulate" — more integrators
between input and result means a more sluggish, harder-to-control axis.

**Vertical (altitude).** Thrust changes climb rate, climb rate changes altitude — two integrators.
Uses `q_z`, `q_vz`, `r_T`.

```
ω = ( q_z / (r_T · m²) )^(1/4)          |Re| = 0.707·ω     (m = mass in kg)
```

**Yaw (heading).** The yaw-rate command *is* the rate of heading change — one integrator. Uses
`q_yaw`, `r_wz`.

```
ω = ( q_yaw / r_wz )^(1/2)              |Re| = ω
```

**Horizontal.** The slowest, because there are **three** integrators: the rate command tilts the
drone, tilt produces sideways acceleration (via gravity `g`), acceleration builds velocity, velocity
moves position. Note the cross-coupling — east motion is driven by *pitch*, north motion by *roll*:

```
east  (x):  ω = ( q_x · g² / r_wy )^(1/6)     |Re| = 0.5·ω
north (y):  ω = ( q_y · g² / r_wx )^(1/6)     |Re| = 0.5·ω
```

**The axis with the smallest `|Re|` is the one you feel** — it is the bottleneck, and it is the only
weight worth changing. The exponents differ (1/4, 1/2, 1/6), so which axis binds *changes as you
tune*; a weight increase stops helping the moment another axis becomes the slowest.

Note how weak these exponents are. On the vertical axis, **16× the weight is only 2× the speed.**

## 5. Procedure

1. **Run the script** (§7) with your current weights. Note `ω_n`, `ζ`, `t_s`.
2. **Find the binding axis** with the §4 formulas — compute `|Re|` for all three, take the smallest.
3. **Check the ceilings** (§3, "How fast should `ω_n` be?"). Usually the delay margin binds:
   `ω_n · T_delay ≲ 0.3 rad`, which for the x500 today means `ω_n ≲ 1.5 rad/s`.
   **No weight choice buys speed past this — past it you only buy oscillation.**
4. **Change only the binding axis's weight**, using its exponent to predict the effect.
5. **Re-run.** Confirm `ζ` is still 0.7–0.9, and check whether the binding axis has switched. If it
   has, return to step 2.
6. **Check the horizon covers the response**: `N · dt ≥ t_s`. A horizon shorter than the settling
   time means the MPC cannot see its own transient, and no weight fixes that.

## 6. Starting from scratch on a new airframe

**Bryson's rule** gives a first guess: set each weight to `1 / (largest value you are willing to
tolerate)²`. For a 0.5 m position error, `q = 1/0.5² = 4`. For a 2 rad/s rate command,
`r = 1/2² = 0.25`. Use the airframe's own `state_max` and `ctrl_input_max`. This gets the
*relative* weights about right; fix the overall scale with §5.

**Sanity check the shape.** The reference is an equilibrium — zero velocity, zero tilt. So velocity
and attitude weights **must be smaller than** position weights. If velocity is weighted above
position, moving costs more than being wrong, and the drone crawls toward its target.

## 7. Verification script

Needs `numpy` and `scipy`. Edit `mass`, `ctrl_freq`, `q`, `r`.

```python
import numpy as np
from scipy.linalg import expm, solve_discrete_are

g, mass, ctrl_freq = 9.81, 2.66, 10.0
q = [1, 1, 1, 1.5, 1.5, 1.5, 2, 2, 1]      # Q_MPC_diagonal
r = [0.5, 2, 2, 1]                          # R_MPC_diagonal
T_delay = 0.105    # one control period (1/ctrl_freq) + mean MPC solve time; see section 3

T = 1.0 / ctrl_freq
Ac = np.zeros((9, 9)); Ac[0:3, 3:6] = np.eye(3)
Ac[3:6, 6:9] = g * np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 0]])   # equilibrium yaw = 0
Bc = np.zeros((9, 4)); Bc[6:9, 1:4] = np.eye(3); Bc[5, 0] = 1.0 / mass

Ad = expm(Ac * T)                                   # ZOH, as params_loader.cpp does
n = 200
I = np.eye(9) + expm(Ac * T)
for j in range(1, n):
    I += 2.0 * expm(Ac * (T * j / n))
Bd = (I * T / (2.0 * n)) @ Bc

P = solve_discrete_are(Ad, Bd, np.diag(q), np.diag(r))
K = np.linalg.solve(np.diag(r) + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
s = np.log(np.linalg.eigvals(Ad - Bd @ K).astype(complex)) / T   # discrete -> continuous

dom = min([v for v in s if abs(v.real) > 1e-6], key=lambda v: abs(v.real))
print(f"wn={abs(dom):.3f}  zeta={-dom.real/abs(dom):.3f}  "
      f"t_s(2%)={4.0/abs(dom.real):.2f}s  wn*T_delay={abs(dom)*T_delay:.2f}")
# wn*T_delay is the section-3 delay-margin check: <= 0.30 conservative, <= 0.52 aggressive
```

The MPC is not an LQR, but with a long horizon and no active constraints it converges to one, so
these poles are the right first-order model of how it will behave.

## 8. Worked example — x500 (m = 2.66 kg, 10 Hz)

With `Q_MPC = [1,1,1, 1.5,1.5,1.5, 2,2,1]` and `R_MPC = [0.5, 2, 2, 1]`:

```
vertical    ω = (q_z / (r_T·m²))^(1/4)  = (1 / (0.5 · 7.08))^(1/4) = 0.729   |Re| = 0.516  <- slowest
yaw         ω = (q_yaw / r_wz)^(1/2)    = (1 / 1)^(1/2)            = 1.000   |Re| = 1.000
horizontal  ω = (q_x·g² / r_wy)^(1/6)   = (1 · 96.2 / 2)^(1/6)     = 1.907   |Re| = 0.954
```

Numerical DARE agrees: `ω_n = 0.729, ζ = 0.836, t_s = 6.56 s`. **The vertical (thrust) axis is the
bottleneck on this airframe, not the horizontal one** — so the lever is `q_z` or `r_T`, and raising
the horizontal position weight achieves nothing.

Raising all three position weights together, verified against the DARE:

| `q_pos` | `ω_n` | `ζ` | `t_s` | binding axis |
|---|---|---|---|---|
| 1 | 0.729 | 0.836 | 6.56 s | vertical |
| 4 | 1.031 | 0.774 | 5.01 s | vertical |
| 8 | 1.226 | 0.755 | 4.32 s | vertical |
| 16 | 1.000 | 1.000 | 4.00 s | **yaw** — see note below |

Exactly the fourth-root scaling §4 predicts.

**Reading the last row.** `ω_n` *falls* from 1.226 to 1.000, which looks like the weight increase made
things worse. It did not — `t_s` still improves, 4.32 s → 4.00 s. What changed is *which pole is
dominant*. Raising `q_pos` sped the vertical axis up until it passed yaw, so yaw became the slowest
axis and `ω_n` now reports the yaw pole instead of the vertical one. Past this point `q_pos` is the
wrong lever entirely: `q_yaw`/`r_wz` set the bottleneck. This is the §4 warning about the binding
axis switching mid-tune, seen in the numbers.

Note the whole range buys only 6.56 s → 4.00 s from a 16× weight change. Historically this system was
**delay-limited rather than weight-limited**, which is why the solver work was prioritised first. That
work is now done (§3) and the ceiling has moved out to 2.86 rad/s, so weights are the live lever.

## 9. The second weight set: `Q_LQR` / `R_LQR`

### 9.1 What it controls

There are two weight sets and they do different jobs:

| set | consumed by | effect |
|---|---|---|
| `Q_MPC` / `R_MPC` | the MPC **stage cost** (`MPCCasadi::getStageCost`) | the trajectory the MPC actually chooses (sections 1-8) |
| `Q_LQR` / `R_LQR` | `solveLQR` -> `P`, `K` (in `computeMPCParams`, `params_loader.cpp`) | terminal cost, terminal-set constraint, DSM Lyapunov function |

> `K` is *also* read by `MPCCasadi::POSS` (warm start), but POSS is currently **dead code** — the live
> initial guess is constant `x0` with zero inputs. So warm start is not a consumer of `Q_LQR`/`R_LQR`
> today. See TODO.md §17 if that changes.

`P` is the solution of the Riccati equation for `(Q_LQR, R_LQR)`, and `K` is the matching gain from
the **same call**. `P` is a *Lyapunov matrix* for the closed loop `Acl = A - B*K`: a positive-definite
matrix whose quadratic form `F(x) = x' P x` is guaranteed to shrink as the state evolves. Geometrically
`F` is a bowl centred on the reference; the state slides down it.

`P` then does three jobs, and they do **not** all need the same strength:

| role | where | requirement on `P` |
|---|---|---|
| terminal **cost** | added inline in `MPCCasadi::buildSolver` (`cost += eN' P eN`) | **strong** — see 9.2 |
| terminal **set** `{x : x'Px <= c}` | also inline in `buildSolver` (`lyapunov_threshold_sym - eN' P eN >= 0`) | weak — only `P > 0` and `Acl' P Acl - P < 0` |
| **DSM / governor** certificate | `DSM::getLyapunovValue`, `DSM::lyapunovThreshold` | weak — same as above |

Only the cost role needs the strong condition. That is why a wrong `Q_LQR` degrades *performance*
without endangering the safety layer.

### 9.2 The requirement, and why "decreasing" is not enough

For the terminal cost to be valid, at every state in the terminal set, one step under the terminal
controller `u = -K*x` must satisfy:

```
F(x+) - F(x)  <=  -l(x, u)          where  l(x, u) = x' Q_MPC x + u' R_MPC u
                                    and    x+ = (A - B*K) x
```

Read it as: **each step, the Lyapunov value must fall by at least that step's stage cost.**

This is stricter than "`F` decreases". `F` decreasing only needs the right-hand side to be negative;
this needs the drop to be *large enough to pay the bill*. A shallow bowl still slides downhill, just
not fast enough to cover what the stage cost charges.

**Why that is the right requirement.** Sum the inequality over every step from `N` to infinity. The
`F` terms cancel in pairs (it telescopes), and `F -> 0` at the reference, leaving:

```
F(x_N)  >=  sum of all stage costs after the horizon ends
```

So `F(x_N)` is the **budget the MPC sets aside** to pay for everything beyond its horizon. Too small a
budget and the MPC under-prices ending in that state, so it stops short and behaves myopically. Too
large is merely conservative — it over-reserves and drives harder toward the reference.

**A bigger `P` does not slow the decrease.** Scaling `P` scales `F` *and* its per-step drop equally;
the decay rate is set by `K` (the dynamics), not by `P`'s magnitude. So a bigger `P` gives a *steeper*
descent, not a flatter one. There is no tension between "must decrease" and "must be big enough".

**The config-level test.** Because `P` solves the Riccati equation for `(Q_LQR, R_LQR)`, the left side
above equals exactly `-(Q_LQR + K' R_LQR K)`. Substituting, the condition becomes:

```
Q_MPC + K' R_MPC K  <=  Q_LQR + K' R_LQR K
```

and a sufficient version you can check by eye, no matrices needed:

```
Q_MPC[i] <= Q_LQR[i]   for every i        and        R_MPC[j] <= R_LQR[j]   for every j
```

### 9.3 Worked example — the same 1 m east error, at rest

Stage cost is always `Q_MPC`/`R_MPC`. Only the terminal weights differ between rows.

| | `F(x)` | `F(x+)` | drop | stage cost owed | true tail cost | verdict |
|---|---|---|---|---|---|---|
| **(a)** current: `Q_LQR < Q_MPC` | 11.497 | 9.992 | 1.505 | 5.040 | 22.737 | **FAILS** both |
| **(b)** `Q_LQR = Q_MPC`, `R_LQR = R_MPC` | 17.665 | 16.057 | **1.608** | **1.608** | **17.665** | exact, equality |
| **(c)** `Q_LQR`,`R_LQR` scaled by `alpha = 8` | 91.975 | 79.935 | 12.040 | 5.040 | 22.737 | valid, 4x conservative |

Row (a) *does* decrease (11.497 -> 9.992) — it just drops 1.505 when it owes 5.040. Decreasing, but
insolvent.

Row (b) is exact in two senses simultaneously: the drop equals the owed cost to four decimals, and
`F(x)` equals the true tail cost to four decimals. Both follow from the Riccati identity — when `P`
solves the equation for the same weights as the stage cost, `x'Px` *is* the exact infinite-horizon
cost from `x` onward, and the per-step decrease *is* the stage cost.

Row (c) over-reserves (91.975 against a true tail of 22.737) but leaves `K` and the terminal set
untouched.

**Watch `K`, not just `F`.** Row (b) commands `-0.5516 rad/s` of pitch rate where (a) and (c) command
`-1.4212` — 2.6x gentler, because (b) inherits `R_MPC`'s heavy rate penalty. Changing `Q_LQR`/`R_LQR`
shape changes the terminal controller and the terminal-set geometry, not only the cost.

### 9.4 How to choose `Q_LQR` / `R_LQR`

**Option 1 — scale, keeping your shape (recommended).** Multiply `Q_LQR` *and* `R_LQR` by a common
factor `alpha`. Verified effects on the x500 model:

| quantity | effect |
|---|---|
| `P` | scaled by exactly `alpha` (relative error 1e-14) |
| `K` | **unchanged** (1e-14) |
| terminal **set** | **unchanged** — for a constraint `c'x <= d`, `DSM::lyapunovThreshold` returns `gamma = (d - c'x_ref)^2 / (c' P^-1 c)`. The numerator does not involve `P`, and `P^-1` scales by `1/alpha`, so `gamma` scales by `alpha` — the same factor as `x'Px`, leaving the sublevel set `{x : x'Px <= gamma}` identical |
| DSM comparisons | unchanged — value and thresholds both scale |
| terminal **cost** | scaled by `alpha` — the one thing that needed fixing |

So `alpha` is a pure terminal-cost knob with no side effects, and no code change. The **shape** (ratios)
of `Q_LQR`/`R_LQR` remains yours to tune per drone; the **scale** satisfies the inequality.

Sufficient `alpha`, no eigenvalue computation needed:

```
alpha >= max( max_i Q_MPC[i]/Q_LQR[i] ,  max_j R_MPC[j]/R_LQR[j] )
```

x500: `Q` ratios `[1,1,1,3,3,3,2,2,1]` -> 3; `R` ratios `[2,8,8,4]` -> 8; so **`alpha = 8`**.
(Exact minimum from the eigenvalue test is 7.5, so the simple rule costs little.)
Applied: `Q_LQR = [8,8,8,4,4,4,8,8,8]`, `R_LQR = [2,2,2,2]`.

**Option 2 — per-entry, to cut conservatism.** Uniform scaling over-reserves because it applies the
worst entry's factor to everything. Raise each entry only as far as it needs: here the `R` rate
channels bind at 8x while the `Q` entries need only 3x. Re-check with the eigenvalue test afterwards,
since `K` shifts when the shape changes.

**Option 3 — `Q_LQR = Q_MPC`, `R_LQR = R_MPC` (textbook).** Satisfies the condition with equality and
gives the tightest valid terminal cost. But it changes `K`, and `det(P)^(1/9)` rises 2.51x, i.e. the
terminal set shrinks by that factor per axis, making it harder to reach within `N` steps. It also
discards the per-drone terminal-set tuning that is the point of having two sets.

### 9.5 Direction to remember

```
Q_LQR LARGER  than Q_MPC  ->  P larger   ->  steeper bowl  ->  drop covers the stage cost   CORRECT
Q_LQR SMALLER than Q_MPC  ->  P smaller  ->  shallow bowl  ->  drop cannot pay              current x500
```

Larger is the safe direction. The failure mode of "too large" is conservatism; the failure mode of
"too small" is a myopic MPC that stops short of its target.

### 9.6 Invariants to preserve

- **`P` and `K` must come from the same Riccati solve.** The whole guarantee rests on the identity
  `Acl' P Acl - P == -(Q_LQR + K' R_LQR K)`, which only holds for a matched pair. `params_loader.cpp`
  gets this right with a single `std::tie(P_matrices_[i], K_matrices_[i]) = solveLQR(...)`. Keep it
  that way; a `P` from one solve with a `K` from another voids all three roles in 9.1.
- **Re-run the check after any weight change**, on either set. The condition couples them, so editing
  `Q_MPC` alone can invalidate a previously-valid `Q_LQR`.

## 10. Pitfalls

- **Do not tune against exploration logs.** Two runs of an identical binary differed 8.5× on the
  same counter. Use a deterministic test: fixed start, commanded step, measure rise/overshoot/settle.
- **Fix latency before raising gains.** Tuning around a slow solver bakes the latency into the
  weights permanently, and the symptom (sluggish, then oscillatory) looks like a weight problem.
  *Status: done for the x500 — see §3. Re-check `T_delay` before trusting these ceilings on any
  other airframe, or after any change to `ctrl_freq`, `N`, or the solver.*
- **Re-check the binding axis after every change.** The three exponents (1/4, 1/2, 1/6) mean the
  ordering is not stable across the tuning range.
- **Only ratios matter.** Scaling all of `Q` and `R` together changes nothing.
