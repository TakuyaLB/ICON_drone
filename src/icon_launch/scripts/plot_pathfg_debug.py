#!/usr/bin/env python3
"""
Plot PathFG performance from a /pathfg/debug rosbag — simulation or hardware.

7-row stacked layout, following the paper (Matlab_quadSim/plot/plotGraphSingleN.m) but
splitting the attitude panel in two: roll/pitch are bounded, yaw is not, so they get
separate axes.
  1. tracking error ||x - x_s|| (left axis) + path completion % (right axis)
  2. speed ||p_dot||
  3. roll & pitch (bounded)
  4. yaw (unconstrained)
  5. total thrust
  6. angular speed (omega_x, omega_y, omega_z)
  7. compute time [s] (PathFG+MPC, PathFG)
Cruise framing: because the run is receding-horizon (the local target re-latches each
segment), e and s are sawtooth, not the single monotone decay of the MATLAB figure.

Recording is automatic when record_bag is true in shared_params.yaml; bags land in
~/.ros/bags/icon_<timestamp>. To plot the run you just flew:

    ros2 run icon_launch plot_pathfg_debug.py

With no bag argument it picks the most recent bag in ~/.ros/bags. Pass a folder to plot an
older run, --range to plot only part of it, and --out to name the figure:

    ros2 run icon_launch plot_pathfg_debug.py ~/.ros/bags/icon_2026-07-11-22-27-25 \\
        --range 0.1 0.4 --out fig.pdf

The message is a std_msgs/Float64MultiArray, 28 doubles per control cycle (see
TopicManager::publishDebug). Note the hover path publishes it too, with the hover
reference in place of the governor reference:
    [0]     t (s, ROS clock: sim time in Gazebo, wall clock on hardware)
    [1]     e = ||x - x_ref||, over the full 9-D state, not just position
    [2]     path completion (%), i.e. governor s scaled to 0-100
    [3:12]  x     = (px,py,pz, vx,vy,vz, roll,pitch,yaw)
    [12:21] x_ref (same order)
    [21]    thrust (deviation T - mg; the plot adds mg back for total thrust)
    [22:25] omega (x,y,z)
    [25]    t_governor (ms)
    [26]    t_mpc (ms)
    [27]    t_total (ms; whole control cycle up to the viz section)
"""

import argparse
import os
import sys

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.ticker import FormatStrFormatter

# ---------------------------------------------------------------------------
# CONFIG — x500 defaults. These are only a FALLBACK: at runtime the mass,
# horizon N, and bounds are read from the drone YAML (see load_config / --config)
# so the plot always matches the config the controller actually ran with.
# ---------------------------------------------------------------------------
MASS = 2.66  # agent_mass (kg)
G = 9.81
N_HORIZON = 10  # MPC prediction horizon (x500_depth.yaml: N)


# Drone YAML read by default (mass, N, and the state/input bounds live here). The layout
# differs between running from source (scripts/../config) and from the colcon install
# (lib/icon_launch/ alongside share/icon_launch/config), so try both. Falling back to the
# script's built-in defaults would silently draw the wrong constraint lines.
def _find_config(name="x500_depth.yaml"):
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, "..", "config", name),  # source tree
        os.path.join(
            here, "..", "..", "share", "icon_launch", "config", name
        ),  # installed
    ]
    for path in candidates:
        if os.path.isfile(path):
            return os.path.normpath(path)
    return os.path.normpath(candidates[0])  # report the source path in the warning


DEFAULT_CONFIG = _find_config()

# ctrl_cmd publishes the thrust DEVIATION (T - mg, ~0 at hover). Show the actual
# total thrust T = deviation + mg (the paper's "Total Thrust [N]" panel).
# Set False to plot the deviation (T - mg) instead.
PLOT_ABSOLUTE_THRUST = True

# Constraint limits (x500_depth.yaml) for the dotted bound lines.
CTRL_MIN = [-25.30, -3.14, -3.14, -1.0]  # (thrust-mg, wx, wy, wz)
CTRL_MAX = [8.892, 3.14, 3.14, 1.0]
STATE_MAX = [7.5, 6.0, 3.0, 2.0, 2.0, 2.0, 0.5, 0.5, 20.0]  # state_min = -state_max

# --- styling to match the paper figure (plotGraphSingleN.m) ---
COLORS = [
    "#0072BD",
    "#ffA500",
    "#77AC30",
]  # primary blue, secondary orange, third green
LINE_WIDTH = 3
FONT_SIZE = 16
LEGEND_FONT_SIZE = 14  # smaller than body text for the in-panel legends

# Legend spacing, in font-size units (so they scale with LEGEND_FONT_SIZE).
LEGEND_HANDLE_LEN = 1.0  # length of the colour swatch before each label (default 2.0)
LEGEND_HANDLE_PAD = 0.6  # gap between that swatch and its label (default 0.8)
LEGEND_COL_SPACING = 1.2  # gap between columns, for the ncol=3 legends (default 2.0)
LEGEND_LABEL_SPACING = 0.4  # vertical gap between rows (default 0.5)

# Decimal places on the y tick labels, one entry per panel (top to bottom). Compute time
# runs 0.01-0.08 s, so 1 decimal would round every tick to 0.0 and flatten the axis.
Y_DECIMALS = {
    "error": 1,  # 1. tracking error (left axis)
    "path": 0,  # 1. path completion % (right axis) — integers; 100.0 is just noise
    "speed": 1,  # 2.
    "roll_pitch": 1,  # 3.
    "yaw": 1,  # 4.
    "thrust": 1,  # 5.
    "omega": 1,  # 6. angular speed
    "compute": 2,  # 7. compute time [s]
}

# Y-axis range, per panel. Two ways to make room at the top for a legend:
#
#   Y_HEADROOM — fraction of the data range added above the data, keeping autoscale.
#                0.35 means the top of the axis sits 35% higher than the data needs.
#                Safe: a louder run just gets a taller axis, never clipped.
#
#   Y_LIM      — explicit (low, high), overriding both autoscale and headroom. Gives exact
#                ticks, but it is FIXED: a run with larger attitudes than this one will be
#                silently CLIPPED, and the plot will quietly lie. Use only for final figures
#                where you know the data range.
#
# Prefer Y_HEADROOM. Reach for Y_LIM when you need a specific tick, e.g. attitudes ending at
# 3.0 rather than 2.5.
Y_HEADROOM = {
    "error": 0.30,  # 1. legend
    "path": 0.0,  # 1. right axis: fixed 0-101 below, headroom not applied
    "speed": 0.0,  # 2. no legend
    "roll_pitch": 0.0,  # 3. legend
    "yaw": 0.0,  # 4. no legend
    "thrust": 0.10,  # 5. no legend
    "omega": 0.0,  # 6. legend
    "compute": 0.6,  # 7. legend
}
Y_LIM = {
    "error": None,
    "speed": None,
    "roll_pitch": None,  # e.g. (-0.7, 0.7) to force a tick past the +/-0.5 bound
    "yaw": None,
    "thrust": None,
    "omega": None,
    "compute": None,
}

# Legend placement, per panel. Only the four panels with legends appear here.
#   loc     — which legend corner is being positioned
#   anchor  — where that corner goes, in axes fractions: (1.0, 1.0) is the panel's top-right.
#             x > 1.0 pushes right (past the axis), x < 1.0 pulls left; same for y.
#             Set to None to let matplotlib place it with the default padding.
#   ncol    — entries per row; more columns = wider and shorter
# Panel 1 has the twin "Path [%]" axis just outside its right spine, so pushing its legend
# past x = 1.0 will collide with those tick labels.
LEGEND = {
    "error": {"loc": "upper right", "anchor": (1.023, 1.03), "ncol": 1},  # 1.
    "roll_pitch": {"loc": "upper right", "anchor": None, "ncol": 2},  # 3.
    "omega": {"loc": "upper right", "anchor": None, "ncol": 3},  # 6.
    "compute": {"loc": "upper right", "anchor": (1.003, 1.06), "ncol": 1},  # 7.
}


def add_legend(ax_, key, handles=None, labels=None):
    """Apply the LEGEND entry for `key`. Size comes from rcParams, so all four agree."""
    spec = LEGEND[key]
    kwargs = {"loc": spec["loc"], "ncol": spec["ncol"]}
    if spec["anchor"] is not None:
        kwargs["bbox_to_anchor"] = spec["anchor"]
    if handles is not None:
        return ax_.legend(handles, labels, **kwargs)
    return ax_.legend(**kwargs)


TOPIC = "/pathfg/debug"
N_COLS = 28

plt.rcParams.update(
    {
        "font.family": "serif",
        "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
        "mathtext.fontset": "stix",  # Times-like math, to match the paper's LaTeX
        "font.size": FONT_SIZE,
        "legend.fontsize": LEGEND_FONT_SIZE,  # all legends
        "legend.handlelength": LEGEND_HANDLE_LEN,
        "legend.handletextpad": LEGEND_HANDLE_PAD,
        "legend.columnspacing": LEGEND_COL_SPACING,
        "legend.labelspacing": LEGEND_LABEL_SPACING,
        "legend.frameon": False,
        "axes.linewidth": 0.8,
    }
)


def read_bag(path, topic, storage_id):
    """Read a /pathfg/debug rosbag into an (N, 28) array."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Float64MultiArray

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path, storage_id=storage_id),
        rosbag2_py.ConverterOptions("", ""),
    )
    rows = []
    while reader.has_next():
        tname, data, _ = reader.read_next()
        if tname == topic:
            msg = deserialize_message(data, Float64MultiArray)
            if len(msg.data) == N_COLS:
                rows.append(list(msg.data))
    if not rows:
        sys.exit(f"No '{topic}' messages with {N_COLS} fields found in {path}")
    return np.asarray(rows)


def load_config(path):
    """Read mass, horizon N, and the state/input bounds from the drone YAML.

    The YAML is flat (top-level keys). Returns only the keys that are present;
    a missing file or missing PyYAML returns {} so the caller falls back to the
    module defaults above.
    """
    try:
        import yaml

        with open(path) as f:
            cfg = yaml.safe_load(f) or {}
    except FileNotFoundError:
        print(f"[warn] config not found: {path}; using script defaults")
        return {}
    except Exception as exc:  # no PyYAML, parse error, ...
        print(f"[warn] could not read config {path}: {exc}; using script defaults")
        return {}
    keys = ("agent_mass", "N", "ctrl_input_min", "ctrl_input_max", "state_max")
    return {k: cfg[k] for k in keys if k in cfg}


def draw_bounds(ax, *yvals):
    """Dotted constraint lines (paper ConstantLine style), behind the data."""
    for y in yvals:
        ax.axhline(y, color="k", ls=":", lw=1.5, zorder=0)


BAG_ROOT = os.path.join(os.path.expanduser("~"), ".ros", "bags")


def latest_bag():
    """Most recently created bag under ~/.ros/bags — the run you just flew."""
    if not os.path.isdir(BAG_ROOT):
        raise SystemExit(
            f"no bag directory at {BAG_ROOT}; pass a bag folder explicitly"
        )
    bags = [
        os.path.join(BAG_ROOT, d)
        for d in os.listdir(BAG_ROOT)
        if os.path.isdir(os.path.join(BAG_ROOT, d))
    ]
    if not bags:
        raise SystemExit(f"no bags found in {BAG_ROOT}; pass a bag folder explicitly")
    # mtime is when the bag was RECORDED; ctime is when it appeared in this folder. A bag
    # copied in from elsewhere keeps its old mtime, so mtime alone would ignore it. Taking
    # the later of the two means "most recently recorded or added", which is what you want
    # in both cases.
    newest = max(bags, key=lambda b: max(os.path.getmtime(b), os.path.getctime(b)))
    print(f"[plot] using latest bag: {newest}")
    return newest


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "bag",
        nargs="?",
        help="rosbag2 folder (the directory, not the .db3 file). "
        f"Defaults to the most recent bag in {BAG_ROOT}.",
    )
    ap.add_argument("--topic", default=TOPIC)
    ap.add_argument("--storage", default="sqlite3", help="sqlite3 (default) or mcap")
    ap.add_argument(
        "--out",
        default="pathfg_gazebo_fig.pdf",
        help="output figure path (.pdf and .png are both written)",
    )
    ap.add_argument(
        "--range",
        nargs=2,
        type=float,
        metavar=("START", "END"),
        default=[0.0, 1.0],
        help="plot only this window of the flight, as fractions of the whole: "
        "e.g. --range 0.1 0.4 plots from 10%% to 40%%. "
        "(default: 0.0 1.0, the whole flight)",
    )
    ap.add_argument(
        "--config",
        default=DEFAULT_CONFIG,
        help="drone YAML to read N, mass, and bounds from "
        "(default: icon_launch/config/x500_depth.yaml); "
        "pass '' to use the script's built-in defaults",
    )
    args = ap.parse_args()
    if not args.bag:
        args.bag = latest_bag()

    # Resolve mass, horizon, and bounds from the YAML, falling back to defaults.
    cfg = load_config(args.config) if args.config else {}
    mass = cfg.get("agent_mass", MASS)
    n_horizon = cfg.get("N", N_HORIZON)
    ctrl_min = cfg.get("ctrl_input_min", CTRL_MIN)
    ctrl_max = cfg.get("ctrl_input_max", CTRL_MAX)
    state_max = cfg.get("state_max", STATE_MAX)

    d = read_bag(args.bag, args.topic, args.storage)
    t0 = d[
        0, 0
    ]  # flight start — the x-axis stays absolute flight time even when windowed
    lo, hi = args.range
    if not 0.0 <= lo < hi <= 1.0:
        sys.exit(f"--range must satisfy 0 <= START < END <= 1 (got {lo} {hi})")
    if (lo, hi) != (0.0, 1.0):
        n_all = len(d)
        d = d[int(n_all * lo) : int(n_all * hi)]
        if len(d) < 2:
            sys.exit(
                f"--range {lo} {hi} selects {len(d)} of {n_all} samples; widen the range"
            )
        print(f"[plot] window {lo:.0%}–{hi:.0%}: {len(d)} of {n_all} samples")
    t = d[:, 0] - t0  # flight time (s)
    e = d[:, 1]
    s = d[:, 2]
    x = d[:, 3:12]  # state
    vel = x[:, 3:6]
    att = x[:, 6:9]
    thrust = d[:, 21] + (mass * G if PLOT_ABSOLUTE_THRUST else 0.0)
    omega = d[:, 22:25]
    t_gov, t_mpc, t_tot = d[:, 25], d[:, 26], d[:, 27]

    speed = np.sqrt(np.sum(vel**2, axis=1))  # ||p_dot||
    pathfg = t_gov / 1000.0  # ms -> s
    pathfg_mpc = (t_gov + t_mpc) / 1000.0

    # 7-row stacked layout: as the paper (plotGraphSingleN.m) but with roll/pitch and
    # yaw on separate axes (roll/pitch are bounded, yaw is not).
    fig, ax = plt.subplots(7, 1, figsize=(9.5, 11.7), sharex=True)

    # 1) tracking error (left) + path completion % (right)
    ax[0].plot(t, e, color=COLORS[0], lw=LINE_WIDTH, label=r"$\|x-\tilde{x}_s\|$")
    ax[0].set_ylabel("Error")
    axr = ax[0].twinx()
    axr.plot(t, s, color=COLORS[1], lw=LINE_WIDTH, label=r"$s$")
    axr.set_ylabel("Path [%]")
    axr.set_ylim(0, 101)
    lines = ax[0].get_lines() + axr.get_lines()
    add_legend(ax[0], "error", lines, [ln.get_label() for ln in lines])

    # 2) speed = ||p_dot||  (bound = ||vel limits||)
    ax[1].plot(t, speed, color=COLORS[0], lw=LINE_WIDTH)
    ax[1].set_ylabel("Speed [m/s]")
    draw_bounds(ax[1], np.linalg.norm(state_max[3:6]))

    # 3) roll & pitch — bounded by +/-state_max[6]
    for i, lbl in enumerate(["roll", "pitch"]):
        ax[2].plot(t, att[:, i], color=COLORS[i], lw=LINE_WIDTH, label=lbl)
    ax[2].set_ylabel("Roll & Pitch\n [rad]")
    add_legend(ax[2], "roll_pitch")
    draw_bounds(ax[2], state_max[6], -state_max[6])

    # 4) yaw — unconstrained, so no bound lines (single line, no legend needed)
    ax[3].plot(t, att[:, 2], color=COLORS[0], lw=LINE_WIDTH)
    ax[3].set_ylabel("Yaw [rad]")

    # 5) total thrust (= deviation + mg)
    ax[4].plot(t, thrust, color=COLORS[0], lw=LINE_WIDTH)
    ax[4].set_ylabel(
        "Total\n Thrust [N]" if PLOT_ABSOLUTE_THRUST else r"Thrust $T-mg$ [N]"
    )
    toff = mass * G if PLOT_ABSOLUTE_THRUST else 0.0
    draw_bounds(
        ax[4], toff + ctrl_max[0]
    )  # upper bound only; lower (~0.8 N) is too low to be useful

    # 6) angular speed (body rates; both omega_xy and omega_z limits)
    for i, lbl in enumerate([r"$\omega_x$", r"$\omega_y$", r"$\omega_z$"]):
        ax[5].plot(t, omega[:, i], color=COLORS[i], lw=LINE_WIDTH, label=lbl)
    ax[5].set_ylabel("Angular\nSpeed [rad/s]")
    add_legend(ax[5], "omega")
    # omega_xy limits (+/-3.14) only. The tighter omega_z pair (+/-1.0) is commented
    # out: four dotted lines in one panel read as clutter. Restore by putting
    # ctrl_max[3], ctrl_min[3] back into the call.
    draw_bounds(ax[5], ctrl_max[1], ctrl_min[1])  # , ctrl_max[3], ctrl_min[3]

    # 7) compute time [s]: PathFG+MPC and PathFG
    ax[6].plot(
        t,
        pathfg_mpc,
        color=COLORS[1],
        lw=LINE_WIDTH,
        label=rf"PathFG+MPC ($N{{=}}{n_horizon}$)",
    )
    ax[6].plot(
        t,
        pathfg,
        color=COLORS[0],
        lw=LINE_WIDTH,
        label=rf"PathFG ($N{{=}}{n_horizon}$)",
    )
    ax[6].set_ylabel("Compute\n Time [s]")
    ax[6].set_xlabel("Time [s]")
    add_legend(ax[6], "compute")

    ax[-1].set_xlim(t[0], t[-1])

    panel_keys = ["error", "speed", "roll_pitch", "yaw", "thrust", "omega", "compute"]

    # Y range, then tick decimals. Range first: changing the limits re-picks the ticks, so
    # the formatter has to be applied to the final set. axr is the twin % axis on panel 1,
    # so it is not in ax[] and is handled separately (its 0-101 range is already fixed).
    for a, key in zip(ax, panel_keys):
        if Y_LIM[key] is not None:
            a.set_ylim(*Y_LIM[key])
        elif Y_HEADROOM[key]:
            lo, hi = a.get_ylim()  # autoscaled, and includes the dotted bound lines
            a.set_ylim(lo, lo + (hi - lo) * (1.0 + Y_HEADROOM[key]))

    for a, key in zip(ax, panel_keys):
        a.yaxis.set_major_formatter(FormatStrFormatter(f"%.{Y_DECIMALS[key]}f"))
    axr.yaxis.set_major_formatter(FormatStrFormatter(f"%.{Y_DECIMALS['path']}f"))

    # Labels differ in width and line count, so without this they sit at different
    # distances from the axis and the left column looks ragged.
    fig.align_ylabels(ax)
    fig.tight_layout()
    png = args.out.rsplit(".", 1)[0] + ".png"
    fig.savefig(args.out)
    fig.savefig(png, dpi=150)
    print(
        f"Wrote {args.out} and {png}  ({len(t)} cycles, "
        f"{t[-1] - t[0]:.1f}s span, N={n_horizon}, mass={mass} kg, mean "
        f"PathFG+MPC compute {pathfg_mpc.mean() * 1000:.2f} ms)"
    )


if __name__ == "__main__":
    main()
