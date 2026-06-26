#!/usr/bin/env python3
"""
max_thrust calibrator — measures the controller's `max_thrust` from a real hover,
so you don't have to guess/bracket it by trial and error.

WHY: `max_thrust` (in crazyflie.yaml) sets the thrust→PWM scale. Wrong value → the drone
hovers with an altitude droop, or over-thrusts. This tool reads the correct value off a
real hover. It's calibrated for SIM separately from HARDWARE (real motors differ).

HOW TO USE (step by step)
  1. Launch and take off in controller_manager / low-level mode (use_high_level_control:
     false — that's the mode `max_thrust` affects):
        ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=sim_crazyflie
        ros2 service call /crazyflie_0/icon_takeoff std_srvs/srv/Trigger
  2. Once the drone is HOVERING (holding altitude), run this in a second terminal:
        # simulation:
        python3 src/icon_launch/scripts/max_thrust_calibrator.py
        # real hardware (only the odom topic differs):
        python3 src/icon_launch/scripts/max_thrust_calibrator.py --odom-topic /crazyflie_0/odom
  3. It prints e.g. `==> max_thrust = 0.4417 N` once it sees a stable hover. Put that
     number into `max_thrust:` in crazyflie.yaml. Ctrl-C to stop.
  (Changed the deck config? pass `--mass <kg>` to match crazyflie.yaml's mass build-up.)

Principle (no firmware modelling needed): at any steady hover the produced thrust
must equal weight, so the thrust the controller commands settles at the drone's
true hover value `P_hover`. cf_command_node publishes that command as `linear.z`
on /<cf_name>/cmd_vel_legacy on a 0..60000 scale
(thrust_pwm = (thrust_deviation + mass*g)/max_thrust * 60000). At a steady hover the drone
must hold its weight, so the COMMANDED hover PWM (P_hover) equals the drone's PHYSICAL hover
PWM — a constant set by the real motor curve, NOT by max_thrust. So:

    max_thrust = agent_mass * g * 60000 / P_hover

is the value that makes the controller hover with zero altitude error.

This is a CLOSED-LOOP measurement (the drone is actively stabilised throughout), so it is safe
to reuse on hardware — it never commands a raw throttle. WHY a wrong-but-flying max_thrust does
NOT bias the answer: the altitude droop/overshoot self-adjusts so the commanded hover PWM always
lands on the physical hover PWM, which is what we read.

CAVEAT — this is a REFINER, not a cold start. The drone must ALREADY be able to hover. If max_thrust
is so wrong the drone won't lift off (too HIGH → tiny commanded PWM, sits on the ground) or saturates
and destabilises (too LOW → PWM pinned at 60000, over-thrusts), there is no hover to sample — the
--thrust-floor guard correctly skips the on-ground PWM, so you get nothing. Get a rough FLYING value
first (≈0.5, or bracket it by relaunch), then run this to nail the exact number.

It waits for a stable hover (|vz| under `--vz-thresh` for `--settle` seconds), averages
the commanded thrust over that window, prints the implied max_thrust, and keeps refining
as long as it runs (Ctrl-C to stop).
"""
import argparse
import collections

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

G = 9.81


class MaxThrustCalibrator(Node):
    def __init__(self, args):
        super().__init__("max_thrust_calibrator")
        self.mass = args.mass
        self.vz_thresh = args.vz_thresh
        self.settle = args.settle
        self.thrust_floor = args.thrust_floor

        # rolling window of (stamp_sec, thrust_pwm) while airborne + steady
        self.window = collections.deque()
        self.last_thrust = 0.0
        self.steady_since = None  # ros time (sec) when the drone last became steady

        self.create_subscription(
            Twist, f"/{args.cf_name}/cmd_vel_legacy", self._on_cmd, 10)
        self.create_subscription(
            Odometry, args.odom_topic, self._on_odom, 10)

        self.get_logger().info(
            f"calibrator up: cf={args.cf_name} mass={self.mass:.4f}kg "
            f"odom={args.odom_topic} | waiting for a stable hover "
            f"(|vz|<{self.vz_thresh} m/s for {self.settle}s)...")

    def _on_cmd(self, msg: Twist):
        self.last_thrust = msg.linear.z

    def _on_odom(self, msg: Odometry):
        vz = msg.twist.twist.linear.z
        now = self.get_clock().now().nanoseconds * 1e-9
        airborne = self.last_thrust >= self.thrust_floor
        steady = airborne and abs(vz) < self.vz_thresh

        if not steady:
            self.window.clear()
            self.steady_since = None
            return

        if self.steady_since is None:
            self.steady_since = now
        self.window.append((now, self.last_thrust))
        # drop samples older than the settle horizon
        while self.window and now - self.window[0][0] > self.settle:
            self.window.popleft()

        if now - self.steady_since >= self.settle and self.window:
            p_hover = sum(t for _, t in self.window) / len(self.window)
            if p_hover <= 0:
                return
            max_thrust = self.mass * G * 60000.0 / p_hover
            self.get_logger().info(
                f"STEADY HOVER  P_hover={p_hover:7.1f} (linear.z, /60000)  vz={vz:+.3f}  "
                f"==>  max_thrust = {max_thrust:.4f} N")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cf-name", default="crazyflie_0")
    ap.add_argument("--odom-topic", default="/model/crazyflie_0/odometry")
    ap.add_argument("--mass", type=float, default=0.0329,
                    help="agent_mass in kg (bare+decks); must match crazyflie.yaml")
    ap.add_argument("--vz-thresh", type=float, default=0.05,
                    help="max |vertical velocity| (m/s) to count as steady")
    ap.add_argument("--settle", type=float, default=2.0,
                    help="seconds of continuous steadiness before reporting")
    ap.add_argument("--thrust-floor", type=float, default=1000.0,
                    help="min linear.z to consider the drone airborne (skip idle)")
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = MaxThrustCalibrator(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
