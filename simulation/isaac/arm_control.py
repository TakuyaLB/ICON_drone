"""Torque-limited arm drive commands and an explicitly requested motion demo."""

import math


class ArmDriver:
    def __init__(self, vehicle, arm, demo=False):
        from omni.isaac.dynamic_control import _dynamic_control

        self.dc = vehicle.get_dc_interface()
        self.articulation = self.dc.get_articulation(vehicle.prim_path)
        root = self.dc.get_articulation_root_body(self.articulation)
        if self.dc.get_rigid_body_path(root) != vehicle.asset_prim_path + "/body":
            raise RuntimeError("The arm articulation must be rooted at the drone body")
        self.handles = [self.dc.find_articulation_dof(self.articulation, name) for name in arm["joint_names"]]
        if any(h == _dynamic_control.INVALID_HANDLE for h in self.handles):
            raise RuntimeError("The arm articulation is missing an expected joint")
        self.joints = arm["configuration"]["joints"]
        self.initial = list(arm["initial_positions"])
        self.targets = list(self.initial)
        self.requested = list(self.initial)
        self.demo = demo
        self.phase_time = 0.0
        self.active = False
        self.minimum = [float("inf")] * 3
        self.maximum = [-float("inf")] * 3
        self.maximum_speed = [0.0] * 3
        self.maximum_error = [0.0] * 3
        self.samples = 0
        self.positions = list(self.initial)

    def set_targets(self, targets):
        if len(targets) != 3 or not all(math.isfinite(v) for v in targets):
            raise ValueError("Arm targets must contain three finite angles in radians")
        self.requested = [max(j["lower_limit_rad"], min(q, j["upper_limit_rad"])) for q, j in zip(targets, self.joints)]

    def update(self, dt, altitude):
        # The optional demonstration begins only well clear of the ground.
        # Return toward the horizontal landing pose when descending below 0.8 m.
        if self.demo:
            if altitude > 1.0:
                self.active = True
            elif altitude < 0.8:
                self.active = False
                self.phase_time = 0.0
            if self.active:
                self.phase_time += dt
                fraction = 0.5 * (1-math.cos(2*math.pi*self.phase_time/6.0))
                self.set_targets([q + amplitude*fraction for q, amplitude in zip(self.initial, [.18, -.32, .14])])
            else:
                self.set_targets(self.initial)
        self.dc.wake_up_articulation(self.articulation)
        for i, (handle, desired, joint) in enumerate(zip(self.handles, self.requested, self.joints)):
            step = joint["max_velocity_rad_s"] * dt
            self.targets[i] += max(-step, min(step, desired-self.targets[i]))
            # Targets, not joint-state teleportation: PhysX integrates the
            # finite-torque drives and their reactions on the drone.
            self.dc.set_dof_position_target(handle, self.targets[i])
            position = float(self.dc.get_dof_position(handle))
            velocity = float(self.dc.get_dof_velocity(handle))
            if not math.isfinite(position) or not math.isfinite(velocity):
                raise RuntimeError("Nonfinite arm state")
            self.positions[i] = position
            self.minimum[i] = min(self.minimum[i], position)
            self.maximum[i] = max(self.maximum[i], position)
            self.maximum_speed[i] = max(self.maximum_speed[i], abs(velocity))
            self.maximum_error[i] = max(self.maximum_error[i], abs(position-self.targets[i]))
        self.samples += 1

    def summary(self):
        return {
            "samples": self.samples, "motion_demo_enabled": self.demo,
            "joint_min_rad": self.minimum if self.samples else None,
            "joint_max_rad": self.maximum if self.samples else None,
            "max_joint_speed_rad_s": self.maximum_speed,
            "max_tracking_error_rad": self.maximum_error,
            "final_positions_rad": self.positions,
        }
