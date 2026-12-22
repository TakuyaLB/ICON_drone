"""CPU checks for motor response, physical thrust trim, and PX4 frame mapping."""

import math
import unittest

from simulation.isaac.dynamics import GRAVITY, RotorDynamics, px4_environment


def x500_spec():
    positions = [
        [0.174, -0.174, 0.06],
        [-0.174, 0.174, 0.06],
        [0.174, 0.174, 0.06],
        [-0.174, -0.174, 0.06],
    ]
    return {
        "total_mass": 2.225307692307692,
        "rotors": [
            {
                "index": index,
                "position": positions[index],
                "turning_direction": "ccw" if index < 2 else "cw",
                "thrust_coefficient": 8.54858e-6,
                "moment_constant": 0.016,
                "max_velocity": 1000.0,
                "time_constant_up": 0.0125,
                "time_constant_down": 0.025,
            }
            for index in range(4)
        ],
    }


class RotorDynamicsTests(unittest.TestCase):
    def setUp(self):
        self.spec = x500_spec()
        self.model = RotorDynamics(self.spec["rotors"])

    def test_response_is_independent_of_physics_step_subdivision(self):
        self.model.set_input_reference([900.0] * 4)
        whole_step = self.model.update(None, 0.04)
        subdivided = RotorDynamics(self.spec["rotors"])
        subdivided.set_input_reference([900.0] * 4)
        for _ in range(10):
            split_step = subdivided.update(None, 0.004)
        for whole, split in zip(whole_step[1], split_step[1]):
            self.assertAlmostEqual(whole, split)

    def test_spin_up_and_down_follow_different_time_constants(self):
        self.model.set_input_reference([1000.0] * 4)
        _, velocity, _ = self.model.update(None, 0.0125)
        self.assertAlmostEqual(velocity[0], 1000.0 * (1.0 - math.exp(-1)))
        self.model.set_input_reference([0.0] * 4)
        _, decayed, _ = self.model.update(None, 0.025)
        self.assertAlmostEqual(decayed[0], velocity[0] * math.exp(-1))

    def test_speed_clamps_and_opposing_rotors_cancel_yaw(self):
        self.model.set_input_reference([2000.0, -10.0, 1000.0, 0.0])
        forces, speeds, yaw = self.model.update(None, 10.0)
        self.assertEqual(speeds, [1000.0, 0.0, 1000.0, 0.0])
        self.assertAlmostEqual(sum(forces), 17.09716)
        self.assertAlmostEqual(yaw, 0.0)

    def test_ccw_rotors_apply_negative_flu_reaction_torque(self):
        self.model.set_input_reference([1000.0, 1000.0, 0.0, 0.0])
        forces, _, yaw = self.model.update(None, 10.0)
        self.assertAlmostEqual(yaw, -0.016 * sum(forces))
        self.assertEqual(self.model.rot_dir, [-1, -1, 1, 1])

    def test_reset_discards_previous_motor_state(self):
        self.model.set_input_reference([900.0] * 4)
        self.model.update(None, 0.2)
        self.model.reset()
        self.assertEqual(self.model.update(None, 0.2), ([0.0] * 4, [0.0] * 4, 0.0))

    def test_invalid_control_inputs_fail_before_corrupting_state(self):
        for command in ([1.0], [float("nan")] * 4, [float("inf")] * 4):
            with self.subTest(command=command), self.assertRaises(ValueError):
                self.model.set_input_reference(command)
        for dt in (-1.0, float("nan"), float("inf")):
            with self.subTest(dt=dt), self.assertRaises(ValueError):
                self.model.update(None, dt)
        self.assertEqual(self.model.velocity, [0.0] * 4)


class PX4ConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.spec = x500_spec()
        self.environment = px4_environment(self.spec)

    def test_px4_hover_output_balances_vehicle_weight(self):
        normalized_thrust = float(self.environment["PX4_PARAM_MPC_THR_HOVER"])
        # PX4 THR_MDL_FAC=1 maps normalized thrust to sqrt(thrust).
        model = RotorDynamics(self.spec["rotors"])
        model.set_input_reference([1000.0 * math.sqrt(normalized_thrust)] * 4)
        forces, _, yaw = model.update(None, 10.0)
        self.assertAlmostEqual(sum(forces), self.spec["total_mass"] * GRAVITY)
        self.assertAlmostEqual(yaw, 0.0)
        self.assertEqual(self.environment["PX4_PARAM_THR_MDL_FAC"], "1")

    def test_px4_allocation_matches_physical_torque_after_frame_conversion(self):
        for index, rotor in enumerate(self.spec["rotors"]):
            prefix = f"PX4_PARAM_CA_ROTOR{index}_"
            x, y, z = rotor["position"]
            self.assertEqual(float(self.environment[prefix + "PX"]), x)
            self.assertEqual(float(self.environment[prefix + "PY"]), -y)
            self.assertEqual(float(self.environment[prefix + "PZ"]), -z)
            # With unit rotor thrust, r cross force plus propeller reaction in FLU.
            flu_torque = [y, -x, -0.016 if index < 2 else 0.016]
            frd_x = float(self.environment[prefix + "PX"])
            frd_y = float(self.environment[prefix + "PY"])
            km = float(self.environment[prefix + "KM"])
            px4_torque = [-frd_y, frd_x, km]  # FRD force=(0,0,-1)
            self.assertEqual(px4_torque, [flu_torque[0], -flu_torque[1], -flu_torque[2]])

    def test_startup_uses_mavlink_and_maps_motor_channels(self):
        self.assertEqual(self.environment["PX4_SIM_MODEL"], "none_iris")
        self.assertEqual(self.environment["PX4_SYS_AUTOSTART"], "10016")
        self.assertEqual(self.environment["PX4_SIMULATOR"], "mavlink")
        for index in range(4):
            self.assertEqual(self.environment[f"PX4_PARAM_PWM_MAIN_FUNC{index + 1}"], str(101 + index))

    def test_allocation_uses_lever_arms_from_offset_vehicle_center_of_mass(self):
        self.spec["center_of_mass"] = [0.03, -0.02, 0.04]
        environment = px4_environment(self.spec)
        for index, rotor in enumerate(self.spec["rotors"]):
            prefix = f"PX4_PARAM_CA_ROTOR{index}_"
            x, y, z = [
                position - center for position, center in
                zip(rotor["position"], self.spec["center_of_mass"])
            ]
            self.assertAlmostEqual(float(environment[prefix + "PX"]), x)
            self.assertAlmostEqual(float(environment[prefix + "PY"]), -y)
            self.assertAlmostEqual(float(environment[prefix + "PZ"]), -z)
            # One newton at this mount produces r cross (0, 0, 1) in FLU.
            self.assertAlmostEqual(-float(environment[prefix + "PY"]), y)
            self.assertAlmostEqual(float(environment[prefix + "PX"]), x)
        self.assertEqual(environment["PX4_PARAM_MPC_THR_HOVER"], self.environment["PX4_PARAM_MPC_THR_HOVER"])
        self.assertEqual(self.spec["rotors"][0]["position"], [0.174, -0.174, 0.06])

    def test_invalid_vehicle_center_of_mass_is_rejected(self):
        for center in (None, 0.0, "000", [], [0.0, 0.0], [0.0] * 4, [None, 0.0, 0.0],
                       [float("nan"), 0.0, 0.0], [0.0, float("inf"), 0.0]):
            with self.subTest(center=center), self.assertRaisesRegex(ValueError, "center_of_mass"):
                self.spec["center_of_mass"] = center
                px4_environment(self.spec)

    def test_vehicle_without_enough_thrust_is_rejected(self):
        self.spec["total_mass"] = 10.0
        with self.assertRaises(ValueError):
            px4_environment(self.spec)


if __name__ == "__main__":
    unittest.main()
