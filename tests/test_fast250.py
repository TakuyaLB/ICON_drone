"""Physical invariants for the approximate camera-free Fast-Drone-250 asset."""

import copy
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

from simulation.isaac.fast250 import DEFAULT_CONFIG, load_fast250_spec
from simulation.isaac.model import build_vehicle_usd


class Fast250Tests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.config = json.loads(DEFAULT_CONFIG.read_text())
        self.spec = load_fast250_spec()

    def load_config(self, config):
        path = self.directory / "fast250.json"
        path.write_text(json.dumps(config))
        return load_fast250_spec(path)

    def test_camera_free_mass_ledger_retains_cased_nuc(self):
        self.assertAlmostEqual(self.spec["total_mass"], 1.525)
        self.assertAlmostEqual(sum(body["mass"] for body in self.spec["bodies"]), 1.525)
        bodies = {body["name"]: body for body in self.spec["bodies"]}
        self.assertEqual(set(bodies), {"body", "nuc", "battery", "rotor0", "rotor1", "rotor2", "rotor3"})
        self.assertAlmostEqual(bodies["nuc"]["mass"], 0.6)
        self.assertEqual(bodies["nuc"]["collisions"][0]["size"], [0.117, 0.112, 0.037])
        self.assertIsNone(self.spec["camera"])
        self.assertIsNone(self.spec["lidar"])
        self.assertEqual(self.spec["fidelity"], "approximate")
        self.assertEqual(self.spec["ros_namespace"], "/isaac/fast250")
        # Keeping assumptions in the manifest distinguishes estimates from measurements.
        self.assertTrue(self.spec["approximations"])

    def test_motor_mounts_have_250mm_diagonal_and_px4_quad_order(self):
        positions = self.spec["rotor_positions"]
        self.assertAlmostEqual(math.dist(positions[0], positions[1]), 0.250)
        self.assertAlmostEqual(math.dist(positions[2], positions[3]), 0.250)
        self.assertEqual([(math.copysign(1, p[0]), math.copysign(1, p[1])) for p in positions],
                         [(1, -1), (-1, 1), (1, 1), (-1, -1)])
        self.assertEqual([rotor["index"] for rotor in self.spec["rotors"]], [0, 1, 2, 3])
        self.assertEqual([rotor["turning_direction"] for rotor in self.spec["rotors"]], ["ccw", "ccw", "cw", "cw"])
        diameter = self.config["geometry"]["propeller_diameter_m"]
        for first in range(4):
            for second in range(first + 1, 4):
                self.assertGreater(math.dist(positions[first], positions[second]), diameter)
        self.assertAlmostEqual(self.spec["max_thrust"], 48.0)
        self.assertAlmostEqual(sum(r["thrust_coefficient"] * r["max_velocity"]**2 for r in self.spec["rotors"]), 48.0)

    def test_moving_nuc_updates_com_and_full_inertia_by_parallel_axis_theorem(self):
        displacement = 0.025
        self.config["nuc"]["position_m"][0] += displacement
        shifted = self.load_config(self.config)
        total_mass, payload_mass = self.spec["total_mass"], self.config["nuc"]["mass_kg"]
        self.assertAlmostEqual(shifted["total_mass"], total_mass)
        self.assertAlmostEqual(shifted["center_of_mass"][0], payload_mass * displacement / total_mass)
        self.assertAlmostEqual(shifted["center_of_mass"][2], self.spec["center_of_mass"][2])
        reduced_mass = payload_mass * (total_mass - payload_mass) / total_mass
        original, moved = self.spec["inertia_at_com"], shifted["inertia_at_com"]
        self.assertAlmostEqual(moved[0][0], original[0][0])
        for axis in (1, 2):
            self.assertAlmostEqual(moved[axis][axis] - original[axis][axis], reduced_mass * displacement**2)
        expected_xz = -payload_mass * displacement * (self.config["nuc"]["position_m"][2] - self.spec["center_of_mass"][2])
        self.assertAlmostEqual(moved[0][2] - original[0][2], expected_xz)
        self.assertAlmostEqual(moved[2][0], moved[0][2])

    def test_heavier_nuc_updates_mass_com_and_inertia_without_moving_rotors(self):
        added_mass = 0.2
        self.config["nuc"]["mass_kg"] += added_mass
        heavier = self.load_config(self.config)
        original_mass = self.spec["total_mass"]
        expected_mass = original_mass + added_mass
        self.assertAlmostEqual(heavier["total_mass"], expected_mass)
        self.assertEqual(heavier["rotor_positions"], self.spec["rotor_positions"])
        for axis in range(3):
            expected_center = (original_mass * self.spec["center_of_mass"][axis]
                               + added_mass * self.config["nuc"]["position_m"][axis]) / expected_mass
            self.assertAlmostEqual(heavier["center_of_mass"][axis], expected_center)
        _, width, height = self.config["nuc"]["size_m"]
        dz = self.config["nuc"]["position_m"][2] - self.spec["center_of_mass"][2]
        expected_extra_ixx = added_mass * (width**2 + height**2) / 12 + added_mass * original_mass / expected_mass * dz**2
        self.assertAlmostEqual(heavier["inertia_at_com"][0][0] - self.spec["inertia_at_com"][0][0], expected_extra_ixx)

    def test_invalid_physical_configurations_are_rejected(self):
        changes = [
            ("geometry", "diagonal_motor_spacing_m", 0),
            ("geometry", "motor_front_back_spacing_m", 0.25),
            ("geometry", "propeller_diameter_m", 0.20),
            ("nuc", "mass_kg", -0.1),
            ("nuc", "position_m", [0, 0, float("nan")]),
            ("battery", "size_m", [0.1, -0.03, 0.04]),
            ("frame", "arm_mass_kg_each", -0.01),
            ("motor_model", "max_velocity_rad_s", 0),
            ("motor_model", "max_thrust_n_each", float("inf")),
        ]
        for section, name, value in changes:
            with self.subTest(section=section, name=name):
                config = copy.deepcopy(self.config)
                config[section][name] = value
                with self.assertRaises(ValueError):
                    self.load_config(config)
        self.config["schema_version"] = 2
        with self.assertRaisesRegex(ValueError, "schema"):
            self.load_config(self.config)

    @unittest.skipUnless(importlib.util.find_spec("pxr"), "pxr available only in Isaac/USD Python")
    def test_usd_retains_explicit_compound_mass_joints_and_has_no_camera(self):
        from pxr import Usd, UsdGeom, UsdPhysics

        path = self.directory / "fast250.usda"
        build_vehicle_usd(self.spec, path, root_name="Fast250")
        stage = Usd.Stage.Open(str(path))
        self.assertEqual(str(stage.GetDefaultPrim().GetPath()), "/Fast250")
        self.assertTrue(stage.GetDefaultPrim().HasAPI(UsdPhysics.ArticulationRootAPI))
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1)
        self.assertFalse(any(prim.IsA(UsdGeom.Camera) for prim in stage.Traverse()))
        self.assertFalse(any("camera" in str(prim.GetPath()).lower() for prim in stage.Traverse()))
        total_mass = 0.0
        for body in self.spec["bodies"]:
            prim = stage.GetPrimAtPath(f"/Fast250/{body['name']}")
            self.assertTrue(prim.HasAPI(UsdPhysics.RigidBodyAPI))
            inertia = UsdPhysics.MassAPI(prim)
            mass = inertia.GetMassAttr().Get()
            total_mass += mass
            self.assertAlmostEqual(mass, body["mass"], places=7)
            for actual, expected in zip(inertia.GetDiagonalInertiaAttr().Get(), body["inertia"]):
                self.assertAlmostEqual(actual, expected, places=8)
            for actual, expected in zip(inertia.GetCenterOfMassAttr().Get(), body["center_of_mass"]):
                self.assertAlmostEqual(actual, expected, places=8)
            if body["name"] == "body":
                continue
            joint_name = f"joint{body['name'][-1]}" if body["name"].startswith("rotor") else f"{body['name']}_mount"
            joint = UsdPhysics.Joint(stage.GetPrimAtPath(f"/Fast250/{joint_name}"))
            self.assertEqual([str(p) for p in joint.GetBody0Rel().GetTargets()], ["/Fast250/body"])
            self.assertEqual([str(p) for p in joint.GetBody1Rel().GetTargets()], [f"/Fast250/{body['name']}"])
            for actual, expected in zip(joint.GetLocalPos0Attr().Get(), body["position"]):
                self.assertAlmostEqual(actual, expected, places=7)
            self.assertFalse(joint.GetCollisionEnabledAttr().Get())
        self.assertAlmostEqual(total_mass, 1.525, places=6)
        for payload in ("nuc", "battery"):
            self.assertTrue(stage.GetPrimAtPath(f"/Fast250/{payload}_mount").IsA(UsdPhysics.FixedJoint))
        for index in range(4):
            self.assertTrue(stage.GetPrimAtPath(f"/Fast250/joint{index}").IsA(UsdPhysics.RevoluteJoint))
            disk = UsdGeom.Cylinder(stage.GetPrimAtPath(f"/Fast250/rotor{index}/geometry_0"))
            self.assertAlmostEqual(disk.GetRadiusAttr().Get() * 2, self.config["geometry"]["propeller_diameter_m"])
            self.assertTrue(disk.GetPrim().HasAPI(UsdPhysics.CollisionAPI))
            blade = stage.GetPrimAtPath(f"/Fast250/rotor{index}/blade0")
            self.assertFalse(blade.HasAPI(UsdPhysics.CollisionAPI))


if __name__ == "__main__":
    unittest.main()
