"""Physical and USD contracts for the provisional underside transducer arm."""

import copy
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

from simulation.isaac.arm import (
    DEFAULT_ARM_CONFIG,
    _aggregate,
    attach_planar_arm,
    forward_kinematics,
    load_arm_config,
)
from simulation.isaac.fast250 import load_fast250_spec
from simulation.isaac.model import build_vehicle_usd


class PlanarArmTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.config = json.loads(DEFAULT_ARM_CONFIG.read_text())
        self.vehicle = load_fast250_spec()

    def config_path(self, config):
        path = self.directory / "arm.json"
        path.write_text(json.dumps(config))
        return path

    def assertVectorAlmostEqual(self, actual, expected, places=7):
        self.assertEqual(len(actual), len(expected))
        for a, e in zip(actual, expected):
            self.assertAlmostEqual(a, e, places=places)

    @staticmethod
    def world_anchor(body, local_position):
        # Quaternion-vector product, independent of the arm's Y-only FK.
        w, x, y, z = body.get("orientation", [1, 0, 0, 0])
        px, py, pz = local_position
        cross = [y*pz-z*py, z*px-x*pz, x*py-y*px]
        cross2 = [y*cross[2]-z*cross[1], z*cross[0]-x*cross[2], x*cross[1]-y*cross[0]]
        return [origin+p+2*(w*c+c2) for origin, p, c, c2 in
                zip(body["position"], local_position, cross, cross2)]

    def test_mass_ledger_adds_only_mount_three_links_and_fixed_transducer(self):
        original = copy.deepcopy(self.vehicle)
        result = attach_planar_arm(self.vehicle)
        self.assertEqual(self.vehicle, original)
        self.assertAlmostEqual(result["arm"]["mass"], 0.230)
        self.assertAlmostEqual(result["total_mass"], 1.755)
        self.assertAlmostEqual(sum(b["mass"] for b in result["bodies"]), 1.755)
        original_names = {b["name"] for b in original["bodies"]}
        bodies = {b["name"]: b for b in result["bodies"]}
        self.assertEqual(set(bodies)-original_names,
                         {"arm_mount", "arm_link0", "arm_link1", "arm_link2", "transducer"})
        self.assertEqual(bodies["nuc"], next(b for b in original["bodies"] if b["name"] == "nuc"))
        self.assertIsNone(result["camera"])
        self.assertEqual(bodies["arm_mount"]["joint"]["parent"], "body")
        self.assertEqual(bodies["transducer"]["joint"]["type"], "fixed")
        self.assertEqual(bodies["transducer"]["joint"]["parent"], "arm_link2")
        self.assertEqual(result["arm"]["joint_names"], ["arm_joint0", "arm_joint1", "arm_joint2"])
        self.assertEqual([b["joint"]["axis"] for b in result["bodies"]
                          if b.get("joint", {}).get("type") == "revolute"], ["Y"]*3)
        self.assertIsNone(result["arm"]["desired_normal_force_n"])
        with self.assertRaisesRegex(ValueError, "already has an arm"):
            attach_planar_arm(result)

    def test_zero_pose_and_positive_pitch_have_expected_contact_face(self):
        straight = forward_kinematics(self.config, [0, 0, 0])
        self.assertVectorAlmostEqual(straight["face_position"], [.250, 0, -.049])
        self.assertVectorAlmostEqual(straight["face_normal"], [1, 0, 0])
        down = forward_kinematics(self.config, [math.pi/2, 0, 0])
        self.assertVectorAlmostEqual(down["face_position"], [0, 0, -.299])
        self.assertVectorAlmostEqual(down["face_normal"], [0, 0, -1])
        # Relative angles accumulate: elbow -90 degrees restores a forward tool.
        elbow = forward_kinematics(self.config, [math.pi/2, -math.pi/2, 0])
        self.assertVectorAlmostEqual(elbow["face_position"], [.160, 0, -.139])
        self.assertVectorAlmostEqual(elbow["face_normal"], [1, 0, 0])

    def test_joint_anchors_coincide_in_nonzero_initial_pose(self):
        self.config["initial_positions_rad"] = [.3, -.6, .45]
        result = attach_planar_arm(self.vehicle, self.config_path(self.config))
        bodies = {b["name"]: b for b in result["bodies"]}
        for body in bodies.values():
            if "joint" not in body:
                continue
            joint = body["joint"]
            with self.subTest(body=body["name"]):
                self.assertVectorAlmostEqual(
                    self.world_anchor(bodies[joint["parent"]], joint["local_pos0"]),
                    self.world_anchor(body, joint["local_pos1"]))
        endpoint = result["arm"]["initial_kinematics"]["face_position"]
        self.assertVectorAlmostEqual(endpoint, self.world_anchor(
            bodies["transducer"], result["arm"]["face_position_in_tool"]))
        self.assertVectorAlmostEqual(bodies["transducer"]["orientation"], bodies["arm_link2"]["orientation"])
        self.assertAlmostEqual(endpoint[1], 0)

    def test_arm_motion_updates_center_of_mass_and_inertia(self):
        straight = attach_planar_arm(self.vehicle)
        self.config["initial_positions_rad"] = [math.pi/2, 0, 0]
        down = attach_planar_arm(self.vehicle, self.config_path(self.config))
        self.assertAlmostEqual(straight["total_mass"], down["total_mass"])
        self.assertEqual(straight["rotor_positions"], down["rotor_positions"])
        # The moving links and tool move their positive-X mass moment into -Z.
        first_moment = .070*.045 + .055*.130 + .040*.200 + .030*.240
        delta = first_moment / straight["total_mass"]
        self.assertAlmostEqual(down["center_of_mass"][0]-straight["center_of_mass"][0], -delta)
        self.assertAlmostEqual(down["center_of_mass"][2]-straight["center_of_mass"][2], -delta)
        self.assertAlmostEqual(down["center_of_mass"][1], straight["center_of_mass"][1])
        self.assertNotEqual(straight["inertia_at_com"], down["inertia_at_com"])
        for spec in (straight, down):
            inertia = spec["inertia_at_com"]
            for i in range(3):
                self.assertGreater(inertia[i][i], 0)
                for j in range(3):
                    self.assertAlmostEqual(inertia[i][j], inertia[j][i])

    def test_aggregate_rotates_body_com_and_principal_inertia(self):
        # A known 90-degree pitch swaps principal X/Z inertia. Translation and
        # local COM offset must not add an inertia shift about the body's own COM.
        body = {"mass": 2.0, "position": [4, 5, 6], "center_of_mass": [.5, 0, 0],
                "inertia": [1, 2, 3], "orientation": [math.sqrt(.5), 0, math.sqrt(.5), 0]}
        mass, center, inertia = _aggregate([body])
        self.assertEqual(mass, 2)
        self.assertVectorAlmostEqual(center, [4, 5, 5.5])
        for actual, expected in zip(inertia, [[3, 0, 0], [0, 2, 0], [0, 0, 1]]):
            self.assertVectorAlmostEqual(actual, expected)
        # A 45-degree rotation retains a nonzero product of inertia.
        body["orientation"] = [math.cos(math.pi/8), 0, math.sin(math.pi/8), 0]
        _, _, inertia = _aggregate([body])
        for actual, expected in zip(inertia, [[2, 0, 1], [0, 2, 0], [1, 0, 2]]):
            self.assertVectorAlmostEqual(actual, expected)

    def test_invalid_physical_and_joint_configuration_is_rejected(self):
        mutations = [
            (("schema_version",), 2),
            (("links",), self.config["links"][:2]),
            (("joints",), self.config["joints"][:2]),
            (("mount", "mass_kg"), 0),
            (("mount", "position_m"), [0, 0, float("nan")]),
            (("mount", "first_joint_offset_m"), [0, 0]),
            (("links", 0, "mass_kg"), -.1),
            (("links", 1, "length_m"), 0),
            (("transducer", "radius_m"), 0),
            (("transducer", "mass_kg"), float("inf")),
            (("joints", 0, "axis"), "X"),
            (("joints", 1, "lower_limit_rad"), 3),
            (("joints", 1, "upper_limit_rad"), float("nan")),
            (("joints", 2, "max_torque_nm"), 0),
            (("joints", 2, "max_velocity_rad_s"), -1),
            (("joints", 0, "stiffness_nm_per_rad"), -1),
            (("initial_positions_rad",), [2, 0, 0]),
            (("initial_positions_rad",), [0, 0]),
            (("contact_task", "desired_normal_force_n"), -1),
        ]
        for keys, value in mutations:
            with self.subTest(field=keys):
                config = copy.deepcopy(self.config)
                destination = config
                for key in keys[:-1]:
                    destination = destination[key]
                destination[keys[-1]] = value
                with self.assertRaises(ValueError):
                    load_arm_config(self.config_path(config))

    @unittest.skipUnless(importlib.util.find_spec("pxr"), "pxr available only in Isaac/USD Python")
    def test_usd_authors_floating_articulation_and_three_force_drives(self):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.config["initial_positions_rad"] = [.3, -.6, .45]
        spec = attach_planar_arm(self.vehicle, self.config_path(self.config))
        path = self.directory / "arm.usda"
        build_vehicle_usd(spec, path, root_name="Fast250Arm")
        stage = Usd.Stage.Open(str(path))
        root = stage.GetDefaultPrim()
        self.assertFalse(root.HasAPI(UsdPhysics.ArticulationRootAPI))
        body_root = stage.GetPrimAtPath("/Fast250Arm/body")
        self.assertTrue(body_root.HasAPI(UsdPhysics.ArticulationRootAPI))
        self.assertTrue(body_root.GetAttribute("physxArticulation:enabledSelfCollisions").Get())
        self.assertFalse(any(prim.IsA(UsdGeom.Camera) for prim in stage.Traverse()))
        driven = [prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.DriveAPI, "angular")]
        self.assertEqual({prim.GetName() for prim in driven}, {"arm_joint0", "arm_joint1", "arm_joint2"})
        for i, config in enumerate(self.config["joints"]):
            prim = stage.GetPrimAtPath(f"/Fast250Arm/arm_joint{i}")
            joint = UsdPhysics.RevoluteJoint(prim)
            self.assertTrue(joint)
            self.assertEqual(joint.GetAxisAttr().Get(), "Y")
            self.assertAlmostEqual(joint.GetLowerLimitAttr().Get(), math.degrees(config["lower_limit_rad"]), places=5)
            self.assertAlmostEqual(joint.GetUpperLimitAttr().Get(), math.degrees(config["upper_limit_rad"]), places=5)
            drive = UsdPhysics.DriveAPI(prim, "angular")
            self.assertEqual(drive.GetTypeAttr().Get(), "force")
            self.assertAlmostEqual(drive.GetStiffnessAttr().Get(), config["stiffness_nm_per_rad"]*math.pi/180)
            self.assertAlmostEqual(drive.GetDampingAttr().Get(), config["damping_nm_s_per_rad"]*math.pi/180)
            self.assertAlmostEqual(drive.GetMaxForceAttr().Get(), config["max_torque_nm"])
            self.assertAlmostEqual(drive.GetTargetPositionAttr().Get(), math.degrees(self.config["initial_positions_rad"][i]), places=5)
            self.assertAlmostEqual(prim.GetAttribute("physxJoint:maxJointVelocity").Get(), math.degrees(config["max_velocity_rad_s"]), places=5)
        cache = UsdGeom.XformCache()
        for body in spec["bodies"]:
            if "joint" not in body:
                continue
            attachment = body["joint"]
            joint = UsdPhysics.Joint(stage.GetPrimAtPath(f"/Fast250Arm/{attachment['name']}"))
            self.assertEqual([str(p) for p in joint.GetBody0Rel().GetTargets()], [f"/Fast250Arm/{attachment['parent']}"])
            self.assertEqual([str(p) for p in joint.GetBody1Rel().GetTargets()], [f"/Fast250Arm/{body['name']}"])
            self.assertFalse(joint.GetCollisionEnabledAttr().Get())
            endpoints = []
            for relation, position in ((joint.GetBody0Rel(), joint.GetLocalPos0Attr()),
                                       (joint.GetBody1Rel(), joint.GetLocalPos1Attr())):
                transform = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(relation.GetTargets()[0]))
                endpoints.append(transform.Transform(position.Get()))
            self.assertVectorAlmostEqual(*endpoints, places=6)
        self.assertTrue(stage.GetPrimAtPath("/Fast250Arm/transducer_mount").IsA(UsdPhysics.FixedJoint))
        total_mass = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get()
                         for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI))
        self.assertAlmostEqual(total_mass, 1.755, places=6)


if __name__ == "__main__":
    unittest.main()
