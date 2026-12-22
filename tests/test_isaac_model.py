"""Model-port checks runnable with stdlib unittest; USD checks require pxr."""

import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from simulation.isaac import model


def link(name, mass, pose="", inertia=".02 .02 .03", inertial_pose=""):
    ix, iy, iz = inertia.split()
    return f"""<link name='{name}'>{pose}<inertial>{inertial_pose}<mass>{mass}</mass>
      <inertia><ixx>{ix}</ixx><iyy>{iy}</iyy><izz>{iz}</izz></inertia></inertial>
      <collision name='shape'><pose>0 0 0 0 0 0</pose>
        <geometry><box><size>.1 .1 .02</size></box></geometry></collision></link>"""


class ModelTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.models = self.root / "Tools/simulation/gz/models"
        self.positions = [(0.174, -0.174, .06), (-.174, .174, .06), (.174, .174, .06), (-.174, -.174, .06)]
        base = "<pose>0 0 .24 0 0 0</pose>" + link("base_link", 2)
        motors = "<include merge='true'><uri>model://x500_base</uri></include>"
        for index, position in enumerate(self.positions):
            pose = " ".join(str(value) for value in position) + " 0 0 0"
            base += link(f"rotor_{index}", .016076923076923075, f"<pose>{pose}</pose>", ".00000038464910483993325 .000026115851691700804 .00002649858234714004")
            base += f"""<joint name='rotor_{index}_joint' type='revolute'><parent>base_link</parent>
              <child>rotor_{index}</child><axis><xyz>0 0 1</xyz></axis></joint>"""
            direction = "ccw" if index < 2 else "cw"
            motors += f"""<plugin name='gz::sim::systems::MulticopterMotorModel'>
              <jointName>rotor_{index}_joint</jointName><linkName>rotor_{index}</linkName>
              <motorNumber>{index}</motorNumber><turningDirection>{direction}</turningDirection>
              <timeConstantUp>.0125</timeConstantUp><timeConstantDown>.025</timeConstantDown>
              <maxRotVelocity>1000</maxRotVelocity><motorConstant>.00000854858</motorConstant>
              <momentConstant>.016</momentConstant><rotorDragCoefficient>.0000806428</rotorDragCoefficient>
              <rollingMomentCoefficient>.000001</rollingMomentCoefficient>
              <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType></plugin>"""
        camera = link("camera_link", .061, inertia=".0000460804 .0000055421 .0000436519", inertial_pose="<pose>.00358 -.03 .014 0 0 0</pose>")
        camera = camera.replace("</link>", """<sensor name='depth' type='depth_camera'>
          <pose>.01233 -.03 .01878 0 0 0</pose><update_rate>30</update_rate><camera>
          <horizontal_fov>1.274</horizontal_fov><image><width>640</width><height>480</height></image>
          <clip><near>.2</near><far>19.1</far></clip></camera></sensor></link>""")
        self.write_model("x500_base", base)
        self.write_model("x500", motors)
        self.write_model("OakD-Lite", camera)
        self.wrapper = self.root / "icon.sdf"
        wrapper = """<include merge='true'><uri>x500</uri></include>
          <include merge='true'><uri>model://OakD-Lite</uri><pose>.12 .03 .242 0 0 0</pose></include>
          <joint name='CameraJoint' type='fixed'><parent>base_link</parent><child>camera_link</child>
          <pose relative_to='base_link'>.12 .03 .242 0 0 0</pose></joint>
          <joint name='lidar_joint' type='fixed'><parent>base_link</parent><child>lidar_link</child></joint>"""
        wrapper += link("lidar_link", .1, "<pose relative_to='base_link'>0 0 .1 0 0 0</pose>", ".0001 .0001 .0001")
        self.wrapper.write_text(f"<sdf><model name='wrapper'>{wrapper}</model></sdf>")
        context = patch.object(model, "ICON_MODEL", self.wrapper)
        context.start()
        self.addCleanup(context.stop)

    def write_model(self, name, contents):
        path = self.models / name / "model.sdf"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"<sdf><model name='{name}'>{contents}</model></sdf>")

    def test_source_mass_thrust_and_rotor_order(self):
        spec = model.load_x500_spec(self.root)
        self.assertAlmostEqual(spec["total_mass"], 2.2253076923076915)
        self.assertAlmostEqual(spec["max_thrust"], 34.19432)
        for actual, expected in zip(spec["rotor_positions"], self.positions):
            for a, e in zip(actual, expected):
                self.assertAlmostEqual(a, e)
        self.assertEqual([rotor["turning_direction"] for rotor in spec["rotors"]], ["ccw", "ccw", "cw", "cw"])
        self.assertAlmostEqual(spec["rotors"][0]["time_constant_down"], .025)

    def test_camera_include_pose_and_inertial_offset_are_distinct(self):
        spec = model.load_x500_spec(self.root)
        camera = next(body for body in spec["bodies"] if body["name"] == "camera_link")
        self.assertAlmostEqual(camera["position"][2], .002)
        self.assertEqual(camera["center_of_mass"], [.00358, -.03, .014])
        for a, e in zip(spec["camera"]["position"], [.13233, 0, .02078]):
            self.assertAlmostEqual(a, e)
        self.assertEqual(spec["camera"]["width"], 640)
        self.assertEqual(spec["lidar"]["position"], [0, 0, .1])
        # Weighted COM includes payload placement and rotor heights.
        expected_z_moment = .061 * .016 + .1 * .1 + 4 * .016076923076923075 * .06
        self.assertAlmostEqual(spec["center_of_mass"][2], expected_z_moment / spec["total_mass"])

    def test_rejects_unhandled_inertia(self):
        path = self.models / "x500_base/model.sdf"
        path.write_text(path.read_text().replace("<inertia>", "<inertia><ixy>.001</ixy>", 1))
        with self.assertRaisesRegex(ValueError, "Non-diagonal inertia"):
            model.load_x500_spec(self.root)

    def test_rejects_unresolved_pose_frames(self):
        self.wrapper.write_text(self.wrapper.read_text().replace("relative_to='base_link'>0 0 .1", "relative_to='unknown'>0 0 .1"))
        with self.assertRaisesRegex(ValueError, "Unsupported pose frame"):
            model.load_x500_spec(self.root)

    def test_rejects_duplicate_motor_index(self):
        path = self.models / "x500/model.sdf"
        path.write_text(path.read_text().replace("<motorNumber>3</motorNumber>", "<motorNumber>2</motorNumber>"))
        with self.assertRaisesRegex(ValueError, "Motor indices"):
            model.load_x500_spec(self.root)

    @unittest.skipUnless(importlib.util.find_spec("pxr"), "pxr available only in Isaac/USD Python")
    def test_usd_has_explicit_inertials_and_consistent_joint_anchors(self):
        from pxr import Usd, UsdGeom, UsdPhysics

        path = self.root / "x500.usda"
        spec = model.build_x500_usd(self.root, path)
        stage = Usd.Stage.Open(str(path))
        self.assertEqual(str(stage.GetDefaultPrim().GetPath()), "/X500")
        self.assertTrue(stage.GetDefaultPrim().HasAPI(UsdPhysics.ArticulationRootAPI))
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1)
        for body in spec["bodies"]:
            prim = stage.GetPrimAtPath(f"/X500/{body['name']}")
            self.assertTrue(prim.HasAPI(UsdPhysics.RigidBodyAPI))
            mass = UsdPhysics.MassAPI(prim)
            self.assertAlmostEqual(mass.GetMassAttr().Get(), body["mass"], places=7)
            for actual, expected in zip(mass.GetDiagonalInertiaAttr().Get(), body["inertia"]):
                self.assertAlmostEqual(actual, expected, places=8)
        for index, expected in enumerate(self.positions):
            joint = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(f"/X500/joint{index}"))
            self.assertEqual(joint.GetAxisAttr().Get(), "Z")
            self.assertEqual(str(joint.GetBody1Rel().GetTargets()[0]), f"/X500/rotor{index}")
            for actual, value in zip(joint.GetLocalPos0Attr().Get(), expected):
                self.assertAlmostEqual(actual, value, places=7)
        self.assertTrue(stage.GetPrimAtPath("/X500/camera_link_mount").IsA(UsdPhysics.FixedJoint))


if __name__ == "__main__":
    unittest.main()
