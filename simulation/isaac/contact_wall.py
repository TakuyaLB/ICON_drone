"""Vertical target and simulator-only transducer/wall normal-force diagnostics.

No force setpoint, autonomous approach or contact success is assumed here.
The contact view is filtered to the transducer and the wall; it reports normal
contact force, not a complete force/torque sensor including friction.
"""

import math


class ContactWall:
    def __init__(self, world, vehicle, arm):
        from isaacsim.core.api.sensors import RigidContactView
        from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

        self.vehicle = vehicle
        self.tool_path = f"{vehicle.asset_prim_path}/transducer"
        self.face_offset = arm["face_position_in_tool"]
        self.desired_force = arm["desired_normal_force_n"]
        self.wall_path = "/World/contact_wall"
        self.target = [1.0, 0.0, 1.0]
        self.normal = [-1.0, 0.0, 0.0]
        self.samples = 0
        self.contact_samples = 0
        self.peak_normal_force = 0.0
        self.latest = None
        stage = world.stage
        wall = UsdGeom.Cube.Define(stage, self.wall_path)
        wall.CreateSizeAttr(1)
        wall.AddTranslateOp().Set(Gf.Vec3d(1.01, 0.0, 1.0))
        wall.AddScaleOp().Set(Gf.Vec3d(.02, 2.0, 2.0))
        wall.CreateDisplayColorAttr([Gf.Vec3f(.48, .50, .53)])
        UsdPhysics.CollisionAPI.Apply(wall.GetPrim())
        wall.GetPrim().AddAppliedSchema("PhysxCollisionAPI")
        wall.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(.001)
        wall.GetPrim().CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
        material = UsdShade.Material.Define(stage, "/World/contact_material")
        physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        physics.CreateStaticFrictionAttr(.5)
        physics.CreateDynamicFrictionAttr(.5)
        physics.CreateRestitutionAttr(0.0)
        UsdShade.MaterialBindingAPI.Apply(wall.GetPrim()).Bind(material, materialPurpose="physics")
        # A colored patch is visual-only and does not introduce a second
        # collision surface or fake transducer contact.
        marker = UsdGeom.Cube.Define(stage, "/World/contact_target")
        marker.CreateSizeAttr(1)
        marker.AddTranslateOp().Set(Gf.Vec3d(.9995, 0.0, 1.0))
        marker.AddScaleOp().Set(Gf.Vec3d(.001, .10, .10))
        marker.CreateDisplayColorAttr([Gf.Vec3f(.12, .65, .3)])
        self.view = RigidContactView(
            prim_paths_expr=self.tool_path, name="transducer_contact",
            filter_paths_expr=[self.wall_path], max_contact_count=32,
        )

    def initialize(self):
        # A contact-only view never resets/teleports this articulation link.
        self.view.initialize()

    def sample(self, dt):
        import numpy as np
        from scipy.spatial.transform import Rotation

        force = np.asarray(self.view.get_contact_force_matrix(dt=dt)).reshape(-1, 3).sum(axis=0)
        compression = max(0.0, float(np.dot(force, self.normal)))
        dc = self.vehicle.get_dc_interface()
        body = dc.get_rigid_body(self.tool_path)
        pose = dc.get_rigid_body_pose(body)
        rotation = Rotation.from_quat(np.array(pose.r))
        face = np.array(pose.p)+rotation.apply(self.face_offset)
        direction = rotation.apply([1.0, 0.0, 0.0])
        angle = math.degrees(math.acos(float(np.clip(np.dot(direction, -np.array(self.normal)), -1, 1))))
        self.samples += 1
        self.contact_samples += int(compression > 1e-3)
        self.peak_normal_force = max(self.peak_normal_force, compression)
        self.latest = {"normal_force_n": compression, "face_position_world_m": face.tolist(),
                       "gap_m": float(1.0-face[0]), "alignment_error_deg": angle}

    def summary(self):
        return {"target_world_m": self.target, "wall_outward_normal": self.normal,
                "desired_normal_force_n": self.desired_force, "samples": self.samples,
                "contact_samples": self.contact_samples, "peak_normal_force_n": self.peak_normal_force,
                "latest": self.latest, "contact_hold_validated": False}
