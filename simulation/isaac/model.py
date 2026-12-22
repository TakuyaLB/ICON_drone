"""Load ICON's X500 SDF and author multirotor USD assets.

This is a deliberately narrow model port, not a general SDF importer. Mass,
principal inertia, centers of mass, rotor order, mounts and box collisions are
preserved. Mesh visuals become colored collision primitives. Gazebo surface
parameters, sensor plugins, odometry and motor plugins are not USD behavior;
the Isaac launcher must implement the desired sensors and motor dynamics.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


ICON_MODEL = Path(__file__).resolve().parents[2] / (
    "src/icon_launch/models/drones/x500/model_with_lidar_and_depth_camera/model.sdf"
)


def _numbers(text: str | None, count: int, default: str | None = None) -> list[float]:
    values = [float(value) for value in (text or default or "").split()]
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ValueError(f"Expected {count} finite numbers, got {text!r}")
    return values


def _pose(element: ET.Element, frames: tuple[str, ...] = ("",)) -> list[float]:
    pose = element.find("pose")
    if pose is None:
        return [0.0] * 6
    if pose.get("relative_to", "") not in frames:
        raise ValueError(f"Unsupported pose frame {pose.get('relative_to')!r} on {element.tag}")
    if pose.get("degrees", "false") != "false" or pose.get("rotation_format", "euler_rpy") != "euler_rpy":
        raise ValueError("Only SDF Euler poses in radians are supported")
    return _numbers(pose.text, 6)


def _translation(element: ET.Element, frames: tuple[str, ...] = ("",)) -> list[float]:
    pose = _pose(element, frames)
    if any(abs(value) > 1e-12 for value in pose[3:]):
        raise ValueError(f"Rotated model, link or inertia frames are unsupported: {element.tag}")
    return pose[:3]


def _add(a: list[float], b: list[float]) -> list[float]:
    return [x + y for x, y in zip(a, b)]


def _sub(a: list[float], b: list[float]) -> list[float]:
    return [x - y for x, y in zip(a, b)]


def _model(path: Path) -> ET.Element:
    model = ET.parse(path).getroot().find("model")
    if model is None:
        raise ValueError(f"No SDF model in {path}")
    if model.findall("model") or model.findall("frame"):
        raise ValueError(f"Nested models and named frames are unsupported in {path}")
    return model


def _include(model: ET.Element, name: str) -> ET.Element:
    matches = [item for item in model.findall("include") if item.findtext("uri", "").removeprefix("model://") == name]
    if len(matches) != 1 or matches[0].get("merge") != "true":
        raise ValueError(f"Expected exactly one merge include of {name}")
    if matches[0].find("placement_frame") is not None:
        raise ValueError("SDF placement_frame is unsupported")
    return matches[0]


def _include_position(include: ET.Element, model: ET.Element) -> list[float]:
    # An explicit include pose replaces the included model's default pose.
    return _translation(include if include.find("pose") is not None else model)


def _body(link: ET.Element, name: str, position: list[float]) -> dict:
    inertial = link.find("inertial")
    if inertial is None:
        raise ValueError(f"Explicit inertial data required for {name}")
    mass = float(inertial.findtext("mass", "nan"))
    inertia = [float(inertial.findtext(f"inertia/i{axis}{axis}", "nan")) for axis in "xyz"]
    products = [float(inertial.findtext(f"inertia/i{axes}", "0")) for axes in ("xy", "xz", "yz")]
    if any(abs(value) > 1e-12 for value in products):
        raise ValueError(f"Non-diagonal inertia is unsupported for {name}")
    if not math.isfinite(mass) or mass <= 0 or any(not math.isfinite(value) or value <= 0 for value in inertia):
        raise ValueError(f"Positive finite mass and inertia required for {name}")
    if max(inertia) > sum(inertia) - max(inertia) + 1e-12:
        raise ValueError(f"Unphysical principal inertia for {name}")
    collisions = []
    for item in link.findall("collision"):
        geometry = item.find("geometry")
        if geometry is None or len(geometry) != 1 or geometry.find("box") is None:
            raise ValueError(f"Only explicit box collisions are supported for {name}")
        size = _numbers(geometry.findtext("box/size"), 3)
        if min(size) <= 0:
            raise ValueError(f"Nonpositive collision size for {name}")
        collisions.append({"pose": _pose(item), "size": size})
    if not collisions:
        raise ValueError(f"At least one explicit collision is required for {name}")
    return {
        "name": name,
        "source_link": link.get("name"),
        "position": position,
        "mass": mass,
        "inertia": inertia,
        "center_of_mass": _translation(inertial),
        "collisions": collisions,
    }


def _sensor(sensor: ET.Element) -> dict:
    result = {"name": sensor.get("name"), "type": sensor.get("type"), "pose": _pose(sensor)}
    result["update_rate"] = float(sensor.findtext("update_rate", "0"))
    if sensor.find("camera") is not None:
        result.update(
            horizontal_fov=float(sensor.findtext("camera/horizontal_fov")),
            width=int(sensor.findtext("camera/image/width")),
            height=int(sensor.findtext("camera/image/height")),
            near=float(sensor.findtext("camera/clip/near")),
            far=float(sensor.findtext("camera/clip/far")),
        )
    return result


def load_x500_spec(px4_dir: Path) -> dict:
    """Read the known X500 + ICON camera/lidar model into a JSON-compatible dict.

    All positions are meters in the FLU base_link frame. In particular the
    x500_base model's +0.24 m spawn offset is removed from camera include poses;
    a joint's pose locates its anchor and does not reposition its child link.
    This loader fails on unsupported structural/inertial changes rather than
    silently replacing them with guessed physical values.
    """
    models_dir = Path(px4_dir).expanduser().resolve() / "Tools/simulation/gz/models"
    sources = [models_dir / name / "model.sdf" for name in ("x500_base", "x500", "OakD-Lite")]
    sources.append(ICON_MODEL)
    base, vehicle, oak, wrapper = [_model(path) for path in sources]
    _translation(wrapper)
    if len(vehicle.findall("include")) != 1 or len(wrapper.findall("include")) != 2 or base.findall("include") or oak.findall("include"):
        raise ValueError("Only x500 -> x500_base plus ICON's OakD-Lite merge includes are supported")
    base_include = _include(vehicle, "x500_base")
    vehicle_include = _include(wrapper, "x500")
    camera_include = _include(wrapper, "OakD-Lite")
    base_model_pos = _add(_include_position(vehicle_include, vehicle), _include_position(base_include, base))
    base_links = {link.get("name"): link for link in base.findall("link")}
    if set(base_links) != {"base_link", "rotor_0", "rotor_1", "rotor_2", "rotor_3"}:
        raise ValueError("Expected base_link and four numbered rotor links in x500_base")
    if [link.get("name") for link in oak.findall("link")] != ["camera_link"] or [link.get("name") for link in wrapper.findall("link")] != ["lidar_link"]:
        raise ValueError("Expected exactly camera_link in OakD-Lite and lidar_link in ICON wrapper")
    base_origin = _add(base_model_pos, _translation(base_links["base_link"]))
    bodies = [_body(base_links["base_link"], "body", [0.0, 0.0, 0.0])]
    rotors = []
    motor_plugins = [plugin for plugin in vehicle.findall("plugin") if plugin.get("name") == "gz::sim::systems::MulticopterMotorModel"]
    if len(motor_plugins) != 4:
        raise ValueError("Expected exactly four Gazebo motor model plugins")
    motor_by_index = {int(plugin.findtext("motorNumber", "-1")): plugin for plugin in motor_plugins}
    if set(motor_by_index) != set(range(4)):
        raise ValueError("Motor indices must be 0, 1, 2, 3")
    joints = {joint.get("name"): joint for joint in base.findall("joint")}
    if set(joints) != {f"rotor_{index}_joint" for index in range(4)}:
        raise ValueError("Expected exactly four rotor joints")
    parameter_names = {
        "thrust_coefficient": "motorConstant", "moment_constant": "momentConstant",
        "max_velocity": "maxRotVelocity", "time_constant_up": "timeConstantUp",
        "time_constant_down": "timeConstantDown", "drag_coefficient": "rotorDragCoefficient",
        "rolling_moment_coefficient": "rollingMomentCoefficient", "visual_slowdown": "rotorVelocitySlowdownSim",
    }
    for index in range(4):
        link_name = f"rotor_{index}"
        link, motor, joint = base_links[link_name], motor_by_index[index], joints[f"{link_name}_joint"]
        if joint.get("type") != "revolute" or joint.findtext("parent") != "base_link" or joint.findtext("child") != link_name:
            raise ValueError(f"Unsupported rotor joint {index}")
        if _numbers(joint.findtext("axis/xyz"), 3) != [0.0, 0.0, 1.0] or any(_pose(joint)):
            raise ValueError("Only rotor-local Z joints at the rotor link origin are supported")
        if motor.findtext("linkName") != link_name or motor.findtext("jointName") != f"{link_name}_joint" or motor.findtext("motorType") != "velocity":
            raise ValueError(f"Unsupported motor linkage or input type at index {index}")
        direction = motor.findtext("turningDirection")
        if direction not in ("cw", "ccw"):
            raise ValueError(f"Invalid motor turning direction {direction}")
        position = _sub(_add(base_model_pos, _translation(link)), base_origin)
        body = _body(link, f"rotor{index}", position)
        bodies.append(body)
        rotor = {key: body[key] for key in ("position", "mass", "inertia", "center_of_mass")}
        rotor.update(index=index, turning_direction=direction)
        for key, sdf_name in parameter_names.items():
            rotor[key] = float(motor.findtext(sdf_name, "nan"))
            if not math.isfinite(rotor[key]) or rotor[key] < 0:
                raise ValueError(f"Invalid motor parameter {sdf_name}")
        if min(rotor[key] for key in ("thrust_coefficient", "max_velocity", "time_constant_up", "time_constant_down", "visual_slowdown")) <= 0:
            raise ValueError("Thrust coefficient, speed limit and motor time constants must be positive")
        rotors.append(rotor)
    camera = oak.find("link")
    camera_pos = _sub(_add(_include_position(camera_include, oak), _translation(camera)), base_origin)
    camera_body = _body(camera, "camera_link", camera_pos)
    camera_body["sensors"] = [_sensor(sensor) for sensor in camera.findall("sensor")]
    depth_sensors = [sensor for sensor in camera_body["sensors"] if sensor["type"] == "depth_camera"]
    if len(depth_sensors) != 1 or any(depth_sensors[0]["pose"][3:]):
        raise ValueError("Expected one forward-facing OakD-Lite depth camera")
    depth_camera = dict(depth_sensors[0])
    depth_camera["position"] = _add(camera_pos, depth_camera["pose"][:3])
    depth_camera["link_position"] = camera_pos
    bodies.append(camera_body)
    lidar = wrapper.find("link")
    lidar_pose = lidar.find("pose")
    lidar_pos = _translation(lidar, ("", "base_link"))
    if lidar_pose is None or lidar_pose.get("relative_to", "") != "base_link":
        lidar_pos = _sub(lidar_pos, base_origin)
    lidar_body = _body(lidar, "lidar_link", lidar_pos)
    lidar_body["sensors"] = [_sensor(sensor) for sensor in lidar.findall("sensor")]
    bodies.append(lidar_body)
    fixed = wrapper.findall("joint")
    if len(fixed) != 2 or {(joint.findtext("parent"), joint.findtext("child"), joint.get("type")) for joint in fixed} != {("base_link", "camera_link", "fixed"), ("base_link", "lidar_link", "fixed")}:
        raise ValueError("Expected fixed camera and lidar mounts on base_link")
    for joint in fixed:
        _pose(joint, ("", "base_link"))
    total_mass = sum(body["mass"] for body in bodies)
    center_of_mass = [sum(body["mass"] * (body["position"][axis] + body["center_of_mass"][axis]) for body in bodies) / total_mass for axis in range(3)]
    return {
        "model": "icon_x500_depth", "frame": "FLU", "total_mass": total_mass,
        "center_of_mass": center_of_mass, "max_thrust": sum(rotor["thrust_coefficient"] * rotor["max_velocity"] ** 2 for rotor in rotors),
        "rotor_positions": [rotor["position"] for rotor in rotors], "rotors": rotors, "bodies": bodies,
        "camera": depth_camera, "lidar": lidar_body,
        "source_files": [{"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()} for path in sources],
        "approximations": [
            "DAE/STL visuals are replaced by colored SDF box collision primitives; collision dimensions and poses are retained.",
            "Gazebo ODE contact parameters are not translated into PhysX contact parameters.",
            "The USD contains rigid bodies and joints; sensor, odometry, motor and motor-failure plugins require launcher implementations.",
        ],
    }


def build_x500_usd(px4_dir: Path, output: Path) -> dict:
    """Write a floating X500 articulation and return its model manifest.

    Requires pxr from Isaac Sim (call after SimulationApp startup). Reading the
    spec requires only Python's standard library. No asset downloads are used.
    """
    return build_vehicle_usd(load_x500_spec(px4_dir), output, root_name="X500")


def build_vehicle_usd(spec: dict, output: Path, root_name: str) -> dict:
    """Author a floating multirotor with explicit inertials and local primitives.

    Geometry defaults to box collisions used as visuals for the SDF port.
    New models can supply separate visuals and cylinder collision primitives.
    Body names retain the /body and /rotorN contract required by Pegasus.
    """
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    root_path = f"/{root_name}"
    output = Path(output).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(output))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, root_path)
    stage.SetDefaultPrim(root.GetPrim())
    # Pegasus' dynamic-control API locates the articulation by the vehicle
    # container path, as in its shipped Iris asset.
    articulation_prim = root.GetPrim()
    if spec.get("arm"):
        # A container root lets PhysX choose the centre of the joint tree.
        # With the arm attached that is arm_link0, which reverses joint0.
        # Anchor the floating articulation explicitly at the drone body.
        articulation_prim = UsdGeom.Xform.Define(stage, f"{root_path}/body").GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(articulation_prim)
    if spec.get("arm"):
        # Author the installed PhysX schema without requiring its Python
        # bindings for offline USD construction. Adjacent joint pairs are
        # filtered below; other links must not pass through the drone.
        articulation_prim.AddAppliedSchema("PhysxArticulationAPI")
        articulation_prim.CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(True)
    for body in spec["bodies"]:
        path = f"{root_path}/{body['name']}"
        xform = UsdGeom.Xform.Define(stage, path)
        xform.AddTranslateOp().Set(Gf.Vec3d(*body["position"]))
        if "orientation" in body:
            xform.AddOrientOp().Set(Gf.Quatf(*body["orientation"]))
        UsdPhysics.RigidBodyAPI.Apply(xform.GetPrim())
        mass_api = UsdPhysics.MassAPI.Apply(xform.GetPrim())
        mass_api.CreateMassAttr(body["mass"])
        mass_api.CreateCenterOfMassAttr(Gf.Vec3f(*body["center_of_mass"]))
        mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*body["inertia"]))
        mass_api.CreatePrincipalAxesAttr(Gf.Quatf(1.0))
        color = (0.16, 0.2, 0.24) if body["name"] == "body" else (0.2, 0.5, 0.8)
        if body["name"].startswith("rotor"):
            color = (0.9, 0.24, 0.12) if int(body["name"][-1]) in (0, 2) else (0.1, 0.12, 0.15)
        def add_geometry(shape, geometry_path, collidable):
            kind = shape.get("type", "box")
            if kind == "box":
                geometry = UsdGeom.Cube.Define(stage, geometry_path)
                geometry.CreateSizeAttr(1.0)
                scale = shape["size"]
            elif kind == "cylinder":
                geometry = UsdGeom.Cylinder.Define(stage, geometry_path)
                geometry.CreateAxisAttr("Z")
                geometry.CreateRadiusAttr(shape["radius"])
                geometry.CreateHeightAttr(shape["height"])
                scale = None
            else:
                raise ValueError(f"Unsupported primitive: {kind}")
            pose = shape.get("pose", [0.0] * 6)
            geometry.AddTranslateOp().Set(Gf.Vec3d(*pose[:3]))
            geometry.AddRotateXYZOp().Set(Gf.Vec3f(*(math.degrees(value) for value in pose[3:])))
            if scale is not None:
                geometry.AddScaleOp().Set(Gf.Vec3d(*scale))
            geometry.CreateDisplayColorAttr([Gf.Vec3f(*shape.get("color", color))])
            if collidable:
                UsdPhysics.CollisionAPI.Apply(geometry.GetPrim())
                if body.get("joint"):
                    geometry.GetPrim().AddAppliedSchema("PhysxCollisionAPI")
                    geometry.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(.001)
                    geometry.GetPrim().CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
                if "visuals" in body:
                    geometry.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
            return geometry

        for index, collision in enumerate(body["collisions"]):
            add_geometry(collision, f"{path}/geometry_{index}", True)
        for index, visual in enumerate(body.get("visuals", [])):
            add_geometry(visual, f"{path}/{visual.get('name', f'visual_{index}')}", False)
        if spec.get("arm") and body["name"] == spec["arm"]["transducer_body"]:
            frame = UsdGeom.Xform.Define(stage, f"{path}/contact_face")
            frame.AddTranslateOp().Set(Gf.Vec3d(*spec["arm"]["face_position_in_tool"]))
        if body["name"] == "body":
            continue
        attachment = body.get("joint")
        if attachment:
            joint_path = f"{root_path}/{attachment['name']}"
            if attachment["type"] == "revolute":
                joint = UsdPhysics.RevoluteJoint.Define(stage, joint_path)
                joint.CreateAxisAttr(attachment["axis"])
                joint.CreateLowerLimitAttr(math.degrees(attachment["lower_limit"]))
                joint.CreateUpperLimitAttr(math.degrees(attachment["upper_limit"]))
                settings = attachment["drive"]
                drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
                drive.CreateTypeAttr("force")
                # USD angular drives use degrees; the physical configuration
                # expresses spring/damper gains in torque per radian.
                drive.CreateStiffnessAttr(settings["stiffness"] * math.pi / 180)
                drive.CreateDampingAttr(settings["damping"] * math.pi / 180)
                drive.CreateMaxForceAttr(settings["max_force"])
                drive.CreateTargetPositionAttr(math.degrees(settings["target_position"]))
                joint.GetPrim().AddAppliedSchema("PhysxJointAPI")
                joint.GetPrim().CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(math.degrees(settings["max_velocity"]))
            else:
                joint = UsdPhysics.FixedJoint.Define(stage, joint_path)
            joint.CreateBody0Rel().SetTargets([f"{root_path}/{attachment['parent']}"])
            joint.CreateBody1Rel().SetTargets([path])
            joint.CreateLocalPos0Attr(Gf.Vec3f(*attachment["local_pos0"]))
            joint.CreateLocalPos1Attr(Gf.Vec3f(*attachment["local_pos1"]))
            joint.CreateLocalRot0Attr(Gf.Quatf(1.0))
            joint.CreateLocalRot1Attr(Gf.Quatf(1.0))
            joint.CreateCollisionEnabledAttr(False)
            continue
        if body["name"].startswith("rotor"):
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"{root_path}/joint{body['name'][-1]}")
            joint.CreateAxisAttr("Z")
        else:
            joint = UsdPhysics.FixedJoint.Define(stage, f"{root_path}/{body['name']}_mount")
        joint.CreateBody0Rel().SetTargets([f"{root_path}/body"])
        joint.CreateBody1Rel().SetTargets([path])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*body["position"]))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
        joint.CreateLocalRot0Attr(Gf.Quatf(1.0))
        joint.CreateLocalRot1Attr(Gf.Quatf(1.0))
        joint.CreateCollisionEnabledAttr(False)
    stage.GetRootLayer().Save()
    spec["usd_path"] = str(output)
    return spec


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, help="Build USD here; omit to inspect source model only")
    args = parser.parse_args()
    spec = build_x500_usd(args.px4_dir, args.output) if args.output else load_x500_spec(args.px4_dir)
    print(json.dumps(spec, indent=2))


if __name__ == "__main__":
    main()
