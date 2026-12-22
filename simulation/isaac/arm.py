"""Editable underside planar 3R manipulator with a fixed transducer.

Link frames originate at their proximal hinge with +X along the link. Every
hinge turns about +Y: positive angles swing +X toward -Z in drone FLU axes.
No geometry is animated: the USD builder authors rigid links and force drives.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path


DEFAULT_ARM_CONFIG = Path(__file__).with_name("models") / "planar_arm.json"


def _number(value, name, positive=False):
    result = float(value)
    if not math.isfinite(result) or (positive and result <= 0):
        raise ValueError(f"{name} must be {'positive and ' if positive else ''}finite")
    return result


def _triple(values, name, positive=False):
    if len(values) != 3:
        raise ValueError(f"{name} must contain exactly three values")
    return [_number(v, name, positive) for v in values]


def load_arm_config(path=None):
    config = json.loads(Path(path or DEFAULT_ARM_CONFIG).read_text())
    if config["schema_version"] != 1:
        raise ValueError("Unsupported arm configuration schema")
    if len(config["links"]) != 3 or len(config["joints"]) != 3:
        raise ValueError("The planar arm requires three links and three revolute joints")
    mount = config["mount"]
    mount["position_m"] = _triple(mount["position_m"], "mount position")
    mount["first_joint_offset_m"] = _triple(mount["first_joint_offset_m"], "joint offset")
    mount["size_m"] = _triple(mount["size_m"], "mount size", True)
    mount["mass_kg"] = _number(mount["mass_kg"], "mount mass", True)
    for link in config["links"]:
        for key in ("length_m", "width_m", "height_m", "mass_kg"):
            link[key] = _number(link[key], key, True)
    for joint in config["joints"]:
        if joint["axis"] != "Y":
            raise ValueError("All three joints must have parallel Y axes")
        for key in ("lower_limit_rad", "upper_limit_rad"):
            joint[key] = _number(joint[key], key)
        if joint["lower_limit_rad"] >= joint["upper_limit_rad"]:
            raise ValueError("Joint lower limit must be below its upper limit")
        for key in ("stiffness_nm_per_rad", "damping_nm_s_per_rad", "max_torque_nm", "max_velocity_rad_s"):
            joint[key] = _number(joint[key], key, True)
    for key in ("radius_m", "length_m", "mass_kg"):
        config["transducer"][key] = _number(config["transducer"][key], key, True)
    config["initial_positions_rad"] = _triple(config["initial_positions_rad"], "initial positions")
    for angle, joint in zip(config["initial_positions_rad"], config["joints"]):
        if not joint["lower_limit_rad"] <= angle <= joint["upper_limit_rad"]:
            raise ValueError("Initial arm position is outside joint limits")
    force = config["contact_task"]["desired_normal_force_n"]
    if force is not None:
        config["contact_task"]["desired_normal_force_n"] = _number(force, "contact force", True)
    return config


def rotate_y(vector, angle):
    x, y, z = vector
    c, s = math.cos(angle), math.sin(angle)
    return [c*x+s*z, y, -s*x+c*z]


def _add(a, b):
    return [x+y for x, y in zip(a, b)]


def forward_kinematics(config, positions_rad):
    angles = _triple(positions_rad, "joint positions")
    origin = _add(config["mount"]["position_m"], config["mount"]["first_joint_offset_m"])
    origins, orientations, centers, cumulative = [], [], [], []
    angle = 0.0
    for position, link in zip(angles, config["links"]):
        angle += position
        cumulative.append(angle)
        origins.append(list(origin))
        orientations.append([math.cos(angle/2), 0.0, math.sin(angle/2), 0.0])
        centers.append(_add(origin, rotate_y([link["length_m"]/2, 0, 0], angle)))
        origin = _add(origin, rotate_y([link["length_m"], 0, 0], angle))
    length = config["transducer"]["length_m"]
    return {
        "origins": origins, "orientations": orientations, "centers_of_mass": centers,
        "cumulative_angles": cumulative,
        "transducer_center": _add(origin, rotate_y([length/2, 0, 0], angle)),
        "face_position": _add(origin, rotate_y([length, 0, 0], angle)),
        "face_normal": rotate_y([1, 0, 0], angle),
    }


def _box_body(name, size, mass, position, local_center=(0, 0, 0)):
    x, y, z = size
    shape = {"type": "box", "name": "link_geometry", "size": size,
             "pose": [*local_center, 0, 0, 0], "color": [.22, .35, .43]}
    return {"name": name, "position": position, "center_of_mass": list(local_center), "mass": mass,
            "inertia": [mass*(y*y+z*z)/12, mass*(x*x+z*z)/12, mass*(x*x+y*y)/12],
            "collisions": [shape], "visuals": [shape]}


def _fixed(name, parent, pos0, pos1=(0, 0, 0)):
    return {"name": name, "parent": parent, "type": "fixed", "local_pos0": pos0, "local_pos1": list(pos1)}


def _aggregate(bodies):
    """Rotate local inertia and apply the parallel-axis theorem at assembly COM."""
    mass = sum(b["mass"] for b in bodies)
    entries = []
    for body in bodies:
        w, x, y, z = body.get("orientation", [1, 0, 0, 0])
        rotation = [[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                    [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                    [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]
        center = [body["position"][i]+sum(rotation[i][j]*body["center_of_mass"][j] for j in range(3)) for i in range(3)]
        inertia = [[sum(rotation[i][k]*body["inertia"][k]*rotation[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
        entries.append((body["mass"], center, inertia))
    center = [sum(m*c[i] for m, c, _ in entries)/mass for i in range(3)]
    tensor = [[0.0]*3 for _ in range(3)]
    for m, c, inertia in entries:
        offset = [c[i]-center[i] for i in range(3)]
        for i in range(3):
            for j in range(3):
                tensor[i][j] += inertia[i][j]+m*((sum(v*v for v in offset) if i == j else 0)-offset[i]*offset[j])
    return mass, center, tensor


def attach_planar_arm(spec, config_path=None):
    if spec.get("arm"):
        raise ValueError("Vehicle already has an arm")
    path = Path(config_path or DEFAULT_ARM_CONFIG).expanduser().resolve()
    config = load_arm_config(path)
    result = copy.deepcopy(spec)
    fk = forward_kinematics(config, config["initial_positions_rad"])
    mount = config["mount"]
    bodies = [_box_body("arm_mount", mount["size_m"], mount["mass_kg"], mount["position_m"])]
    bodies[0]["joint"] = _fixed("arm_mount_joint", "body", mount["position_m"])
    names = []
    for i, (link, joint, q) in enumerate(zip(config["links"], config["joints"], config["initial_positions_rad"])):
        length = link["length_m"]
        body = _box_body(f"arm_link{i}", [length, link["width_m"], link["height_m"]],
                         link["mass_kg"], fk["origins"][i], [length/2, 0, 0])
        body["orientation"] = fk["orientations"][i]
        names.append(f"arm_joint{i}")
        body["joint"] = {
            "name": names[-1], "type": "revolute", "axis": "Y",
            "parent": f"arm_link{i-1}" if i else "arm_mount",
            "local_pos0": [config["links"][i-1]["length_m"], 0, 0] if i else mount["first_joint_offset_m"],
            "local_pos1": [0, 0, 0], "lower_limit": joint["lower_limit_rad"], "upper_limit": joint["upper_limit_rad"],
            "drive": {"stiffness": joint["stiffness_nm_per_rad"], "damping": joint["damping_nm_s_per_rad"],
                      "max_force": joint["max_torque_nm"], "target_position": q, "max_velocity": joint["max_velocity_rad_s"]},
        }
        bodies.append(body)
    tool = config["transducer"]
    m, r, length = tool["mass_kg"], tool["radius_m"], tool["length_m"]
    shape = {"type": "cylinder", "name": "transducer_geometry", "radius": r, "height": length,
             "pose": [0, 0, 0, 0, math.pi/2, 0], "color": [.72, .73, .76]}
    face = {"type": "cylinder", "name": "contact_face_visual", "radius": r*.95, "height": .0002,
            "pose": [length/2, 0, 0, 0, math.pi/2, 0], "color": [.16, .65, .35]}
    bodies.append({
        "name": "transducer", "position": fk["transducer_center"], "orientation": fk["orientations"][-1],
        "mass": m, "center_of_mass": [0, 0, 0],
        "inertia": [m*r*r/2, m*(3*r*r+length*length)/12, m*(3*r*r+length*length)/12],
        "collisions": [shape], "visuals": [shape, face],
        "joint": _fixed("transducer_mount", "arm_link2", [config["links"][-1]["length_m"], 0, 0], [-length/2, 0, 0]),
    })
    result["bodies"].extend(bodies)
    result["total_mass"], result["center_of_mass"], result["inertia_at_com"] = _aggregate(result["bodies"])
    result["model"] += "_planar_3r"
    result["asset_name"] = "fast250_arm"
    result["display_name"] += " + underside 3R transducer arm"
    result["arm"] = {
        "configuration": config, "joint_names": names, "initial_positions": config["initial_positions_rad"],
        "mass": sum(b["mass"] for b in bodies), "initial_kinematics": fk,
        "transducer_body": "transducer", "face_position_in_tool": [length/2, 0, 0],
        "face_normal_in_tool": [1, 0, 0], "desired_normal_force_n": config["contact_task"]["desired_normal_force_n"],
    }
    result["source_files"].append({"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    result["approximations"].extend([
        "Arm link masses include estimated actuator/wiring mass; all arm dimensions, masses and actuator limits are provisional.",
        "Assembly inertia and PX4 allocation use the initial arm pose. Physical COM changes during motion; PX4 allocation is not retuned each tick.",
        "Arm self-collision is enabled except adjacent joint pairs. Full joint-range clearance and final landing posture remain to be designed.",
        "Contact force requirement and physical transducer compliance are unknown. No contact-hold policy is implied by this prototype.",
    ])
    return result
