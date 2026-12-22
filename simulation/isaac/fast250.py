"""Provisional camera-free FAST-Lab QAV250 with a cased Intel NUC.

Dimensions with a reference and estimated parameters are distinguished in the
editable JSON and manifest. This is a component-based approximation, not an
import of complete aircraft CAD or a calibrated model of ICON's real drone.
No Isaac dependency is required to inspect the mass and inertia model.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path


DEFAULT_CONFIG = Path(__file__).with_name("models") / "fast250.json"
HARDWARE_REFERENCE = "https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/8ff64274b161bb829653faf5946656658e7e2c9f/"
CARBON = [0.065, 0.075, 0.085]
BLACK = [0.025, 0.030, 0.035]
SILVER = [0.40, 0.43, 0.47]


def _positive(value, name):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise ValueError(f"{name} must be positive and finite")
    return result


def _vector(value, name, positive=False):
    result = [float(v) for v in value]
    if len(result) != 3 or not all(math.isfinite(v) for v in result):
        raise ValueError(f"{name} must contain three finite numbers")
    if positive and min(result) <= 0:
        raise ValueError(f"{name} dimensions must be positive")
    return result


def _box(name, size, position, mass=0.0, color=CARBON, yaw=0.0):
    return {"name": name, "type": "box", "size": list(size),
            "pose": [*position, 0.0, 0.0, yaw], "mass": mass, "color": color}


def _cylinder(name, radius, height, position, mass=0.0, color=BLACK):
    return {"name": name, "type": "cylinder", "radius": radius, "height": height,
            "pose": [*position, 0.0, 0.0, 0.0], "mass": mass, "color": color}


def _inertia(part):
    """Part tensor in body axes; primitive centers are also mass centers."""
    mass = part["mass"]
    if part["type"] == "box":
        x, y, z = part["size"]
        ix, iy, iz = (mass * (y*y + z*z) / 12,
                      mass * (x*x + z*z) / 12,
                      mass * (x*x + y*y) / 12)
    else:
        r, h = part["radius"], part["height"]
        ix = iy = mass * (3*r*r + h*h) / 12
        iz = mass * r*r / 2
    c, s = math.cos(part["pose"][5]), math.sin(part["pose"][5])
    return [[c*c*ix+s*s*iy, c*s*(ix-iy), 0.0],
            [c*s*(ix-iy), s*s*ix+c*c*iy, 0.0], [0.0, 0.0, iz]]


def _mass_properties(parts):
    mass = sum(part["mass"] for part in parts)
    center = [sum(p["mass"] * p["pose"][i] for p in parts) / mass for i in range(3)]
    tensor = [[0.0] * 3 for _ in range(3)]
    for part in parts:
        local = _inertia(part)
        offset = [part["pose"][i] - center[i] for i in range(3)]
        distance2 = sum(v*v for v in offset)
        for i in range(3):
            for j in range(3):
                tensor[i][j] += local[i][j] + part["mass"] * (
                    (distance2 if i == j else 0.0) - offset[i]*offset[j])
    return mass, center, tensor


def _body(name, position, parts, visuals=None):
    mass, center, tensor = _mass_properties(parts)
    # The symmetric frame and each payload box have principal axes parallel to
    # FLU. Avoid silently discarding products if future frame edits break this.
    if any(abs(tensor[i][j]) > 1e-12 for i in range(3) for j in range(3) if i != j):
        raise ValueError(f"{name}: non-diagonal local inertia requires principal-axis decomposition")
    return {"name": name, "position": position, "mass": mass,
            "center_of_mass": center, "inertia": [tensor[i][i] for i in range(3)],
            "collisions": parts, "visuals": parts if visuals is None else visuals}


def load_fast250_spec(config_path: Path | None = None) -> dict:
    path = Path(config_path or DEFAULT_CONFIG).expanduser().resolve()
    config = json.loads(path.read_text())
    if config["schema_version"] != 1:
        raise ValueError("Unsupported Fast250 configuration schema")
    geometry, frame, motor = config["geometry"], config["frame"], config["motor_model"]
    for section in (frame, motor):
        for key, value in section.items():
            if key.endswith(("_kg", "_each", "_s", "_m")) and isinstance(value, (int, float)):
                _positive(value, key)
    diagonal = _positive(geometry["diagonal_motor_spacing_m"], "diagonal motor spacing")
    front_back = _positive(geometry["motor_front_back_spacing_m"], "front/back motor spacing")
    if front_back >= diagonal:
        raise ValueError("Front/back motor spacing must be smaller than diagonal spacing")
    x, y = front_back / 2, math.sqrt(diagonal**2 - front_back**2) / 2
    z = _positive(geometry["motor_plane_z_m"], "motor plane height")
    diameter = _positive(geometry["propeller_diameter_m"], "propeller diameter")
    if diameter >= min(front_back, 2*y):
        raise ValueError("Adjacent propeller disks overlap")
    positions = [[x, -y, z], [-x, y, z], [x, y, z], [-x, -y, z]]
    lower = _vector(frame["lower_plate_size_m"], "lower plate", True)
    upper = _vector(frame["upper_plate_size_m"], "upper plate", True)
    top_z = frame["upper_plate_z_m"]
    parts = [
        _box("lower_plate", lower, [0, 0, 0], frame["lower_plate_mass_kg"]),
        _box("upper_plate", upper, [0, 0, top_z], frame["upper_plate_mass_kg"]),
        _box("flight_controller", [.038, .038, .016], [0, 0, -.012], frame["flight_controller_mass_kg"], [0.10, .14, .17]),
        _box("receiver", [.025, .015, .008], [0, 0, -.025], frame["receiver_mass_kg"]),
        _box("wiring_mounts_fasteners", [.100, .048, .008], [0, 0, -.004], frame["wiring_mounts_fasteners_mass_kg"]),
    ]
    for i, (rx, ry, rz) in enumerate(positions):
        anchor = [math.copysign(.042, rx), math.copysign(.018, ry)]
        dx, dy = rx-anchor[0], ry-anchor[1]
        length = math.hypot(dx, dy)
        midpoint = [(rx+anchor[0])/2, (ry+anchor[1])/2, 0.0]
        yaw = math.atan2(dy, dx)
        parts.extend([
            _box(f"arm{i}", [length+.018, .020, .004], midpoint, frame["arm_mass_kg_each"], yaw=yaw),
            _cylinder(f"motor{i}", .014, .025, [rx, ry, rz-.0145], frame["motor_mass_kg_each"], SILVER),
            _box(f"esc{i}", [.032, .012, .006], [*midpoint[:2], .006], frame["esc_mass_kg_each"], BLACK, yaw),
            _cylinder(f"leg{i}", .004, .064, [math.copysign(.060, rx), math.copysign(.024, ry), -.034], frame["leg_mass_kg_each"], SILVER),
        ])
    # Cosmetic standoffs are included in the lumped fastener mass above.
    body_visuals = list(parts)
    for sx in (-1, 1):
        for sy in (-1, 1):
            body_visuals.append(_cylinder(f"standoff_{sx+1}_{sy+1}", .0025, top_z, [sx*.055, sy*.024, top_z/2], color=SILVER))
    bodies = [_body("body", [0.0, 0.0, 0.0], parts, body_visuals)]
    rotors = []
    for i, position in enumerate(positions):
        prop_mass = _positive(motor["propeller_mass_kg_each"], "propeller mass")
        # A thin disk approximates each three-blade prop's mass distribution and
        # swept collision envelope; three blades are drawn without joint drive.
        disk = _cylinder("propeller_disk", diameter/2, .0015, [0, 0, 0], prop_mass)
        color = [.85, .21, .08] if i in (0, 2) else [.08, .10, .12]
        visuals = [_cylinder("hub", .007, .004, [0, 0, 0], color=color)]
        for blade in range(3):
            angle = blade*2*math.pi/3
            radius = diameter*.25
            visuals.append(_box(f"blade{blade}", [diameter*.48, .012, .0015],
                                [radius*math.cos(angle), radius*math.sin(angle), 0], color=color, yaw=angle))
        body = _body(f"rotor{i}", position, [disk], visuals)
        bodies.append(body)
        rotors.append({
            "index": i, "position": position, "mass": body["mass"],
            "inertia": body["inertia"], "center_of_mass": body["center_of_mass"],
            "turning_direction": "ccw" if i < 2 else "cw",
            "thrust_coefficient": motor["max_thrust_n_each"] / motor["max_velocity_rad_s"]**2,
            "max_velocity": motor["max_velocity_rad_s"], "moment_constant": motor["moment_constant_m"],
            "time_constant_up": motor["time_constant_up_s"], "time_constant_down": motor["time_constant_down_s"],
        })
    for name in ("nuc", "battery"):
        payload = config[name]
        size = _vector(payload["size_m"], name, True)
        position = _vector(payload["position_m"], f"{name} position")
        mass = _positive(payload["mass_kg"], f"{name} mass")
        shape = _box(f"{name}_case", size, [0, 0, 0], mass, BLACK if name == "nuc" else [.08, .28, .55])
        visuals = [shape]
        if name == "nuc":
            # Ports and lid make the retained computer recognizable. Their mass
            # is already contained in the uniform case approximation.
            visuals.append(_box("lid", [size[0]-.002, size[1]-.002, .001], [0, 0, size[2]/2], color=[.16, .18, .20]))
            for side in (-1, 1):
                for vent in range(9):
                    visuals.append(_box(f"vent_{side+1}_{vent}", [.004, .001, .011],
                                        [-.040+vent*.010, side*(size[1]/2+.0001), 0], color=SILVER))
            for port in range(2):
                visuals.append(_box(f"usb{port}", [.001, .013, .006],
                                    [size[0]/2+.0001, -.016+port*.032, -.006], color=[.04, .25, .65]))
        else:
            for sx in (-1, 1):
                visuals.append(_box(f"strap_{sx+1}", [.009, size[1]+.002, .001], [sx*.030, 0, size[2]/2+.0005], color=BLACK))
        bodies.append(_body(name, position, [shape], visuals))

    total_mass = sum(body["mass"] for body in bodies)
    center = [sum(b["mass"]*(b["position"][i]+b["center_of_mass"][i]) for b in bodies)/total_mass for i in range(3)]
    tensor = [[0.0]*3 for _ in range(3)]
    for body in bodies:
        offset = [body["position"][i]+body["center_of_mass"][i]-center[i] for i in range(3)]
        for i in range(3):
            for j in range(3):
                tensor[i][j] += (body["inertia"][i] if i == j else 0) + body["mass"]*((sum(v*v for v in offset) if i == j else 0)-offset[i]*offset[j])
    return {
        "model": config["model"], "display_name": "Fast-Drone-250 (cased NUC, no camera)",
        "fidelity": "approximate", "frame": "FLU", "ros_namespace": "/isaac/fast250", "spawn_height": .16,
        "total_mass": total_mass, "center_of_mass": center, "inertia_at_com": tensor,
        "max_thrust": 4*motor["max_thrust_n_each"], "rotors": rotors,
        "rotor_positions": positions, "bodies": bodies, "camera": None, "lidar": None,
        "configuration": config,
        "source_files": [{"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}],
        "references": [
            HARDWARE_REFERENCE + "readme_en.pdf",
            HARDWARE_REFERENCE + "purchase_list.xlsx",
            "https://www.intel.com/content/dam/support/us/en/documents/intel-nuc/NUC11TN_TechProdSpec.pdf",
        ],
        "approximations": [
            "Camera-free mass assumes the reported ICON 1.6 kg included a 0.075 kg D435; camera mount/cable mass is unmeasured.",
            "NUC case envelope and 250 mm diagonal are sourced; frame shape, square motor spacing, battery envelope and component placement are approximate.",
            "Component masses, motor limits, torque coefficient and motor lag are uncalibrated; see editable configuration.",
            "Inertia is computed from uniform component primitives with the parallel-axis theorem; propellers use thin disks.",
            "No camera or lidar geometry, mass, sensors or ROS image topics are included. Aerodynamic drag and ground effect are not modeled.",
        ],
    }
