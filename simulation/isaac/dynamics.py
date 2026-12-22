"""Rotor dynamics and PX4 configuration shared by Isaac launchers and CPU tests.

The model consumes rotor dictionaries returned by the vehicle specification loaders.
It deliberately has no Isaac or Pegasus dependency. Its interface matches
Pegasus' thrust curve interface, including the fields used for allocation.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any


GRAVITY = 9.80665


def _finite_number(value: Any, name: str, *, positive: bool = False) -> float:
    number = float(value)
    if not math.isfinite(number) or (positive and number <= 0.0):
        qualifier = "positive and finite" if positive else "finite"
        raise ValueError(f"{name} must be {qualifier}")
    return number


class RotorDynamics:
    """Quadratic thrust with configurable asymmetric first-order motor lag.

    Speeds are nonnegative rad/s; thrust is along each rotor's local +Z axis.
    The returned yaw torque is in the drone's FLU body frame. A rotor spinning
    counterclockwise produces a negative reaction torque on the body.
    """

    def __init__(self, rotors: Sequence[Mapping[str, Any]]):
        if not rotors:
            raise ValueError("At least one rotor is required")
        self._num_rotors = len(rotors)
        self._rotor_constant: list[float] = []
        self._rolling_moment_coefficient: list[float] = []
        self._rot_dir: list[int] = []
        self.min_rotor_velocity = [0.0] * self._num_rotors
        self.max_rotor_velocity: list[float] = []
        self._time_constant_up: list[float] = []
        self._time_constant_down: list[float] = []

        for index, rotor in enumerate(rotors):
            if rotor.get("index", index) != index:
                raise ValueError("Rotors must be in consecutive motor index order")
            direction = rotor["turning_direction"]
            if direction not in ("cw", "ccw"):
                raise ValueError(f"Rotor {index} turning_direction must be cw or ccw")
            thrust_coefficient = _finite_number(
                rotor["thrust_coefficient"], "thrust_coefficient", positive=True
            )
            moment_constant = _finite_number(rotor["moment_constant"], "moment_constant")
            if moment_constant < 0.0:
                raise ValueError("moment_constant must be nonnegative")
            self._rotor_constant.append(thrust_coefficient)
            self._rolling_moment_coefficient.append(thrust_coefficient * moment_constant)
            self._rot_dir.append(-1 if direction == "ccw" else 1)
            self.max_rotor_velocity.append(
                _finite_number(rotor["max_velocity"], "max_velocity", positive=True)
            )
            self._time_constant_up.append(
                _finite_number(rotor["time_constant_up"], "time_constant_up", positive=True)
            )
            self._time_constant_down.append(
                _finite_number(rotor["time_constant_down"], "time_constant_down", positive=True)
            )
        self.reset()

    def set_input_reference(self, input_reference: Sequence[float]) -> None:
        """Set motor speed targets, clamped to each motor's operating range."""
        if len(input_reference) != self._num_rotors:
            raise ValueError(f"Expected {self._num_rotors} motor speed commands")
        targets = [
            _finite_number(value, f"motor command {index}")
            for index, value in enumerate(input_reference)
        ]
        self._input_reference = [
            max(0.0, min(target, maximum))
            for target, maximum in zip(targets, self.max_rotor_velocity)
        ]

    def update(self, state: Any, dt: float) -> tuple[list[float], list[float], float]:
        """Advance motor speeds by ``dt`` seconds and return thrusts, speeds, yaw.

        ``state`` is accepted for Pegasus compatibility; aerodynamic drag is
        handled separately by the vehicle's force application code.
        """
        dt = _finite_number(dt, "dt")
        if dt < 0.0:
            raise ValueError("dt must be nonnegative")
        for index in range(self._num_rotors):
            current = self._velocity[index]
            target = self._input_reference[index]
            time_constant = (
                self._time_constant_up[index]
                if target > current
                else self._time_constant_down[index]
            )
            # Exact first-order integration avoids timestep-dependent Euler error.
            current += (target - current) * -math.expm1(-dt / time_constant)
            self._velocity[index] = current
            self._force[index] = self._rotor_constant[index] * current * current
        self._rolling_moment = sum(
            coefficient * direction * speed * speed
            for coefficient, direction, speed in zip(
                self._rolling_moment_coefficient, self._rot_dir, self._velocity
            )
        )
        return list(self._force), list(self._velocity), self._rolling_moment

    def reset(self) -> None:
        """Clear commands and motor state when beginning a new simulation run."""
        self._input_reference = [0.0] * self._num_rotors
        self._velocity = [0.0] * self._num_rotors
        self._force = [0.0] * self._num_rotors
        self._rolling_moment = 0.0

    @property
    def rot_dir(self) -> list[int]:
        return list(self._rot_dir)

    @property
    def velocity(self) -> list[float]:
        return list(self._velocity)

    @property
    def force(self) -> list[float]:
        return list(self._force)

    @property
    def rolling_moment(self) -> float:
        return self._rolling_moment


def px4_environment(spec: Mapping[str, Any]) -> dict[str, str]:
    """Build quadrotor startup overrides using PX4's MAVLink simulator.

    PX4's ``rcS`` applies ``PX4_PARAM_*`` after loading its base airframe.
    ``none_iris`` supplies a multicopter startup sequence; these overrides replace
    its geometry and motor parameters with the selected vehicle specification.

    With ``THR_MDL_FAC=1``, PX4 converts normalized thrust to its square root.
    The launcher must map HIL motor values to ``omega = value * max_velocity``
    with zero offset. Consequently normalized collective thrust equals physical
    thrust divided by maximum thrust, including the hover setting below.
    """
    rotors = spec["rotors"]
    model = RotorDynamics(rotors)
    if model._num_rotors != 4:
        raise ValueError("The PX4 quadrotor configuration requires four rotors")
    mass = _finite_number(spec["total_mass"], "total_mass", positive=True)
    maximum_thrust = sum(
        coefficient * maximum * maximum
        for coefficient, maximum in zip(model._rotor_constant, model.max_rotor_velocity)
    )
    hover_thrust = mass * GRAVITY / maximum_thrust
    if hover_thrust >= 1.0:
        raise ValueError("Vehicle weight must be below maximum rotor thrust")
    center_of_mass = spec.get("center_of_mass", [0.0, 0.0, 0.0])
    if (not isinstance(center_of_mass, Sequence)
            or isinstance(center_of_mass, (str, bytes))
            or len(center_of_mass) != 3):
        raise ValueError("center_of_mass must have three finite coordinates")
    try:
        center_of_mass = [_finite_number(value, "center_of_mass") for value in center_of_mass]
    except (TypeError, ValueError) as error:
        raise ValueError("center_of_mass must have three finite coordinates") from error

    parameters: dict[str, float | int] = {
        "CA_AIRFRAME": 0,
        "CA_ROTOR_COUNT": 4,
        "THR_MDL_FAC": 1,
        "MPC_THR_HOVER": hover_thrust,
    }
    for index, rotor in enumerate(rotors):
        position = rotor["position"]
        if len(position) != 3:
            raise ValueError(f"Rotor {index} position must have three coordinates")
        # PX4 allocation uses lever arms from the entire vehicle's center of
        # gravity, not from the model's base_link origin. Payload placement and
        # camera removal can shift this even when rotor mounts do not move.
        x, y, z = [
            _finite_number(value, "rotor position") - center
            for value, center in zip(position, center_of_mass)
        ]
        prefix = f"CA_ROTOR{index}_"
        # FLU -> FRD: rotate pi radians around X; yaw reaction changes sign.
        parameters.update({
            prefix + "PX": x,
            prefix + "PY": -y,
            prefix + "PZ": -z,
            prefix + "AX": 0,
            prefix + "AY": 0,
            prefix + "AZ": -1,
            prefix + "CT": model._rotor_constant[index] * model.max_rotor_velocity[index] ** 2,
            prefix + "KM": -model.rot_dir[index] * float(rotor["moment_constant"]),
            f"PWM_MAIN_FUNC{index + 1}": 101 + index,
        })

    environment = {
        "PX4_SYS_AUTOSTART": "10016",
        "PX4_SIM_MODEL": "none_iris",
        "PX4_SIMULATOR": "mavlink",
    }
    environment.update({
        f"PX4_PARAM_{name}": format(value, ".12g") for name, value in parameters.items()
    })
    return environment
