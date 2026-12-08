"""Joint torques of a planned trajectory, estimated from NOVA's dynamic model of the
robot with the recursive Newton-Euler method. Pure math, no Kit dependency.

The estimate covers gravity and the links' own inertia. NOVA's model carries no
friction for most robots and the motors' inertia is left out, so a real robot
needs somewhat more.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from wandelbots.omni.manipulators.utils import compute_forward_kinematics_chain

#: Gravity in the robot's base frame [m/s^2]: a robot standing upright.
UPRIGHT_GRAVITY = (0.0, 0.0, -9.81)
# NOVA gives DH lengths and centres of mass in mm, whatever the unit of the stage,
# so this is no stage conversion.
_MM_TO_M = 0.001


@dataclass(frozen=True)
class RigidBody:
    """A body fixed to one link, in that link's DH frame."""

    mass: float  # kg
    center_of_mass: np.ndarray  # (3,) m
    inertia: np.ndarray  # (3, 3) kg m^2, about the centre of mass


def bodies_from_dynamic_models(models: Sequence[Any]) -> list[RigidBody]:
    """One body per link from NOVA ``DynamicModel`` entries, which give the centre
    of mass in mm and the inertia in kg m^2, both in the link's DH frame."""
    bodies = []
    for model in models:
        inertia = getattr(model, "inertia", None)
        bodies.append(
            RigidBody(
                mass=float(getattr(model, "mass", None) or 0.0),
                center_of_mass=np.asarray(
                    getattr(model, "center_of_mass", None) or [0.0, 0.0, 0.0],
                    dtype=float,
                )
                * _MM_TO_M,
                inertia=_inertia_matrix(inertia),
            )
        )
    return bodies


def _inertia_matrix(inertia: Any) -> np.ndarray:
    if inertia is None:
        return np.zeros((3, 3))

    def value(name: str) -> float:
        return float(getattr(inertia, name, None) or 0.0)

    xx, yy, zz = value("xx"), value("yy"), value("zz")
    xy, xz, yz = value("xy"), value("xz"), value("yz")
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


def joint_torques(
    dh_parameters: Sequence[Any],
    bodies: Sequence[RigidBody],
    joint_positions: Sequence[Sequence[float]],
    times: Sequence[float],
    gravity: Sequence[float] = UPRIGHT_GRAVITY,
) -> list[list[float]]:
    """The torque of every joint at every sample [Nm], one row per sample.

    Velocities and accelerations come from the samples by finite differences.
    A sample whose time does not rise, as during a dwell, takes the torques of the
    sample before it. Empty when a time is not a number, when fewer than three
    times rise, when a sample has fewer joints than the robot, or when the model
    has no body per joint.
    """
    joint_count = len(dh_parameters)
    if len(joint_positions) != len(times) or len(bodies) < joint_count:
        return []
    try:
        all_positions = np.asarray(joint_positions, dtype=float)
    except ValueError:
        # Samples of different lengths.
        return []
    all_times = np.asarray(times, dtype=float)
    if (
        all_positions.ndim != 2
        or all_positions.shape[1] < joint_count
        or not np.all(np.isfinite(all_times))
    ):
        return []
    rises = np.concatenate(
        ([True], all_times[1:] > np.maximum.accumulate(all_times)[:-1])
    )
    if int(rises.sum()) < 3:
        return []
    positions = all_positions[rises, :joint_count]
    sample_times = all_times[rises]
    velocities = np.gradient(positions, sample_times, axis=0)
    accelerations = np.gradient(velocities, sample_times, axis=0)
    # NOVA turns some joints the other way than their DH axis.
    signs = np.array(
        [
            -1.0 if getattr(p, "reverse_rotation_direction", False) else 1.0
            for p in dh_parameters
        ]
    )
    base_acceleration = -np.asarray(gravity, dtype=float)
    torques = [
        _torques_at(
            dh_parameters,
            bodies,
            positions[sample],
            signs * velocities[sample],
            signs * accelerations[sample],
            signs,
            base_acceleration,
        )
        for sample in range(len(positions))
    ]
    # One row per sample again: a sample left out above repeats the one before.
    return [torques[index] for index in np.cumsum(rises) - 1]


@dataclass(frozen=True)
class _LinkState:
    """What the forward pass finds out about one link."""

    angular_velocity: np.ndarray
    angular_acceleration: np.ndarray
    center: np.ndarray
    center_acceleration: np.ndarray


@dataclass(frozen=True)
class _Frames:
    """The DH frames of one sample in the base frame: one more than there are joints."""

    origins: list[np.ndarray]
    rotations: list[np.ndarray]

    def axis(self, joint: int) -> np.ndarray:
        return self.rotations[joint][:, 2]


def _torques_at(
    dh_parameters: Sequence[Any],
    bodies: Sequence[RigidBody],
    positions: np.ndarray,
    theta_velocity: np.ndarray,
    theta_acceleration: np.ndarray,
    signs: np.ndarray,
    base_acceleration: np.ndarray,
) -> list[float]:
    """Newton-Euler for one sample, everything in the base frame. Gravity enters as
    an upward acceleration of the base, so the links' weight needs no term of its own."""
    chain = compute_forward_kinematics_chain(
        list(dh_parameters), list(positions), _MM_TO_M
    )
    frames = _Frames(
        origins=[frame[:3, 3] for frame in chain],
        rotations=[frame[:3, :3] for frame in chain],
    )
    states = _link_states(
        frames, bodies, theta_velocity, theta_acceleration, base_acceleration
    )
    return _accumulate_torques(frames, bodies, states, signs)


def _link_states(
    frames: _Frames,
    bodies: Sequence[RigidBody],
    theta_velocity: np.ndarray,
    theta_acceleration: np.ndarray,
    base_acceleration: np.ndarray,
) -> list[_LinkState]:
    """Forward pass: from the base out, how every link and its centre of mass move."""
    angular_velocity = np.zeros(3)
    angular_acceleration = np.zeros(3)
    origin_acceleration = base_acceleration
    states = []
    for joint, body in enumerate(bodies[: len(theta_velocity)]):
        axis = frames.axis(joint)
        spin = axis * theta_velocity[joint]
        next_angular_velocity = angular_velocity + spin
        angular_acceleration = (
            angular_acceleration
            + axis * theta_acceleration[joint]
            + np.cross(angular_velocity, spin)
        )
        angular_velocity = next_angular_velocity
        lever = frames.origins[joint + 1] - frames.origins[joint]
        origin_acceleration = (
            origin_acceleration
            + np.cross(angular_acceleration, lever)
            + np.cross(angular_velocity, np.cross(angular_velocity, lever))
        )
        offset = frames.rotations[joint + 1] @ body.center_of_mass
        center_acceleration = (
            origin_acceleration
            + np.cross(angular_acceleration, offset)
            + np.cross(angular_velocity, np.cross(angular_velocity, offset))
        )
        states.append(
            _LinkState(
                angular_velocity,
                angular_acceleration,
                offset + frames.origins[joint + 1],
                center_acceleration,
            )
        )
    return states


def _accumulate_torques(
    frames: _Frames,
    bodies: Sequence[RigidBody],
    states: Sequence[_LinkState],
    signs: np.ndarray,
) -> list[float]:
    """Backward pass: from the tool back to the base, the moment every joint carries."""
    joint_count = len(states)
    torques = [0.0] * joint_count
    force = np.zeros(3)
    moment = np.zeros(3)
    for joint in reversed(range(joint_count)):
        body, state = bodies[joint], states[joint]
        rotation = frames.rotations[joint + 1]
        inertia = rotation @ body.inertia @ rotation.T
        inertial_force = body.mass * state.center_acceleration
        inertial_moment = inertia @ state.angular_acceleration + np.cross(
            state.angular_velocity, inertia @ state.angular_velocity
        )
        # Moments about this joint's origin: the link's own, and the force the
        # links beyond it pass on at the next joint.
        moment = (
            moment
            + inertial_moment
            + np.cross(state.center - frames.origins[joint], inertial_force)
            + np.cross(frames.origins[joint + 1] - frames.origins[joint], force)
        )
        force = force + inertial_force
        torques[joint] = float(signs[joint] * moment @ frames.axis(joint))
    return torques
