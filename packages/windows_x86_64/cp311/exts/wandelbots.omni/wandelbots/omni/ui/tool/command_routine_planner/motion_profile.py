"""Motion profile (distance, velocity, acceleration over time) computed from
a planned trajectory's TCP Cartesian poses. Pure math, no Kit dependency.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass(frozen=True)
class MotionProfile:
    """Time-series data for plotting a planned trajectory's motion profile.

    Each series is a list of (time, value) pairs. ``distance`` samples align
    with the input poses; ``velocity``/``acceleration`` are derivatives, so
    they are one shorter than their input and placed at the midpoint time of
    the interval they describe.
    """

    distance: list[tuple[float, float]]  # cumulative TCP path length, mm
    velocity: list[tuple[float, float]]  # mm/s
    acceleration: list[tuple[float, float]]  # mm/s^2
    # Planner limits the profile was planned against, for reference lines.
    # None when no limit is configured. Distance has no limit.
    velocity_limit: float | None = None
    acceleration_limit: float | None = None
    # Times (s) at which the trajectory reaches a pose between start and end,
    # drawn as the lines between two segments.
    segment_boundaries: list[float] = field(default_factory=list)
    # One (time, value) series per joint, in degrees, degrees per second and
    # degrees per second squared.
    joint_positions: list[list[tuple[float, float]]] = field(default_factory=list)
    joint_velocities: list[list[tuple[float, float]]] = field(default_factory=list)
    joint_accelerations: list[list[tuple[float, float]]] = field(default_factory=list)
    # Estimated torque per joint in Nm; empty when the robot has no dynamic model.
    joint_torques: list[list[tuple[float, float]]] = field(default_factory=list)
    # Times at which the TCP moves in no time at all. The velocity plot shows zero
    # there, which would hide the jump.
    instant_jumps: list[float] = field(default_factory=list)

    @property
    def color_top_speed(self) -> float | None:
        """The speed the velocity coloring shows as full green: the TCP velocity
        limit, or the fastest point of the plan when no limit is set, as for a
        robot whose description has only joint limits. None without a plan."""
        if self.velocity_limit is not None and self.velocity_limit > 0:
            return self.velocity_limit
        fastest = max((speed for _, speed in self.velocity), default=0.0)
        return fastest if fastest > 0 else None


# A step shorter than this [mm] is no movement.
_JUMP_TOLERANCE = 1e-6


def _tcp_distance(a: list[float], b: list[float]) -> float:
    return float(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2) ** 0.5)


def compute_motion_profile(
    tcp_poses: list[list[float]],
    times: list[float],
    velocity_limit: float | None = None,
    acceleration_limit: float | None = None,
    segment_boundaries: list[float] | None = None,
    joint_positions_rad: list[list[float]] | None = None,
    joint_torques_nm: list[list[float]] | None = None,
) -> MotionProfile:
    """Build a MotionProfile from TCP Cartesian poses ([x, y, z, ...] mm)
    aligned 1:1 with ``times`` (seconds), as returned by forward kinematics on
    a planned joint trajectory. The limits and boundaries pass through unchanged.
    *joint_positions_rad* are the joints those poses came from, one row per time,
    and *joint_torques_nm* the torques they take, in the same rows.
    """
    segment_boundaries = list(segment_boundaries or [])
    if len(tcp_poses) < 2:
        return MotionProfile(
            distance=[],
            velocity=[],
            acceleration=[],
            velocity_limit=velocity_limit,
            acceleration_limit=acceleration_limit,
            segment_boundaries=segment_boundaries,
        )

    distance = [(times[0], 0.0)]
    running = 0.0
    for i in range(len(tcp_poses) - 1):
        running += _tcp_distance(tcp_poses[i], tcp_poses[i + 1])
        distance.append((times[i + 1], running))

    velocity = _derivative(distance)
    joint_positions = _joint_series(joint_positions_rad or [], times)
    joint_velocities = [_derivative(series) for series in joint_positions]
    return MotionProfile(
        distance=distance,
        velocity=velocity,
        acceleration=_derivative(velocity),
        velocity_limit=velocity_limit,
        acceleration_limit=acceleration_limit,
        segment_boundaries=segment_boundaries,
        joint_positions=joint_positions,
        joint_velocities=joint_velocities,
        joint_accelerations=[_derivative(series) for series in joint_velocities],
        joint_torques=_rows_to_series(joint_torques_nm or [], times),
        instant_jumps=_instant_jumps(distance),
    )


def _instant_jumps(distance: list[tuple[float, float]]) -> list[float]:
    return [
        time_b
        for (time_a, length_a), (time_b, length_b) in zip(distance, distance[1:])
        if time_b <= time_a and length_b - length_a > _JUMP_TOLERANCE
    ]


def _derivative(series: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """The rate of change between neighbouring samples, at the middle of each
    interval, so it is one sample shorter than *series*."""
    rates: list[tuple[float, float]] = []
    for (t_a, v_a), (t_b, v_b) in zip(series, series[1:]):
        dt = t_b - t_a
        rates.append(((t_a + t_b) / 2.0, (v_b - v_a) / dt if dt > 0 else 0.0))
    return rates


def _joint_series(
    joint_positions_rad: list[list[float]], times: list[float]
) -> list[list[tuple[float, float]]]:
    """One (time, degrees) series per joint; none when the joints do not line up
    with the times."""
    degrees = [[math.degrees(value) for value in row] for row in joint_positions_rad]
    return _rows_to_series(degrees, times)


def _rows_to_series(
    rows: list[list[float]], times: list[float]
) -> list[list[tuple[float, float]]]:
    """One (time, value) series per column of *rows*, one row per time; none when
    the rows do not line up with the times."""
    if len(rows) != len(times) or not rows:
        return []
    return [
        [(time, row[column]) for time, row in zip(times, rows)]
        for column in range(len(rows[0]))
    ]
