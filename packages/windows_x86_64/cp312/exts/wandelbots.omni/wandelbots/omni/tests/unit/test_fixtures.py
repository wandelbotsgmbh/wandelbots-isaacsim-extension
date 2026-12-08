"""Shared test fixtures for unit tests."""

from __future__ import annotations

import asyncio
import math
import unittest
from typing import Any
from unittest.mock import MagicMock

import omni.kit.undo
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.kinematics import FULL_TURN


async def settle(updates: int = 12) -> None:
    """Passes of the running event loop, so that work handed to it, and the
    tasks that work wakes, run before the test goes on."""
    for _ in range(updates):
        await asyncio.sleep(0)


def assert_close(
    test_case: unittest.TestCase, expected: Any, actual: Any, tolerance: float = 1e-6
) -> None:
    """Compare numbers with a tolerance, in lists and tuples of any depth too.

    A value that went through a float32 tensor is not the float it was. A
    tensor or array is compared like the list of its values."""
    expected, actual = _as_list(expected), _as_list(actual)
    if not isinstance(expected, (list, tuple)):
        test_case.assertAlmostEqual(expected, actual, delta=tolerance)
        return
    test_case.assertIsInstance(actual, (list, tuple))
    test_case.assertEqual(len(expected), len(actual), f"{expected} != {actual}")
    for expected_item, actual_item in zip(expected, actual):
        assert_close(test_case, expected_item, actual_item, tolerance)


def _as_list(value: Any) -> Any:
    return value.tolist() if hasattr(value, "tolist") else value


def start_patch(test_case: unittest.TestCase, patcher: Any) -> Any:
    """Start *patcher* until *test_case* ends; returns what it patched in."""
    patched = patcher.start()
    test_case.addCleanup(patcher.stop)
    return patched


SAMPLE_JOINT_CONFIGS = [
    [0.0, -1.57, 1.57, 0.0, 1.57, 0.0],
    [0.1, -1.47, 1.47, 0.1, 1.47, 0.1],
    [0.2, -1.37, 1.37, 0.2, 1.37, 0.2],
]

SAMPLE_POSE = WSPose(pose=[500.0, 200.0, 300.0, 0.0, 3.14, 0.0])
SAMPLE_POSES = [
    WSPose(pose=[500.0, 200.0, 300.0, 0.0, 3.14, 0.0]),
    WSPose(pose=[600.0, 200.0, 300.0, 0.0, 3.14, 0.0]),
    WSPose(pose=[700.0, 200.0, 300.0, 0.0, 3.14, 0.0]),
]

SAMPLE_CELL = "cell"
SAMPLE_CONTROLLER = "ur10e"
SAMPLE_MOTION_GROUP = "0@ur10e"
SAMPLE_TCP_NAME = "tcp_flange"
SAMPLE_ROBOT_PRIM = "/World/cell/workspace_ur10e/universalrobots_ur10e"


def make_kinematic_configuration(
    shoulder: str = "FRONT",
    elbow: str = "UP",
    wrist: str = "NO_FLIP",
    turns: dict[int, int] | None = None,
) -> wb_v2_models.KinematicConfiguration:
    """A NOVA branch whose axis windows are shifted by whole turns per axis index."""
    axis_ranges = [
        wb_v2_models.AxisRange(
            axis=axis,
            range=wb_v2_models.LimitRange(
                lower_limit=-math.pi + turn * FULL_TURN,
                upper_limit=math.pi + turn * FULL_TURN,
            ),
        )
        for axis, turn in (turns or {}).items()
    ]
    return wb_v2_models.KinematicConfiguration(
        kinematic_branch=wb_v2_models.KinematicBranch(
            shoulder_branch=shoulder, elbow_branch=elbow, wrist_branch=wrist
        ),
        axis_ranges=axis_ranges or None,
    )


def _make_joint_limits(num_joints: int = 6) -> list[wb_v2_models.JointLimits]:
    """Create real JointLimits instances for test descriptions."""
    return [
        wb_v2_models.JointLimits(
            position=wb_v2_models.LimitRange(lower_limit=-6.28, upper_limit=6.28),
            velocity=6.28,
            acceleration=25.0,
        )
        for _ in range(num_joints)
    ]


def make_mock_description(
    model_name: str = "UniversalRobots_UR10e",
    num_joints: int = 6,
    tcp_name: str | None = None,
    tcp_pose: object | None = None,
) -> MagicMock:
    """Create a mock MotionGroupDescription with real Pydantic sub-models.

    Uses real wb_v2_models instances for fields that get passed into Pydantic
    constructors (mounting, auto_limits, joints) to avoid validation errors.
    """
    desc = MagicMock()
    desc.motion_group_model = model_name
    desc.cycle_time = 4  # int, milliseconds
    desc.mounting = wb_v2_models.Pose(
        position=[0.0, 0.0, 0.0], orientation=[0.0, 0.0, 0.0]
    )

    # TCPs
    if tcp_name and tcp_pose:
        tcp_data = MagicMock()
        tcp_data.pose = tcp_pose
        desc.tcps = {tcp_name: tcp_data}
    else:
        desc.tcps = {}

    # Operation limits with real model instances
    joint_limits = _make_joint_limits(num_joints)
    tcp_limits = wb_v2_models.CartesianLimits(
        velocity=1000.0,
        acceleration=4000.0,
        orientation_velocity=6.28,
        orientation_acceleration=25.0,
    )
    auto_limits = wb_v2_models.LimitSet(
        joints=joint_limits,
        tcp=tcp_limits,
        elbow=None,
        flange=None,
    )

    desc.operation_limits = MagicMock()
    desc.operation_limits.auto_limits = auto_limits

    return desc


def make_mock_api_configuration() -> MagicMock:
    """Create a mock ApiConfiguration."""
    config = MagicMock()
    config.base_url = "http://127.0.0.1:8011/omniservice/api/v2"
    config.base_url_websocket = "ws://127.0.0.1:8011/omniservice/api/v2"
    config.access_token = "test-token"
    return config


def count_undo_steps() -> int:
    """The steps the user would undo: a group lists its commands one level below."""
    return sum(1 for entry in omni.kit.undo.get_undo_stack() if entry.level == 0)


class RecordedEnterKey:
    """Stands in for EnterKey, so a test presses Enter with press(). Patch it over
    wandelbots.omni.ui.utils.EnterKey and empty *made* in setUp."""

    made: list[RecordedEnterKey] = []

    def __init__(self, _window: Any, on_enter: Any) -> None:
        self.on_enter = on_enter
        self.closed = False
        RecordedEnterKey.made.append(self)

    def press(self) -> None:
        if not self.closed:
            self.on_enter()

    def close(self) -> None:
        self.closed = True
