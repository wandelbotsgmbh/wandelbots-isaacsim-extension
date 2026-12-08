"""Unit tests for the NOVA kinematic configuration helpers and their persistence."""

from __future__ import annotations

import math
from contextlib import asynccontextmanager
from types import SimpleNamespace
from unittest.mock import patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_models
from pxr import Usd
from wandelbots_api_client.v2.exceptions import OpenApiException

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures import (
    make_kinematic_configuration,
    make_mock_description,
)
from wandelbots.omni.utils.kinematics import (
    AXIS_RANGE_EXCEEDED,
    axis_turns,
    base_pose_to_world,
    fetch_kinematic_configurations,
    find_preferred_configuration_index,
    kinematic_configuration_label,
    kinematic_configurations_from_dicts,
    kinematic_configurations_match,
    kinematic_configurations_to_dicts,
    padded_kinematic_configurations,
    resolve_configured_joint_position,
    solution_label,
    sort_solutions_by_proximity,
)
from wandelbots.omni.utils.teaching import (
    PREFERRED_KINEMATIC_CONFIGURATION_ATTR,
    GhostObjectUtils,
    PreferredConfiguration,
)

_KINEMATICS = "wandelbots.omni.utils.kinematics"


class TestKinematicConfigurationHelpers(omni.kit.test.AsyncTestCase):
    async def test_label_names_the_branches(self):
        self.assertEqual(
            kinematic_configuration_label(make_kinematic_configuration(), "++-"),
            "Front Up NoFlip",
        )
        self.assertEqual(
            kinematic_configuration_label(
                make_kinematic_configuration("BACK", "DOWN", "FLIP"), "++-"
            ),
            "Back Down Flip",
        )

    async def test_label_falls_back_without_configuration(self):
        self.assertEqual(kinematic_configuration_label(None, "++-"), "++-")

    async def test_label_appends_non_zero_turns_only(self):
        configuration = make_kinematic_configuration(turns={3: 1, 5: 0})
        self.assertEqual(axis_turns(configuration), {3: 1, 5: 0})
        self.assertEqual(
            kinematic_configuration_label(configuration, ""),
            "Front Up NoFlip J4 +1",
        )

    async def test_axis_turns_without_ranges(self):
        self.assertEqual(axis_turns(None), {})
        self.assertEqual(axis_turns(make_kinematic_configuration()), {})

    async def test_match_with_and_without_turns(self):
        first = make_kinematic_configuration(turns={3: 0})
        second = make_kinematic_configuration(turns={3: 1})
        self.assertTrue(kinematic_configurations_match(first, second, False))
        self.assertFalse(kinematic_configurations_match(first, second, True))
        self.assertFalse(
            kinematic_configurations_match(
                first, make_kinematic_configuration("BACK"), False
            )
        )
        self.assertFalse(kinematic_configurations_match(first, None, False))

    async def test_preferred_index_prefers_branch_and_turns(self):
        configurations = [
            make_kinematic_configuration(turns={3: 0}),
            make_kinematic_configuration(turns={3: 1}),
            make_kinematic_configuration("BACK"),
        ]
        joint_configs = [[0.0] * 6, [1.0] * 6, [2.0] * 6]
        self.assertEqual(
            find_preferred_configuration_index(
                joint_configs,
                configurations,
                None,
                make_kinematic_configuration(turns={3: 1}),
            ),
            1,
        )
        # No window matches the requested turn; the branch alone decides.
        self.assertEqual(
            find_preferred_configuration_index(
                joint_configs,
                configurations,
                None,
                make_kinematic_configuration(turns={3: 2}),
            ),
            0,
        )

    async def test_preferred_index_falls_back_to_joint_values(self):
        configurations = [
            make_kinematic_configuration(),
            make_kinematic_configuration(),
            None,
        ]
        joint_configs = [[0.0] * 6, [1.0] * 6, [2.0] * 6]
        self.assertEqual(
            find_preferred_configuration_index(
                joint_configs,
                configurations,
                [2.0] * 6,
                make_kinematic_configuration("BACK"),
            ),
            2,
        )
        self.assertIsNone(
            find_preferred_configuration_index(
                joint_configs, configurations, None, None
            )
        )

    async def test_padded_configurations_align_to_solution_count(self):
        configuration = make_kinematic_configuration()
        self.assertEqual(
            padded_kinematic_configurations([configuration], 3),
            [configuration, None, None],
        )
        self.assertEqual(
            padded_kinematic_configurations([configuration, None, None], 1),
            [configuration],
        )
        self.assertEqual(padded_kinematic_configurations(None, 2), [None, None])

    async def test_sort_solutions_keeps_configurations_aligned(self):
        joint_configs = [[1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0] * 6]
        configurations = [
            make_kinematic_configuration("BACK"),
            make_kinematic_configuration(),
        ]
        sorted_joints, sorted_configurations = sort_solutions_by_proximity(
            joint_configs, configurations, [0.0] * 6
        )
        self.assertEqual(sorted_joints, [[0.0] * 6, joint_configs[0]])
        self.assertEqual(sorted_configurations, [configurations[1], configurations[0]])

    async def test_sort_solutions_without_reference_keeps_order(self):
        joint_configs = [[1.0] * 6, [0.0] * 6]
        sorted_joints, sorted_configurations = sort_solutions_by_proximity(
            joint_configs, None, None
        )
        self.assertEqual(sorted_joints, joint_configs)
        self.assertEqual(sorted_configurations, [None, None])

    async def test_solution_label_is_numbered(self):
        joint_configs = [[0.0] * 6, [1.0, 0.0, -1.0, 0.0, 1.0, 0.0]]
        configurations = [make_kinematic_configuration(), None]
        self.assertEqual(
            solution_label(0, joint_configs, configurations), "1 Front Up NoFlip"
        )
        self.assertEqual(solution_label(1, joint_configs, configurations), "2 +-+")

    async def test_dict_round_trip(self):
        configurations = [make_kinematic_configuration(turns={3: 1}), None]
        restored = kinematic_configurations_from_dicts(
            kinematic_configurations_to_dicts(configurations)
        )
        self.assertEqual(restored, configurations)
        self.assertEqual(kinematic_configurations_from_dicts(None), [])


class TestPreferredConfigurationAttributes(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._stage = Usd.Stage.CreateInMemory("TestPreferredConfiguration")
        self._prim = self._stage.DefinePrim("/pose", "Xform")

    async def test_round_trip_keeps_joints_and_configuration(self):
        configuration = make_kinematic_configuration(turns={3: 1})
        GhostObjectUtils.set_preferred_joint_values(
            self._prim, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], configuration
        )
        preferred = GhostObjectUtils.read_preferred_configuration(self._prim)
        for stored, expected in zip(
            preferred.joint_values, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        ):
            self.assertAlmostEqual(stored, expected, places=5)
        self.assertEqual(preferred.kinematic_configuration, configuration)

    async def test_solution_without_configuration_clears_the_attribute(self):
        GhostObjectUtils.set_preferred_joint_values(
            self._prim, [0.0] * 6, make_kinematic_configuration()
        )
        GhostObjectUtils.set_preferred_joint_values(self._prim, [1.0] * 6, None)
        attribute = self._prim.GetAttribute(PREFERRED_KINEMATIC_CONFIGURATION_ATTR)
        self.assertFalse(attribute and attribute.HasValue())
        preferred = GhostObjectUtils.read_preferred_configuration(self._prim)
        self.assertIsNone(preferred.kinematic_configuration)

    async def test_write_empty_snapshot_clears_everything(self):
        GhostObjectUtils.set_preferred_joint_values(
            self._prim, [0.0] * 6, make_kinematic_configuration()
        )
        GhostObjectUtils.write_preferred_configuration(
            self._prim, PreferredConfiguration()
        )
        preferred = GhostObjectUtils.read_preferred_configuration(self._prim)
        self.assertIsNone(preferred.joint_values)
        self.assertIsNone(preferred.kinematic_configuration)

    async def test_write_keeps_a_configuration_without_joints(self):
        configuration = make_kinematic_configuration()
        GhostObjectUtils.write_preferred_configuration(
            self._prim, PreferredConfiguration(kinematic_configuration=configuration)
        )
        preferred = GhostObjectUtils.read_preferred_configuration(self._prim)
        self.assertIsNone(preferred.joint_values)
        self.assertEqual(preferred.kinematic_configuration, configuration)

    async def test_unreadable_attribute_reads_as_none(self):
        GhostObjectUtils.set_preferred_joint_values(
            self._prim, [0.0] * 6, make_kinematic_configuration()
        )
        self._prim.GetAttribute(PREFERRED_KINEMATIC_CONFIGURATION_ATTR).Set("{oops")
        preferred = GhostObjectUtils.read_preferred_configuration(self._prim)
        self.assertIsNone(preferred.kinematic_configuration)


class _FakeKinematicsApi:
    def __init__(self, configurations=None, error: Exception | None = None):
        self.configurations = configurations
        self.error = error
        self.requests: list = []

    async def get_kinematic_configuration(
        self, cell, get_kinematic_configuration_request
    ):
        self.requests.append(get_kinematic_configuration_request)
        if self.error is not None:
            raise self.error
        return SimpleNamespace(kinematic_configurations=self.configurations)


class TestFetchKinematicConfigurations(omni.kit.test.AsyncTestCase):
    async def test_returns_one_configuration_per_solution(self):
        configurations = [
            make_kinematic_configuration(),
            make_kinematic_configuration("BACK"),
        ]
        api = _FakeKinematicsApi(configurations)
        result = await fetch_kinematic_configurations(
            api, "cell", "model", [[0.0] * 6, [1.0] * 6]
        )
        self.assertEqual(result, configurations)
        self.assertEqual(api.requests[0].motion_group_model, "model")
        self.assertEqual(api.requests[0].joint_positions, [[0.0] * 6, [1.0] * 6])

    async def test_no_solutions_skips_the_request(self):
        api = _FakeKinematicsApi([])
        self.assertEqual(await fetch_kinematic_configurations(api, "c", "m", []), [])
        self.assertEqual(api.requests, [])

    async def test_count_mismatch_yields_unknown_configurations(self):
        api = _FakeKinematicsApi([make_kinematic_configuration()])
        result = await fetch_kinematic_configurations(
            api, "cell", "model", [[0.0] * 6, [1.0] * 6]
        )
        self.assertEqual(result, [None, None])

    async def test_api_error_yields_unknown_configurations(self):
        api = _FakeKinematicsApi(error=OpenApiException("no branch calculation"))
        result = await fetch_kinematic_configurations(api, "cell", "model", [[0.0] * 6])
        self.assertEqual(result, [None])


class _FakeConfiguredPoseApi:
    def __init__(self, responses: list):
        self.responses = list(responses)
        self.requests: list = []

    async def configured_pose_inverse(self, cell, configured_pose_inverse_request):
        self.requests.append(configured_pose_inverse_request)
        return self.responses.pop(0)


def _joint_response(joints: list[float]):
    return SimpleNamespace(response=SimpleNamespace(actual_instance=[joints]))


def _failed_response(error_feedback_name: str):
    feedback = SimpleNamespace(
        error_feedback=SimpleNamespace(
            actual_instance=SimpleNamespace(error_feedback_name=error_feedback_name)
        )
    )
    return SimpleNamespace(
        response=SimpleNamespace(actual_instance=SimpleNamespace(feedbacks=[feedback]))
    )


@asynccontextmanager
async def _fake_api_client(_configuration):
    yield object()


async def _no_api_configuration():
    return None


_STREAM_CONFIG = SimpleNamespace(
    cell="cell",
    controller="controller",
    motion_group="motion_group",
    get_api_configuration=lambda: None,
    get_api_configuration_async=_no_api_configuration,
)


class TestResolveConfiguredJointPosition(omni.kit.test.AsyncTestCase):
    # Base 500 mm up and turned a quarter about Z: a base-frame pose sent as it
    # is would land half a metre low and sideways.
    MOUNTING = wb_models.Pose(
        position=[0.0, 0.0, 500.0], orientation=[0.0, 0.0, math.pi / 2]
    )
    POSE = WSPose(pose=[100.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    async def _resolve(self, api, configuration, **kwargs):
        description = make_mock_description()
        description.mounting = self.MOUNTING
        with (
            patch(f"{_KINEMATICS}.get_api_client_from_config", _fake_api_client),
            patch(f"{_KINEMATICS}.wb.KinematicsApi", lambda api_client: api),
        ):
            return await resolve_configured_joint_position(
                _STREAM_CONFIG,
                self.POSE,
                None,
                configuration,
                description=description,
                **kwargs,
            )

    def _assert_position(self, request, expected: list[float]) -> None:
        for sent, wanted in zip(request.tcp_poses[0].pose.position, expected):
            self.assertAlmostEqual(sent, wanted, places=6)

    async def test_sends_the_pose_in_the_solver_frame_with_the_mounting(self):
        api = _FakeConfiguredPoseApi([_joint_response([0.1] * 6)])

        result = await self._resolve(api, make_kinematic_configuration())

        self.assertEqual(result.joint_position, [0.1] * 6)
        request = api.requests[0]
        self.assertEqual(request.mounting, self.MOUNTING)
        self._assert_position(request, [0.0, 100.0, 500.0])
        self._assert_position(
            request, base_pose_to_world(self.POSE.pose, self.MOUNTING)
        )
        self.assertEqual(
            request.tcp_poses[0].kinematic_configuration,
            make_kinematic_configuration(),
        )

    async def test_mounting_override_replaces_the_description_mounting(self):
        override = wb_models.Pose(
            position=[10.0, 20.0, 30.0], orientation=[0.0, 0.0, 0.0]
        )
        api = _FakeConfiguredPoseApi([_joint_response([0.1] * 6)])

        await self._resolve(
            api, make_kinematic_configuration(), mounting_override=override
        )

        self.assertEqual(api.requests[0].mounting, override)
        self._assert_position(api.requests[0], [110.0, 20.0, 30.0])

    async def test_retries_with_the_branch_alone_when_the_turns_cannot_be_met(self):
        api = _FakeConfiguredPoseApi(
            [_failed_response(AXIS_RANGE_EXCEEDED), _joint_response([0.2] * 6)]
        )

        result = await self._resolve(api, make_kinematic_configuration(turns={3: 1}))

        self.assertEqual(result.joint_position, [0.2] * 6)
        self.assertEqual(len(api.requests), 2)
        first, second = (r.tcp_poses[0].kinematic_configuration for r in api.requests)
        self.assertIsNotNone(first.axis_ranges)
        self.assertIsNone(second.axis_ranges)
        self.assertEqual(second.kinematic_branch, first.kinematic_branch)
        # The retry keeps the frame contract too.
        self.assertEqual(api.requests[1].mounting, self.MOUNTING)
