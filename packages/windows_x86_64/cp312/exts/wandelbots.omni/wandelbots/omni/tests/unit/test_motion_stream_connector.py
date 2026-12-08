import asyncio
import contextlib
import itertools
import json
import time
from unittest import mock

import aiohttp
import omni.kit.test
import omni.usd
import torch
from pxr import PhysicsSchemaTools, UsdGeom, UsdPhysics
from wandelbots_api_client.v2.models import JointTypeEnum, RobotSystemMode

import wandelbots.omni.manipulators.motion_stream_connector as msc
from wandelbots.omni.manipulators.motion_group_service import MotionGroupService
from wandelbots.omni.manipulators.motion_stream_connector import (
    JOINT_TARGET_EPSILON,
    MotionStreamConnector,
)
from wandelbots.omni.manipulators.stream_playback import (
    MAX_WAIT_ALLOWANCE_S,
    MAX_WAIT_FOR_COMMAND_S,
    CommandPlayback,
    CommandWaitLimits,
    PlaybackStep,
    SimulationPace,
)

from .stream_doubles import (
    CONTROLLER_CYCLE_MS,
    CONTROLLER_CYCLE_S,
    PHYSICS_STEP_S,
    FakeClock,
)
from .test_fixtures import (
    assert_close,
    make_mock_description,
    settle,
    start_patch,
)


# No prim of the test stages, so idle-sleep finds no body to address.
ROBOT_NOT_ON_STAGE_PATH = "/World/RobotNotOnStage"


def _bare_connector() -> MotionStreamConnector:
    """A state-stream connector for a six-joint robot, as open() leaves it but
    without NOVA. The timeline plays, and Isaac Sim takes targets through
    apply_action only, so the tests can count them on the articulation. Its
    clock is a FakeClock."""
    motion_group = mock.MagicMock()
    motion_group.identifier = ROBOT_NOT_ON_STAGE_PATH
    motion_group.motion_group_dh_parameters = []
    # Real bool: is_external_joint_stream gates the measured-state readback,
    # and a bare MagicMock attribute would be truthy.
    motion_group.configuration.motion_stream_configuration.use_external_joint_stream = (
        False
    )
    articulation = motion_group.articulation
    articulation.prim_path = ROBOT_NOT_ON_STAGE_PATH
    articulation.is_valid.return_value = True
    articulation.num_dof = 6
    articulation_view = articulation._articulation_view
    # A live physics view: the measured state is read back only with one.
    articulation_view._physics_view = mock.MagicMock()
    # An Isaac Sim without the internals of the direct physics-view write,
    # which is exercised against a real articulation, not in these tests.
    articulation_view._backend_utils.resolve_indices.side_effect = AttributeError(
        "no direct physics-view write"
    )
    connector = MotionStreamConnector(
        motion_group, place_first_target=True, clock=FakeClock()
    )
    connector.timeline = mock.MagicMock()
    connector.timeline.is_stopped.return_value = False
    connector.timeline.is_playing.return_value = True
    connector.stream_joint_count = 6
    return connector


def _record_applied(connector: MotionStreamConnector) -> list[tuple[list, list]]:
    """The targets the connector writes from now on, set or driven, instead
    of writing them."""
    applied: list[tuple[list, list]] = []

    def record(positions: list, velocities: list | None = None) -> None:
        applied.append((positions, velocities))

    connector.apply_joints = record
    connector.place_joints = record
    return applied


def _state(positions: list[float], second: float = 53.0, stamped: bool = True) -> str:
    """A state-stream message from NOVA reporting *positions* at *second*."""
    result: dict = {"joint_position": positions}
    if stamped:
        result["timestamp"] = f"2026-11-23T11:27:{second:012.9f}Z"
    return json.dumps({"result": result})


def _measured_pace() -> SimulationPace:
    """A simulation that has kept real time for a few frames."""
    pace = SimulationPace()
    for _ in range(5):
        pace.add_frame(PHYSICS_STEP_S, PHYSICS_STEP_S)
    return pace


def _advance(
    connector: MotionStreamConnector,
    frame: int = 0,
    pace: SimulationPace | None = None,
    step_s: float = PHYSICS_STEP_S,
) -> None:
    """Steps that run out of commands here do not wait for more."""
    now_s = connector.clock()
    wait_limits = CommandWaitLimits(longest_wait_s=0.0)
    wait_limits.start_step(step_s, now_s, frame)
    connector.advance_playback(
        PlaybackStep(step_s, now_s, frame, pace or SimulationPace(), wait_limits)
    )


def _step(
    connector: MotionStreamConnector, frame: int = 0, pace: SimulationPace | None = None
) -> None:
    """One physics step: the playback moves on, then its targets are written."""
    _advance(connector, frame, pace)
    connector.apply_step_targets()


class TestStateStreamPlayback(omni.kit.test.AsyncTestCase):
    async def test_the_first_state_is_the_target_of_the_next_step(self):
        connector = _bare_connector()
        applied = _record_applied(connector)

        await connector.receive_message(_state([1.0] * 6))
        self.assertEqual([], applied)
        _step(connector)

        assert_close(self, [([1.0] * 6, [0.0] * 6)], applied)

    async def test_no_target_is_written_before_the_first_state(self):
        connector = _bare_connector()
        applied = _record_applied(connector)

        _step(connector)

        self.assertEqual([], applied)

    async def test_no_target_is_written_while_the_timeline_is_stopped(self):
        connector = _bare_connector()
        applied = _record_applied(connector)
        connector.timeline.is_stopped.return_value = True

        await connector.receive_message(_state([1.0] * 6))
        _step(connector)

        self.assertEqual([], applied)

    async def test_a_state_that_is_not_finite_is_not_played_back(self):
        connector = _bare_connector()
        applied = _record_applied(connector)

        with mock.patch.object(msc.carb, "log_error"):
            await connector.receive_message(_state([float("nan")] * 6))
        _step(connector)

        self.assertEqual([], applied)

    async def test_a_state_with_a_value_that_is_no_number_is_not_played_back(self):
        """Left to raise, it would close the connection, again and again
        while NOVA keeps sending it."""
        connector = _bare_connector()
        applied = _record_applied(connector)

        with mock.patch.object(msc.carb, "log_error") as log_error:
            await connector.receive_message(_state([1.0] * 5 + [None]))
        _step(connector)

        self.assertEqual([], applied)
        self.assertEqual(1, log_error.call_count)

    async def test_a_state_with_another_joint_count_is_not_played_back(self):
        connector = _bare_connector()
        applied = _record_applied(connector)

        with mock.patch.object(msc.carb, "log_error"):
            await connector.receive_message(_state([1.0] * 5))
        _step(connector)

        self.assertEqual([], applied)

    async def test_states_that_cannot_be_played_back_are_reported_once(self):
        connector = _bare_connector()

        with mock.patch.object(msc.carb, "log_error") as log_error:
            await connector.receive_message(_state([1.0] * 5))
            await connector.receive_message(_state([1.0] * 5, second=53.008))

        self.assertEqual(1, log_error.call_count)

    async def test_a_state_that_cannot_be_played_back_does_not_make_the_stream_live(
        self,
    ):
        connector = _bare_connector()
        connector.stream = mock.MagicMock(streaming=True)

        with mock.patch.object(msc.carb, "log_error"):
            await connector.receive_message(_state([1.0] * 5))

        self.assertFalse(connector.is_live)

    async def test_a_target_rejected_after_a_sample_is_reported_too(self):
        """A bad sample from NOVA must not silence the check that guards the
        GPU write."""
        connector = _bare_connector()
        # Three joint indices for six values.
        connector.joint_indices = [0, 1, 2]

        with mock.patch.object(msc.carb, "log_error") as log_error:
            await connector.receive_message(_state([1.0] * 5))
            await connector.receive_message(_state([1.0] * 6, second=53.008))
            _step(connector)

        self.assertEqual(2, log_error.call_count)

    async def test_a_state_without_a_time_stamp_is_still_played_back(self):
        connector = _bare_connector()
        applied = _record_applied(connector)

        await connector.receive_message(_state([1.0] * 6, stamped=False))
        _step(connector)

        assert_close(self, [([1.0] * 6, [0.0] * 6)], applied)

    async def _two_states_one_step_apart(self, paused_in_between: bool) -> list[float]:
        """The velocity target of the step after the second state."""
        connector = _bare_connector()
        applied = _record_applied(connector)
        pace = _measured_pace()
        await connector.receive_message(_state([1.0] * 6, second=53.000))
        _step(connector, 0, pace)
        connector.clock.advance(0.008)
        await connector.receive_message(_state([2.0] * 6, second=53.008))
        if paused_in_between:
            connector.timeline.is_playing.return_value = False
            connector.on_frame()
            connector.timeline.is_playing.return_value = True
        _step(connector, 1, pace)
        return applied[-1][1]

    async def test_between_two_states_the_joints_get_a_speed(self):
        """The step after the second state ends on it, so the joints cover the
        distance between the two states in one step."""
        velocities = await self._two_states_one_step_apart(paused_in_between=False)

        for velocity in velocities:
            self.assertAlmostEqual((2.0 - 1.0) / PHYSICS_STEP_S, velocity, delta=0.01)

    async def test_after_a_pause_playback_jumps_to_the_newest_state(self):
        """Or the steps after the pause would catch up in fast motion."""
        velocities = await self._two_states_one_step_apart(paused_in_between=True)

        assert_close(self, [0.0] * 6, velocities)


class TestStateTimeStamps(omni.kit.test.AsyncTestCase):
    async def test_a_nine_digit_fraction_is_read(self):
        earlier = msc.timestamp_seconds("2026-11-23T11:27:53.951067442Z")
        later = msc.timestamp_seconds("2026-11-23T11:27:53.951567442Z")

        self.assertAlmostEqual(0.0005, later - earlier, places=6)

    async def test_a_minute_is_sixty_seconds(self):
        earlier = msc.timestamp_seconds("2026-11-23T11:27:59Z")
        later = msc.timestamp_seconds("2026-11-23T11:28:00.5Z")

        self.assertAlmostEqual(1.5, later - earlier, places=6)

    async def test_anything_else_is_not_a_time_stamp(self):
        for value in (None, 12, "", "yesterday", "2026-11-23T11:27:53+01:00"):
            self.assertIsNone(msc.timestamp_seconds(value))


class TestApplyJointsVelocityTargets(omni.kit.test.AsyncTestCase):
    def _last_action(self, connector: MotionStreamConnector):
        return connector.motion_group.articulation.apply_action.call_args.args[0]

    async def test_velocity_targets_are_passed_with_the_positions(self):
        connector = _bare_connector()

        connector.apply_joints([0.1] * 6, [0.5] * 6)

        action = self._last_action(connector)
        assert_close(self, [0.5] * 6, action.joint_velocities.tolist())

    async def test_changed_velocity_alone_is_reapplied(self):
        connector = _bare_connector()

        connector.apply_joints([0.1] * 6, [0.5] * 6)
        connector.apply_joints([0.1] * 6, [0.0] * 6)

        self.assertEqual(2, connector.motion_group.articulation.apply_action.call_count)

    async def test_positions_only_leave_velocity_targets_alone(self):
        connector = _bare_connector()

        connector.apply_joints([0.1] * 6)

        self.assertIsNone(self._last_action(connector).joint_velocities)


class TestApplyJointsDedupe(omni.kit.test.AsyncTestCase):
    def _apply_action_count(self, connector: MotionStreamConnector) -> int:
        return connector.motion_group.articulation.apply_action.call_count

    async def test_unchanged_target_is_not_reapplied(self):
        connector = _bare_connector()

        connector.apply_joints([0.1] * 6)
        connector.apply_joints([0.1] * 6)

        self.assertEqual(1, self._apply_action_count(connector))

    async def test_target_above_epsilon_is_reapplied(self):
        connector = _bare_connector()

        connector.apply_joints([0.1] * 6)
        connector.apply_joints([0.1] * 5 + [0.1 + 1e-3])

        self.assertEqual(2, self._apply_action_count(connector))

    async def test_epsilon_compares_against_last_applied_not_last_received(self):
        # Slow drift must not be swallowed: within-epsilon targets do not
        # update the snapshot, so accumulated drift eventually exceeds the
        # threshold relative to the last APPLIED target and gets applied.
        connector = _bare_connector()
        step = JOINT_TARGET_EPSILON * 0.6

        connector.apply_joints([0.1] * 6)
        connector.apply_joints([0.1 + step] * 6)  # within epsilon: skipped
        self.assertEqual(1, self._apply_action_count(connector))

        connector.apply_joints([0.1 + 2 * step] * 6)  # drift now exceeds it
        self.assertEqual(2, self._apply_action_count(connector))


class TestHoldPosition(omni.kit.test.AsyncTestCase):
    """A stream that closes while the robot moves must not leave its last
    velocity target in the drives."""

    def _moving_connector(self) -> tuple[MotionStreamConnector, list]:
        """A connector whose last target had a speed, and what it writes from
        now on."""
        connector = _bare_connector()
        connector.apply_joints([1.0] * 6, [2.0] * 6)
        return connector, _record_applied(connector)

    async def test_the_last_position_is_written_again_without_a_speed(self):
        connector, applied = self._moving_connector()

        connector.hold_position()

        assert_close(self, [([1.0] * 6, [0.0] * 6)], applied)

    async def test_a_paused_robot_is_stopped_as_well(self):
        """PhysX keeps the joints' speed through a pause, and the drives would
        brake them in the first step after it."""
        connector, _ = self._moving_connector()
        connector.timeline.is_playing.return_value = False

        connector.hold_position()

        set_velocities = connector.motion_group.articulation.set_joint_velocities
        set_velocities.assert_called_once()
        assert_close(self, [0.0] * 6, set_velocities.call_args.args[0].tolist())

    async def test_a_playing_robot_is_left_to_its_drives(self):
        connector, _ = self._moving_connector()

        connector.hold_position()

        connector.motion_group.articulation.set_joint_velocities.assert_not_called()

    async def test_nothing_is_written_before_the_first_target(self):
        connector = _bare_connector()
        applied = _record_applied(connector)

        connector.hold_position()

        self.assertEqual([], applied)

    async def test_nothing_is_written_when_no_speed_was_ever_applied(self):
        """Then there is no speed to take back, and the drives' own velocity
        targets stay as they are."""
        connector = _bare_connector()
        connector.apply_joints([1.0] * 6)
        applied = _record_applied(connector)

        connector.hold_position()

        self.assertEqual([], applied)

    async def test_nothing_is_written_while_the_timeline_is_stopped(self):
        """The stop resets the robot, and a target would move it again."""
        connector, applied = self._moving_connector()
        connector.timeline.is_stopped.return_value = True

        connector.hold_position()

        self.assertEqual([], applied)

    async def test_nothing_from_before_a_stop_is_written_into_the_next_play(self):
        """Play can come again before the stream of the play before is
        closed. Its last target would drive the reset robot back to where it
        stood at the stop."""
        connector, applied = self._moving_connector()
        connector.wake_for_reset()

        connector.hold_position()

        self.assertEqual([], applied)

    async def test_nothing_is_written_without_a_physics_view(self):
        """Isaac Sim would write the target to the USD attributes instead, and
        closing a stream must not edit the stage."""
        connector, applied = self._moving_connector()
        connector.motion_group.articulation._articulation_view._physics_view = None

        connector.hold_position()

        self.assertEqual([], applied)

    async def test_nothing_is_written_for_a_robot_that_is_gone(self):
        connector, applied = self._moving_connector()
        connector.motion_group.articulation.is_valid.return_value = False

        connector.hold_position()

        self.assertEqual([], applied)

    async def test_a_step_without_targets_holds_the_robot(self):
        """After a reconnect forgot the commands, the playback has no target
        until NOVA answers again. The drives must not keep the last speed."""
        connector, applied = self._moving_connector()

        connector.apply_step_targets()

        assert_close(self, [([1.0] * 6, [0.0] * 6)], applied)

    async def test_a_step_without_targets_writes_nothing_while_stopped(self):
        connector, applied = self._moving_connector()
        connector.timeline.is_stopped.return_value = True

        connector.apply_step_targets()

        self.assertEqual([], applied)


class TestAskForCommands(omni.kit.test.AsyncTestCase):
    """Each ask wakes the stream's loop across threads, on every step of
    every robot, so a step asks only for a reply that waits for it."""

    async def setUp(self):
        self.playback = start_patch(
            self, mock.patch.object(msc, "CommandPlayback")
        ).return_value
        self.playback.misses_commands.return_value = False
        self.playback.advance.return_value = None
        self.playback.starved_steps = 0
        self.connector = await _open_external_connector(self)

    def _wake_ups_of_one_step(self) -> mock.MagicMock:
        """The calls one physics step hands to the stream's loop."""
        stream_loop = mock.MagicMock()
        with mock.patch.object(
            msc, "get_background_event_loop", return_value=stream_loop
        ):
            _advance(self.connector)
        return stream_loop.call_soon_threadsafe

    async def _reply_that_waits(self) -> asyncio.Future:
        """The reply to a command that came while the lead was full."""
        self.playback.wants_command.return_value = False
        reply = asyncio.ensure_future(
            self.connector.receive_message(_command([0.0] * 6))
        )
        await _until_answered_or_waiting(self.connector, reply)
        return reply

    async def test_the_stream_is_asked_for_a_reply_that_waits(self):
        reply = await self._reply_that_waits()
        self.playback.wants_command.return_value = True

        wake_ups = self._wake_ups_of_one_step()

        wake_ups.assert_called_once()
        await _cancel(reply)

    async def test_the_stream_is_not_woken_while_no_reply_waits(self):
        """Before the first command, and while NOVA connects again, the
        playback is empty and wants a command on every step."""
        self.playback.wants_command.return_value = True

        wake_ups = self._wake_ups_of_one_step()

        wake_ups.assert_not_called()

    async def test_the_stream_is_not_woken_while_the_lead_is_full(self):
        reply = await self._reply_that_waits()

        wake_ups = self._wake_ups_of_one_step()

        wake_ups.assert_not_called()
        await _cancel(reply)


class TestFirstTargetAfterPlay(omni.kit.test.AsyncTestCase):
    """After Play the robot stands in its authored pose. Driven from there to
    NOVA's pose, it would shove whatever it stands on away."""

    def _placed(self, connector: MotionStreamConnector) -> list[list[float]]:
        calls = connector.motion_group.articulation.set_joint_positions.call_args_list
        return [call.args[0].tolist() for call in calls]

    async def _played_once(self) -> MotionStreamConnector:
        """A connector whose first state, all joints at 1 rad, was played."""
        connector = _bare_connector()
        await connector.receive_message(_state([1.0] * 6, second=53.0))
        _step(connector, 0, _measured_pace())
        return connector

    async def test_the_first_target_sets_the_joints(self):
        connector = await self._played_once()

        assert_close(self, [[1.0] * 6], self._placed(connector))

    async def test_the_joints_are_set_at_rest(self):
        connector = await self._played_once()

        articulation = connector.motion_group.articulation
        velocities = articulation.set_joint_velocities.call_args.args[0]
        assert_close(self, [0.0] * 6, velocities.tolist())

    async def test_the_first_target_is_written_to_the_drives_too(self):
        connector = await self._played_once()

        action = connector.motion_group.articulation.apply_action.call_args.args[0]
        assert_close(self, [1.0] * 6, action.joint_positions.tolist())

    async def test_the_same_joints_are_set_and_driven(self):
        connector = await self._played_once()

        articulation = connector.motion_group.articulation
        placed = articulation.set_joint_positions.call_args.kwargs["joint_indices"]
        driven = articulation.apply_action.call_args.args[0].joint_indices
        self.assertEqual(driven.tolist(), placed.tolist())

    async def test_later_targets_drive_the_joints(self):
        connector = await self._played_once()
        await connector.receive_message(_state([1.1] * 6, second=53.008))

        _step(connector, 1, _measured_pace())

        self.assertEqual(1, len(self._placed(connector)))
        self.assertEqual(2, connector.motion_group.articulation.apply_action.call_count)

    async def test_the_first_target_after_the_next_play_sets_the_joints_again(self):
        connector = await self._played_once()
        connector.wake_for_reset()
        await connector.receive_message(_state([2.0] * 6, second=60.0))

        _step(connector, 1, _measured_pace())

        assert_close(self, [[1.0] * 6, [2.0] * 6], self._placed(connector))

    async def test_a_held_position_is_not_set(self):
        connector = await self._played_once()

        connector.hold_position()

        self.assertEqual(1, len(self._placed(connector)))

    async def test_a_stream_restarted_while_playing_drives_its_first_target(self):
        """The robot stands where the stream before left it, not in its
        authored pose."""
        connector = _bare_connector()
        connector.place_first_target = False
        await connector.receive_message(_state([1.0] * 6, second=53.0))

        _step(connector, 0, _measured_pace())

        self.assertEqual([], self._placed(connector))
        self.assertEqual(1, connector.motion_group.articulation.apply_action.call_count)

    async def _played_once_on_a_shared_articulation(self) -> mock.MagicMock:
        """The articulation after the first state was played for a motion
        group that has joints 0 to 5 of its eight. Joints 6 and 7 belong to
        another motion group, with the targets 6 and 7."""
        connector = _bare_connector()
        connector.joint_indices = list(range(6))
        articulation = connector.motion_group.articulation
        articulation.num_dof = 8
        articulation.get_applied_action.return_value = mock.MagicMock(
            joint_positions=torch.arange(8.0), joint_velocities=torch.zeros(8)
        )
        await connector.receive_message(_state([1.0] * 6, second=53.0))
        _step(connector, 0, _measured_pace())
        return articulation

    async def test_setting_the_joints_keeps_the_targets_of_other_motion_groups(self):
        """Isaac Sim writes the targets of the whole articulation when it
        sets joints, those of the other motion group's joints too."""
        articulation = await self._played_once_on_a_shared_articulation()

        written_back = articulation.apply_action.call_args_list[0].args[0]
        self.assertEqual([6, 7], written_back.joint_indices.tolist())
        assert_close(self, [6.0, 7.0], written_back.joint_positions.tolist())
        assert_close(self, [0.0, 0.0], written_back.joint_velocities.tolist())

    async def test_the_own_target_is_written_after_the_others_are_back(self):
        articulation = await self._played_once_on_a_shared_articulation()

        own = articulation.apply_action.call_args_list[-1].args[0]
        self.assertEqual(list(range(6)), own.joint_indices.tolist())

    async def test_an_articulation_of_one_motion_group_is_not_read_back(self):
        connector = _bare_connector()
        connector.joint_indices = list(range(6))
        connector.motion_group.articulation.num_dof = 6
        await connector.receive_message(_state([1.0] * 6, second=53.0))

        _step(connector, 0, _measured_pace())

        connector.motion_group.articulation.get_applied_action.assert_not_called()

    async def test_the_first_command_of_the_external_joint_stream_sets_the_joints(
        self,
    ):
        connector = await _open_external_connector(self)
        await _receive(connector, [0.5] * 6)

        _step(connector)

        assert_close(self, [[0.5] * 6], self._placed(connector))


class _RecordingStream:
    """Stands in for the websocket and keeps the state of every reply."""

    def __init__(self):
        self.replies: list[tuple[list[float], list[float]]] = []

    async def send(self, message: str) -> None:
        value = json.loads(message)["states"][0]["value"]
        self.replies.append((value["positions"], value["velocities"]))


def _command(positions: list[float]) -> str:
    """An external-joints-stream message from NOVA commanding *positions*."""
    return json.dumps({"result": [{"value": {"positions": positions}}]})


def _external_motion_group() -> mock.MagicMock:
    """A six-joint robot set up for the external joint stream."""
    motion_group = mock.MagicMock()
    stream_configuration = motion_group.configuration.motion_stream_configuration
    stream_configuration.use_external_joint_stream = True
    stream_configuration.motion_group = "0@robot"
    # open() awaits its API configuration: the token lookup may wait for NOVA.
    stream_configuration.get_api_configuration_async = mock.AsyncMock(
        return_value=mock.MagicMock()
    )
    motion_group.motion_group_dh_parameters = []
    motion_group.get_dh_parameters = mock.AsyncMock()
    articulation = motion_group.articulation
    articulation.is_valid.return_value = True
    articulation.num_dof = 6
    articulation._articulation_view._physics_view = mock.MagicMock()
    articulation.get_joint_positions.return_value = [0.3] * 6
    return motion_group


def _stub_nova_rest_api(test_case, connector: MotionStreamConnector) -> None:
    """NOVA answers: six joints at 0.2, a CONTROLLER_CYCLE_MS cycle, control
    mode. The articulation reads 0.3, so the two can be told apart."""
    connector.get_motion_group_state = mock.AsyncMock(
        return_value=mock.MagicMock(joint_position=[0.2] * 6)
    )
    connector.get_motion_group_description = mock.AsyncMock(
        return_value=mock.MagicMock(cycle_time=CONTROLLER_CYCLE_MS)
    )
    start_patch(
        test_case,
        mock.patch.object(
            msc, "get_articulation_joint_indices", return_value=list(range(6))
        ),
    )
    start_patch(test_case, mock.patch.object(msc, "get_api_client_from_config"))
    controller_api = start_patch(
        test_case, mock.patch.object(msc.wb, "ControllerApi")
    ).return_value
    controller_api.get_current_robot_controller_state = mock.AsyncMock(
        return_value=mock.MagicMock(mode=RobotSystemMode.MODE_CONTROL)
    )


def _patch_websocket(test_case) -> mock.MagicMock:
    """Replaces the websocket class, and the stream's loop by the test's loop."""
    start_patch(
        test_case,
        mock.patch.object(
            msc, "get_background_event_loop", return_value=asyncio.get_running_loop()
        ),
    )
    websocket_class = start_patch(
        test_case, mock.patch.object(msc, "ReconnectingWebsocket")
    )
    websocket = websocket_class.return_value
    websocket.open = mock.AsyncMock()
    websocket.close = mock.AsyncMock()
    websocket.send = mock.AsyncMock()
    return websocket_class


async def _open_external_connector(
    test_case,
    motion_group: mock.MagicMock | None = None,
    clock: FakeClock | None = None,
) -> MotionStreamConnector:
    """External joint stream connector opened against the stubs above, with a
    playing timeline. Its replies land in a _RecordingStream."""
    connector = MotionStreamConnector(
        motion_group or _external_motion_group(),
        place_first_target=True,
        clock=clock or FakeClock(),
    )
    connector.timeline = mock.MagicMock()
    connector.timeline.is_stopped.return_value = False
    connector.timeline.is_playing.return_value = True
    _stub_nova_rest_api(test_case, connector)
    _patch_websocket(test_case)
    await connector.open()
    connector.stream = _RecordingStream()
    return connector


def _read_back(
    connector: MotionStreamConnector, positions: list[float], velocities: list[float]
) -> None:
    """One frame in which PhysX reports *positions* and *velocities*."""
    articulation = connector.motion_group.articulation
    articulation.get_joint_positions.return_value = positions
    articulation.get_joint_velocities.return_value = velocities
    connector.on_frame()


async def _receive(connector: MotionStreamConnector, positions: list[float]) -> None:
    """Receive one command and wait for its reply. The first commands after a
    connect are answered at once."""
    await asyncio.wait_for(connector.receive_message(_command(positions)), timeout=1.0)


async def _placed(connector: MotionStreamConnector) -> None:
    """The first command after Play has set the joints, so the articulation
    stands where NOVA's robot is and replies may report its measured state."""
    await _receive(connector, [0.0] * connector.stream_joint_count)
    _step(connector)


async def _until_answered_or_waiting(
    connector: MotionStreamConnector, reply: asyncio.Future
) -> None:
    """Until the reply to a received command is sent, or held back."""
    while not (reply.done() or connector.is_reply_waiting):
        await asyncio.sleep(0)


async def _receive_until_one_waits(
    connector: MotionStreamConnector, positions: list[float] | None = None
) -> asyncio.Future:
    """Commands are answered at once until NOVA is far enough ahead of the
    simulation. Returns the first one that is left waiting."""
    command = _command(positions or [0.0] * 6)
    for _ in range(100):
        waiting = asyncio.ensure_future(connector.receive_message(command))
        await _until_answered_or_waiting(connector, waiting)
        if not waiting.done():
            return waiting
    raise AssertionError("NOVA was never kept waiting")


async def _cancel(task: asyncio.Future) -> None:
    task.cancel()
    with contextlib.suppress(asyncio.CancelledError):
        await task


class TestExternalStreamPhysicsFeedback(omni.kit.test.AsyncTestCase):
    """Measured-state feedback: external-stream replies carry the PhysX
    readback sample instead of echoing the commanded positions."""

    async def test_reply_uses_measured_state_when_available(self):
        connector = await _open_external_connector(self)
        await _placed(connector)
        _read_back(connector, [0.5] * 6, [0.1] * 6)

        await _receive(connector, [1.0] * 6)

        assert_close(self, ([0.5] * 6, [0.1] * 6), connector.stream.replies[-1])

    async def test_the_scene_pose_is_not_reported_before_the_first_target(self):
        """Until the first target sets the joints, the articulation stands in
        the scene's pose, and NOVA would show its robot jumping there."""
        connector = await _open_external_connector(self)
        _read_back(connector, [0.5] * 6, [0.1] * 6)

        await _receive(connector, [1.0] * 6)

        assert_close(self, [([1.0] * 6, [0.0] * 6)], connector.stream.replies)

    async def test_the_command_still_becomes_the_physics_target(self):
        connector = await _open_external_connector(self)
        await _placed(connector)
        _read_back(connector, [0.5] * 6, [0.1] * 6)
        applied = _record_applied(connector)

        await _receive(connector, [1.0] * 6)
        _step(connector)

        assert_close(self, [[1.0] * 6], [target for target, _ in applied])

    async def test_reply_echoes_command_before_first_readback(self):
        connector = await _open_external_connector(self)

        await _receive(connector, [1.0] * 6)

        assert_close(self, [([1.0] * 6, [0.0] * 6)], connector.stream.replies)

    async def test_reply_carries_the_stream_joints_in_index_order(self):
        connector = await _open_external_connector(self)
        await _placed(connector)
        connector.stream_joint_count = 2
        connector.joint_indices = [2, 0]
        _read_back(connector, [10.0, 11.0, 12.0], [1.0, 2.0, 3.0])

        await _receive(connector, [1.0, 1.0])

        assert_close(self, ([12.0, 10.0], [3.0, 1.0]), connector.stream.replies[-1])

    async def test_reply_scales_prismatic_joints_to_mm(self):
        motion_group = _external_motion_group()
        motion_group.motion_group_dh_parameters = [
            mock.MagicMock(type=JointTypeEnum.PRISMATIC_JOINT),
            mock.MagicMock(type="revolute"),
        ]

        with (
            mock.patch.object(msc.omni.usd, "get_context"),
            mock.patch.object(msc.UsdGeom, "GetStageMetersPerUnit", return_value=1.0),
        ):  # stage in meters
            connector = await _open_external_connector(self, motion_group)
            await _placed(connector)
            connector.stream_joint_count = 2
            connector.joint_indices = [0, 1]
            _read_back(connector, [0.5, 1.0], [0.2, 2.0])
        await _receive(connector, [0.0, 0.0])

        assert_close(self, ([500.0, 1.0], [200.0, 2.0]), connector.stream.replies[-1])

    async def test_a_failing_readback_is_reported_once(self):
        connector = await _open_external_connector(self)
        await _placed(connector)
        connector.motion_group.articulation.get_joint_positions.side_effect = (
            RuntimeError("physics view torn down")
        )

        with mock.patch.object(msc.carb, "log_warn") as log_warn:
            connector.on_frame()
            connector.on_frame()

        self.assertEqual(1, log_warn.call_count)

    async def test_reply_echoes_command_again_after_readback_failure(self):
        """A sample that can no longer be refreshed must go, or replies would
        repeat a frozen state the controller waits on forever."""
        connector = await _open_external_connector(self)
        await _placed(connector)
        _read_back(connector, [0.5] * 6, [0.1] * 6)
        connector.motion_group.articulation.get_joint_positions.side_effect = (
            RuntimeError("physics view torn down")
        )

        connector.on_frame()
        await _receive(connector, [1.0] * 6)

        assert_close(self, ([1.0] * 6, [0.0] * 6), connector.stream.replies[-1])

    async def test_reply_echoes_command_once_the_physics_view_is_gone(self):
        connector = await _open_external_connector(self)
        await _placed(connector)
        _read_back(connector, [0.5] * 6, [0.1] * 6)
        connector.motion_group.articulation._articulation_view._physics_view = None

        connector.on_frame()
        await _receive(connector, [1.0] * 6)

        assert_close(self, ([1.0] * 6, [0.0] * 6), connector.stream.replies[-1])

    async def test_changed_isaacsim_internals_are_reported_once(self):
        """The physics-view check reads a private attribute; if that ever
        disappears the feature must say so, not fail silently."""
        connector = await _open_external_connector(self)
        await _placed(connector)
        del connector.motion_group.articulation._articulation_view

        with mock.patch.object(msc.carb, "log_warn") as log_warn:
            connector.on_frame()
            connector.on_frame()

        self.assertEqual(1, log_warn.call_count)

    async def test_reply_echoes_command_with_physics_feedback_off(self):
        with mock.patch.object(msc.carb.settings, "get_settings") as get_settings:
            get_settings.return_value.get.return_value = False
            connector = await _open_external_connector(self)
        _read_back(connector, [0.5] * 6, [0.1] * 6)

        await _receive(connector, [1.0] * 6)

        assert_close(self, [([1.0] * 6, [0.0] * 6)], connector.stream.replies)


class TestExternalStreamPacing(omni.kit.test.AsyncTestCase):
    """NOVA moves on one controller cycle per reply, so commands are answered
    only as far ahead as the simulation's next steps need them."""

    MESSAGES_WITHOUT_POSITIONS = ({"result": []}, {"result": [{"value": {}}]})

    async def test_a_simulation_that_stands_keeps_nova_waiting(self):
        connector = await _open_external_connector(self)

        waiting = await _receive_until_one_waits(connector)

        self.assertFalse(waiting.done())
        await _cancel(waiting)

    async def test_the_next_physics_step_answers_the_waiting_command(self):
        connector = await _open_external_connector(self)
        waiting = await _receive_until_one_waits(connector)
        answered = len(connector.stream.replies)

        _advance(connector)
        await asyncio.wait_for(waiting, timeout=1.0)

        self.assertEqual(answered + 1, len(connector.stream.replies))

    async def test_one_physics_step_answers_one_command_per_whole_cycle(self):
        connector = await _open_external_connector(self)
        waiting = await _receive_until_one_waits(connector)
        answered = len(connector.stream.replies)

        _advance(connector)
        await asyncio.wait_for(waiting, timeout=1.0)
        waiting_again = await _receive_until_one_waits(connector)

        # A 1/60 s step holds 4.17 cycles of 4 ms.
        whole_cycles = int(PHYSICS_STEP_S / CONTROLLER_CYCLE_S)
        self.assertEqual(whole_cycles, len(connector.stream.replies) - answered)
        await _cancel(waiting_again)

    async def test_commands_that_cannot_be_used_keep_nova_waiting_too(self):
        """Each stands for a controller cycle all the same. Answered at once,
        they would let NOVA run ahead of the simulation."""
        connector = await _open_external_connector(self)

        with mock.patch.object(msc.carb, "log_error"):
            waiting = await _receive_until_one_waits(connector, [float("nan")] * 6)

        self.assertFalse(waiting.done())
        await _cancel(waiting)

    async def test_a_message_without_positions_is_answered_too(self):
        """NOVA sends its next command only after a reply. Unanswered, one
        such message would end the stream for good."""
        for message in self.MESSAGES_WITHOUT_POSITIONS:
            with self.subTest(message=message):
                connector = await _open_external_connector(self)

                with mock.patch.object(msc.carb, "log_error"):
                    await asyncio.wait_for(
                        connector.receive_message(json.dumps(message)), timeout=1.0
                    )

                self.assertEqual(1, len(connector.stream.replies))

    async def test_messages_without_positions_are_reported_once(self):
        """Answered like commands, they can come with every controller cycle."""
        for message in self.MESSAGES_WITHOUT_POSITIONS:
            with self.subTest(message=message):
                connector = await _open_external_connector(self)

                with mock.patch.object(msc.carb, "log_error") as log_error:
                    for _ in range(3):
                        await asyncio.wait_for(
                            connector.receive_message(json.dumps(message)),
                            timeout=1.0,
                        )

                self.assertEqual(1, log_error.call_count)

    async def test_a_command_that_cannot_be_used_holds_the_last_usable_one(self):
        """For its controller cycle, so that the commands after it keep theirs."""
        connector = await _open_external_connector(self)
        applied = _record_applied(connector)
        await _receive(connector, [1.0] * 6)
        with mock.patch.object(msc.carb, "log_error"):
            await _receive(connector, [float("nan")] * 6)
        await _receive(connector, [2.0] * 6)

        for frame in range(2):
            _advance(connector, frame, step_s=CONTROLLER_CYCLE_S)
            connector.apply_step_targets()

        assert_close(self, [[1.0] * 6, [2.0] * 6], [target for target, _ in applied])

    async def test_a_controller_slower_than_the_simulation_is_reported_once(self):
        connector = await _open_external_connector(self)
        await _receive(connector, [0.1] * 6)

        with mock.patch.object(msc.carb, "log_warn") as log_warn:
            # No further command arrives, so every step runs without its own.
            for frame in range(2 * msc.STARVED_STEPS_TO_REPORT):
                _advance(connector, frame)

        self.assertEqual(1, log_warn.call_count)


class TestStepWaitsForItsCommand(omni.kit.test.AsyncTestCase):
    """NOVA's command stream stands still for a moment now and then. A step
    that went on without its commands would leave the robot standing in the
    middle of a move."""

    # A binary fraction, so that the steps of a second add up to exactly
    # one and the try falls on a step the tests can name.
    STEP_S = 1.0 / 64.0
    STEPS_PER_TRY = round(msc.TRY_WAITING_AGAIN_AFTER_S / STEP_S)

    async def setUp(self):
        # Time passes in the waits only, as much as each is said to take.
        self.clock = FakeClock()
        self.wait_limits = CommandWaitLimits(longest_wait_s=0.3, allowance_s=1.0)
        self.frames = itertools.count()

    async def _connector_with_one_command(self) -> MotionStreamConnector:
        """Every step of it misses commands until more are received."""
        connector = await _open_external_connector(self, clock=self.clock)
        await _receive(connector, [0.1] * 6)
        return connector

    def _patience_of_steps(
        self,
        *connectors: MotionStreamConnector,
        steps: int,
        commands_after_s: float | None = 0.0,
    ) -> list[float]:
        """How long each wait in the steps was allowed to take. The steps run
        as the service runs them, one frame each. The commands come
        *commands_after_s* into a wait, or never."""

        def wait(_step_s: float, timeout_s: float) -> bool:
            if commands_after_s is None:
                return False
            if commands_after_s <= timeout_s:
                self.clock.advance(commands_after_s)
                return True
            # A wait in vain overruns its timeout a little, as real ones do.
            self.clock.advance(timeout_s + 0.01)
            return False

        with mock.patch.object(
            CommandPlayback, "wait_for_step", side_effect=wait
        ) as wait_for_step:
            for _ in range(steps):
                self._step(connectors)
        return [call.args[1] for call in wait_for_step.call_args_list]

    def _step(self, connectors: tuple[MotionStreamConnector, ...]) -> None:
        frame = next(self.frames)
        self.wait_limits.start_step(self.STEP_S, self.clock(), frame)
        for connector in connectors:
            step = PlaybackStep(
                self.STEP_S, self.clock(), frame, SimulationPace(), self.wait_limits
            )
            connector.advance_playback(step)

    def _assert_full_waits(self, count: int, patience: list[float]) -> None:
        """A full wait ends at the step's deadline, 0.3 s after the step
        started."""
        self.assertEqual(count, len(patience))
        for timeout_s in patience:
            self.assertAlmostEqual(0.3, timeout_s)

    async def test_a_step_waits_for_commands_that_are_late(self):
        connector = await self._connector_with_one_command()

        self._assert_full_waits(1, self._patience_of_steps(connector, steps=1))

    async def test_a_step_that_has_its_commands_does_not_wait(self):
        connector = await self._connector_with_one_command()
        for _ in range(5):
            await _receive(connector, [0.1] * 6)

        self.assertEqual([], self._patience_of_steps(connector, steps=1))

    async def test_a_step_after_the_connection_dropped_does_not_wait(self):
        """NOVA sends nothing until it is connected again, and then it counts
        its cycles anew."""
        connector = await self._connector_with_one_command()
        on_disconnect = msc.ReconnectingWebsocket.call_args.kwargs["on_disconnect"]

        await on_disconnect()

        self.assertEqual([], self._patience_of_steps(connector, steps=1))

    async def test_after_a_wait_in_vain_the_next_step_does_not_wait(self):
        """NOVA may be gone, and Kit must not stand still step after step."""
        connector = await self._connector_with_one_command()

        patience = self._patience_of_steps(connector, steps=2, commands_after_s=None)

        self._assert_full_waits(1, patience)

    async def test_a_step_that_has_its_commands_lets_the_next_ones_wait_again(self):
        connector = await self._connector_with_one_command()
        self._patience_of_steps(connector, steps=1, commands_after_s=None)
        for _ in range(5):
            await _receive(connector, [0.1] * 6)

        # The first step has its commands, the second runs out of them.
        self._assert_full_waits(1, self._patience_of_steps(connector, steps=2))

    async def test_going_on_without_waiting_a_step_tries_again_after_a_while(self):
        """A NOVA that was slow or silent may be back, and no step that has
        its commands would tell: a slow NOVA never gets ahead by itself."""
        connector = await self._connector_with_one_command()
        self._patience_of_steps(connector, steps=1, commands_after_s=None)

        before_the_try = self._patience_of_steps(
            connector, steps=self.STEPS_PER_TRY - 1, commands_after_s=None
        )
        the_try = self._patience_of_steps(connector, steps=1, commands_after_s=None)
        after_it = self._patience_of_steps(connector, steps=2, commands_after_s=None)

        self.assertEqual([], before_the_try)
        assert_close(self, [self.STEP_S], the_try)
        self.assertEqual([], after_it)

    async def test_a_new_run_without_waiting_waits_the_whole_while_for_its_try(self):
        connector = await self._connector_with_one_command()
        self._patience_of_steps(
            connector, steps=self.STEPS_PER_TRY - 2, commands_after_s=None
        )
        for _ in range(5):
            await _receive(connector, [0.1] * 6)
        # One step has its commands, the next one waits for more in vain.
        self._patience_of_steps(connector, steps=2, commands_after_s=None)

        before_the_try = self._patience_of_steps(
            connector, steps=self.STEPS_PER_TRY - 1, commands_after_s=None
        )

        self.assertEqual([], before_the_try)

    async def test_a_try_ends_at_the_steps_deadline_too(self):
        """Robots whose NOVA is gone must not each add a try to a step that
        waited its longest already."""
        first = await self._connector_with_one_command()
        second = await self._connector_with_one_command()
        # The second robot waits in vain and goes on without waiting. Its
        # try falls into the step after these.
        self._patience_of_steps(second, steps=self.STEPS_PER_TRY, commands_after_s=None)

        # The first robot's wait runs past the deadline of the step.
        patience = self._patience_of_steps(first, second, steps=1, commands_after_s=1.0)

        assert_close(self, [0.3, 0.0], patience)

    async def test_a_try_that_gets_its_commands_brings_the_waiting_back(self):
        connector = await self._connector_with_one_command()
        self._patience_of_steps(
            connector, steps=self.STEPS_PER_TRY, commands_after_s=None
        )

        # The try, and three steps that wait again.
        patience = self._patience_of_steps(connector, steps=4)

        self.assertAlmostEqual(self.STEP_S, patience[0])
        self._assert_full_waits(3, patience[1:])

    async def test_a_try_waits_one_step_whatever_the_allowance_holds(self):
        """It has to find a NOVA that spent the allowance and is fast again."""
        self.wait_limits = CommandWaitLimits(longest_wait_s=0.3, allowance_s=0.005)
        connector = await self._connector_with_one_command()

        patience = self._patience_of_steps(
            connector, steps=self.STEPS_PER_TRY + 2, commands_after_s=None
        )

        assert_close(self, [0.005, self.STEP_S], patience)

    async def test_a_nova_that_is_slow_all_the_time_is_not_waited_for_for_ever(self):
        """Every step would wait for it, and Kit would crawl."""
        self.wait_limits = CommandWaitLimits(longest_wait_s=0.3, allowance_s=0.1)
        connector = await self._connector_with_one_command()

        # A wait of 40 ms takes more off the allowance than a frame earns back.
        patience = self._patience_of_steps(connector, steps=10, commands_after_s=0.04)

        self.assertGreater(len(patience), 1)
        self.assertLess(len(patience), 10)

    async def test_a_nova_a_little_slower_than_the_simulation_is_waited_for(self):
        """Each frame earns a step of 15.6 ms back, more than a wait of 5 ms
        takes."""
        self.wait_limits = CommandWaitLimits(longest_wait_s=0.3, allowance_s=0.02)
        connector = await self._connector_with_one_command()

        patience = self._patience_of_steps(connector, steps=10, commands_after_s=0.005)

        self.assertEqual(10, len(patience))

    async def test_the_streams_of_a_step_share_one_allowance(self):
        """While one robot waits, the other robots' commands keep coming, so
        allowances of their own would never run out."""
        self.wait_limits = CommandWaitLimits(longest_wait_s=0.3, allowance_s=0.05)
        first = await self._connector_with_one_command()
        second = await self._connector_with_one_command()

        patience = self._patience_of_steps(
            first, second, steps=1, commands_after_s=0.03
        )

        # The first robot's wait took 30 of the 50 ms.
        assert_close(self, [0.05, 0.02], patience)

    async def test_the_waits_of_one_step_end_together(self):
        """Robots whose NOVA is gone must not each wait the longest wait in
        the same step."""
        first = await self._connector_with_one_command()
        second = await self._connector_with_one_command()

        patience = self._patience_of_steps(first, second, steps=1, commands_after_s=1.0)

        assert_close(self, [0.3, 0.0], patience)


class TestExternalStreamOpen(omni.kit.test.AsyncTestCase):
    """open() up to the websocket, with NOVA's REST API and the websocket
    replaced. The stream's loop is the test's loop."""

    async def setUp(self):
        self.connector = MotionStreamConnector(
            _external_motion_group(), place_first_target=True
        )
        _stub_nova_rest_api(self, self.connector)
        self.websocket_class = _patch_websocket(self)
        self.websocket = self.websocket_class.return_value

    def _on_connect(self):
        return self.websocket_class.call_args.kwargs["on_connect"]

    def _sent_positions(self) -> list[list[float]]:
        return [
            json.loads(call.args[0])["states"][0]["value"]["positions"]
            for call in self.websocket.send.call_args_list
        ]

    async def test_the_external_stream_runs_on_the_background_loop(self):
        background_event_loop = mock.sentinel.background_event_loop

        with mock.patch.object(
            msc, "get_background_event_loop", return_value=background_event_loop
        ):
            await self.connector.open()

        self.assertIs(
            background_event_loop, self.websocket_class.call_args.kwargs["loop"]
        )

    async def test_the_external_stream_asks_for_the_description_once(self):
        """For the controller's cycle time. The joint limits are for the
        playback of the state stream only."""
        await self.connector.open()

        self.connector.get_motion_group_description.assert_awaited_once_with()

    async def test_a_monitor_stream_runs_on_the_background_loop_too(self):
        """On Kit's loop a state would be up to a frame old before it is read."""
        self.connector.configuration.use_external_joint_stream = False
        background_event_loop = mock.sentinel.background_event_loop

        with mock.patch.object(
            msc, "get_background_event_loop", return_value=background_event_loop
        ):
            await self.connector.open()

        websocket_arguments = self.websocket_class.call_args.kwargs
        self.assertIs(background_event_loop, websocket_arguments["loop"])
        self.assertIsNone(websocket_arguments["on_connect"])

    async def test_a_missing_cycle_time_stops_open_before_it_connects(self):
        self.connector.get_motion_group_description.return_value = mock.MagicMock(
            cycle_time=None
        )

        with self.assertRaisesRegex(ValueError, "no controller cycle time"):
            await self.connector.open()

        self.websocket_class.assert_not_called()

    async def test_a_nova_that_takes_too_long_over_the_cycle_time_fails_the_open(
        self,
    ):
        """Waiting for ever would leave a stream that never connects."""

        async def never_answers():
            await asyncio.Event().wait()

        self.connector.get_motion_group_description.side_effect = never_answers

        with (
            mock.patch.object(msc, "CYCLE_TIME_TIMEOUT_S", 0.01),
            self.assertRaisesRegex(msc.MissingCycleTimeError, "controller cycle time"),
        ):
            await self.connector.open()

        self.websocket_class.assert_not_called()

    async def test_the_first_state_reported_is_novas_own(self):
        """Not the scene's pose the articulation stands in until the first
        target sets its joints to NOVA's: NOVA would show its robot jump there
        and back."""
        await self.connector.open()
        _read_back(self.connector, [0.5] * 6, [0.1] * 6)

        await self._on_connect()()

        assert_close(self, [[0.2] * 6], self._sent_positions())

    async def test_the_first_state_reported_is_read_right_before_the_connect(self):
        """The requests of open() take time. A robot that moved meanwhile
        would jump back to where it stood before them."""
        self.connector.get_motion_group_state.side_effect = [
            mock.MagicMock(joint_position=[0.2] * 6),
            mock.MagicMock(joint_position=[0.7] * 6),
        ]
        await self.connector.open()

        await self._on_connect()()

        assert_close(self, [[0.7] * 6], self._sent_positions())

    async def test_each_connect_sends_the_simulation_state(self):
        await self.connector.open()

        await self._on_connect()()
        await _receive(self.connector, [1.0] * 6)
        await self._on_connect()()

        # NOVA's joints at open, the reply, then after the reconnect the last
        # command, since nothing was measured.
        assert_close(self, [[0.2] * 6, [1.0] * 6, [1.0] * 6], self._sent_positions())

    async def test_a_reconnect_sends_no_command_that_could_not_be_used(self):
        await self.connector.open()
        await self._on_connect()()
        await _receive(self.connector, [1.0] * 6)
        with mock.patch.object(msc.carb, "log_error"):
            await _receive(self.connector, [float("nan")] * 6)

        await self._on_connect()()

        # NOVA's joints at open, two replies, then after the reconnect the last
        # command that could be used.
        assert_close(
            self, [[0.2] * 6, [1.0] * 6, [1.0] * 6, [1.0] * 6], self._sent_positions()
        )

    async def test_a_connect_forgets_the_commands_before_it(self):
        """NOVA counts its cycles anew after a connect, so it must not be kept
        waiting for the commands it sent before."""
        await self.connector.open()
        waiting = await _receive_until_one_waits(self.connector)
        await _cancel(waiting)
        sent_before = self.websocket.send.await_count

        await self._on_connect()()
        await _receive(self.connector, [1.0] * 6)

        # The state for the connect, and the reply that no longer waits.
        self.assertEqual(sent_before + 2, self.websocket.send.await_count)

    async def test_a_connector_closed_during_open_never_connects(self):
        state_requested = asyncio.Event()
        release_state = asyncio.Event()

        async def slow_state():
            state_requested.set()
            await release_state.wait()
            return mock.MagicMock(joint_position=[0.0] * 6)

        self.connector.get_motion_group_state = slow_state
        opening = asyncio.ensure_future(self.connector.open())
        await asyncio.wait_for(state_requested.wait(), timeout=1.0)
        await self.connector.close()
        release_state.set()
        await asyncio.wait_for(opening, timeout=1.0)

        self.websocket_class.assert_not_called()

    async def test_a_connector_closed_during_open_leaves_the_controller_mode_alone(
        self,
    ):
        """A pause right after Play closes the stream while open() still
        talks to NOVA."""

        async def closed_meanwhile():
            await self.connector.close()
            return mock.MagicMock(cycle_time=CONTROLLER_CYCLE_MS)

        self.connector.get_motion_group_description.side_effect = closed_meanwhile

        await self.connector.open()

        controller_api = msc.wb.ControllerApi.return_value
        controller_api.get_current_robot_controller_state.assert_not_awaited()
        self.websocket_class.assert_not_called()

    async def test_close_reaches_a_websocket_that_is_not_streaming_yet(self):
        """The websocket sets the flag on its own loop, after open() returned."""
        self.websocket.streaming = False
        await self.connector.open()

        await self.connector.close()

        self.websocket.close.assert_awaited_once_with()


class TestMonitorStreamJointLimits(omni.kit.test.AsyncTestCase):
    """open() hands NOVA's joint limits to the playback of the state stream,
    which tells the robot's own motion from a jump by them."""

    async def setUp(self):
        motion_group = _external_motion_group()
        stream_configuration = motion_group.configuration.motion_stream_configuration
        stream_configuration.use_external_joint_stream = False
        self.connector = MotionStreamConnector(motion_group, place_first_target=True)
        _stub_nova_rest_api(self, self.connector)
        self.description = make_mock_description()
        self.connector.get_motion_group_description.return_value = self.description
        self.websocket_class = _patch_websocket(self)
        self.playback_class = start_patch(self, mock.patch.object(msc, "StatePlayback"))

    def _limits_of_joint(self, joint: int):
        return self.description.operation_limits.auto_limits.joints[joint]

    async def test_the_stream_is_played_back_with_the_speed_limit_of_every_joint(self):
        await self.connector.open()
        await self.connector.receive_message(_state([1.0] * 6))

        self.playback_class.assert_called_once_with([6.28] * 6)
        self.playback_class.return_value.add_sample.assert_called_once()

    async def test_limits_for_another_number_of_joints_are_left_out(self):
        """Paired by position they would put a limit on the wrong joint."""
        self.description.operation_limits.auto_limits.joints.pop()

        await self.connector.open()

        self.playback_class.assert_called_once_with([])

    async def test_one_missing_limit_leaves_all_out(self):
        self._limits_of_joint(2).velocity = None

        await self.connector.open()

        self.playback_class.assert_called_once_with([])

    async def test_a_limit_of_zero_leaves_all_out(self):
        """No joint can be told to have jumped by it."""
        self._limits_of_joint(2).velocity = 0.0

        await self.connector.open()

        self.playback_class.assert_called_once_with([])

    async def test_a_limit_below_zero_leaves_all_out(self):
        self._limits_of_joint(2).velocity = -6.28

        await self.connector.open()

        self.playback_class.assert_called_once_with([])

    async def test_a_description_without_limits_is_no_error(self):
        self.description.operation_limits = None

        await self.connector.open()

        self.playback_class.assert_called_once_with([])

    async def _assert_streams_without_limits(self) -> None:
        await self.connector.open()

        self.playback_class.assert_called_once_with([])
        self.websocket_class.return_value.open.assert_awaited_once_with()

    async def test_a_nova_that_refuses_the_limits_still_streams(self):
        self.connector.get_motion_group_description.side_effect = msc.wb.ApiException(
            status=500, reason="no description"
        )

        await self._assert_streams_without_limits()

    async def test_a_connection_lost_over_the_limits_does_not_end_the_open(self):
        self.connector.get_motion_group_description.side_effect = aiohttp.ClientError(
            "connection reset"
        )

        await self._assert_streams_without_limits()

    async def test_limits_the_client_cannot_read_still_let_the_stream_open(self):
        """One shape the bundled client does not know makes it reject the
        whole description."""
        self.connector.get_motion_group_description.side_effect = ValueError(
            "unknown zone shape"
        )

        await self._assert_streams_without_limits()

    async def test_a_nova_that_takes_too_long_over_the_limits_still_streams(self):
        async def never_answers():
            await asyncio.Event().wait()

        self.connector.get_motion_group_description.side_effect = never_answers

        with mock.patch.object(msc, "JOINT_LIMITS_TIMEOUT_S", 0.01):
            await self._assert_streams_without_limits()


class TestStatePlaybackWithJointLimits(omni.kit.test.AsyncTestCase):
    """A joint that covers the way to a state within NOVA's speed limit has
    moved there, and is played on past that state. One that was faster was
    set to a new pose, and playing on would carry it past where it went."""

    # The limit of every joint in make_mock_description, rad/s.
    SPEED_LIMIT = 6.28
    SAMPLE_PERIOD_S = 0.008

    async def setUp(self):
        motion_group = _external_motion_group()
        stream_configuration = motion_group.configuration.motion_stream_configuration
        stream_configuration.use_external_joint_stream = False
        self.connector = MotionStreamConnector(
            motion_group, place_first_target=True, clock=FakeClock()
        )
        self.connector.timeline = mock.MagicMock()
        self.connector.timeline.is_stopped.return_value = False
        self.connector.timeline.is_playing.return_value = True
        _stub_nova_rest_api(self, self.connector)
        self.connector.get_motion_group_description.return_value = (
            make_mock_description()
        )
        _patch_websocket(self)
        await self.connector.open()
        self.applied = _record_applied(self.connector)

    async def _target_a_step_past_the_newest_state(self, first_joint: float) -> float:
        """The first joint's target one physics step past the newest state.
        The joint rested for two states and stands at *first_joint* in the
        third."""
        for index, position in enumerate((0.0, 0.0, first_joint)):
            await self.connector.receive_message(
                _state([position] + [0.0] * 5, 53.0 + index * self.SAMPLE_PERIOD_S)
            )
        # The first step starts on the newest state, the second goes past it.
        _step(self.connector)
        _step(self.connector)
        return self.applied[-1][0][0]

    async def test_a_joint_within_its_limit_is_played_on_past_the_newest_state(self):
        moved_to = 0.5 * self.SPEED_LIMIT * self.SAMPLE_PERIOD_S

        target = await self._target_a_step_past_the_newest_state(moved_to)

        self.assertGreater(target, 2.0 * moved_to)

    async def test_a_joint_far_beyond_its_limit_stays_on_the_newest_state(self):
        set_to = 10.0 * self.SPEED_LIMIT * self.SAMPLE_PERIOD_S

        target = await self._target_a_step_past_the_newest_state(set_to)

        assert_close(self, set_to, target)


def _service_with(*streams, clock: FakeClock | None = None) -> MotionGroupService:
    """A service holding *streams*, as if start_streams had opened them. Its
    clock stands still unless the test moves it."""
    service = MotionGroupService(clock=clock or FakeClock())
    service.streams = {
        f"/World/mg_{index}": stream for index, stream in enumerate(streams)
    }
    return service


class TestStopStreams(omni.kit.test.AsyncTestCase):
    """A stream left open after STOP or PAUSE gets no more controller cycles,
    so an external joint stream never answers NOVA again."""

    async def test_a_connector_still_opening_is_closed(self):
        """A STOP or PAUSE can come while open() still waits for NOVA, before
        the connector has a websocket."""
        connector = mock.MagicMock()
        connector.stream = None
        connector.close = mock.AsyncMock()

        await _service_with(connector).stop_streams()

        connector.close.assert_awaited_once_with()

    async def test_a_connector_whose_prim_is_gone_is_closed(self):
        """Deleted, stripped of its MotionGroupAPI, or on a replaced stage."""
        connector = mock.MagicMock()
        connector.close = mock.AsyncMock()
        service = _service_with(connector)

        with (
            mock.patch.object(
                service, "get_all_motion_group_prim_paths", return_value=[]
            ),
            mock.patch.object(
                service,
                "has_motion_group",
                side_effect=ValueError("Prim at path /World/mg_0 is not valid"),
            ),
        ):
            await service.stop_streams()

        connector.close.assert_awaited_once_with()

    async def test_a_closed_stream_holds_its_robot_in_place(self):
        """After the close, so that a write that fails cannot keep it open."""
        connector = mock.MagicMock()
        order: list[str] = []
        connector.close = mock.AsyncMock(side_effect=lambda: order.append("close"))
        connector.hold_position.side_effect = lambda: order.append("hold")

        await _service_with(connector).stop_streams()

        self.assertEqual(["close", "hold"], order)

    async def test_a_stream_that_cannot_be_closed_still_holds_its_robot(self):
        connector = mock.MagicMock()
        connector.close = mock.AsyncMock(side_effect=RuntimeError("socket gone"))

        with mock.patch.object(msc.carb, "log_error"):
            await _service_with(connector).stop_streams()

        connector.hold_position.assert_called_once_with()

    async def test_a_stream_that_cannot_be_closed_is_closed_again_by_the_next_stop(
        self,
    ):
        """Still running, it would hold NOVA with nobody left to close it."""
        connector = mock.MagicMock()
        connector.close = mock.AsyncMock(
            side_effect=[RuntimeError("socket gone"), None]
        )
        service = _service_with(connector)

        with mock.patch.object(msc.carb, "log_error"):
            await service.stop_streams()
        await service.stop_streams()
        await service.stop_streams()

        self.assertEqual(2, connector.close.await_count)

    async def test_a_stream_whose_close_was_cancelled_is_closed_by_the_next_stop(
        self,
    ):
        """A caller cancelled during the close must not leave a stream that
        no stop can reach any more."""
        connector = mock.MagicMock()
        connector.close = mock.AsyncMock(side_effect=[asyncio.CancelledError(), None])
        service = _service_with(connector)

        with self.assertRaises(asyncio.CancelledError):
            await service.stop_streams()
        await service.stop_streams()

        self.assertEqual(2, connector.close.await_count)

    async def test_a_failing_hold_does_not_hide_why_the_close_failed(self):
        connector = mock.MagicMock()
        connector.close = mock.AsyncMock(side_effect=RuntimeError("socket gone"))
        connector.hold_position.side_effect = RuntimeError("no articulation")
        service = _service_with(connector)

        with (
            mock.patch.object(msc.carb, "log_warn"),
            mock.patch.object(msc.carb, "log_error") as log_error,
        ):
            await service.stop_streams()

        self.assertIn("socket gone", log_error.call_args.args[0])

    async def test_a_failing_hold_does_not_fail_a_close_that_worked(self):
        connector = mock.MagicMock()
        connector.close = mock.AsyncMock()
        connector.hold_position.side_effect = RuntimeError("no articulation")
        service = _service_with(connector)

        with (
            mock.patch.object(msc.carb, "log_warn"),
            mock.patch.object(msc.carb, "log_error") as log_error,
        ):
            await service.stop_streams()
        # Dropped: the next stop finds nothing left to close.
        await service.stop_streams()

        log_error.assert_not_called()
        self.assertEqual(1, connector.close.await_count)


class TestStreamThatFailsToStart(omni.kit.test.AsyncTestCase):
    """ensure_stream_live rebuilds a stream that PLAY never brought up. One
    that fails to start must not stay behind, or the next call would wait for
    it."""

    async def setUp(self):
        self.connector = mock.MagicMock()
        self.connector.close = mock.AsyncMock()
        self.connector.motion_group.articulation.initialize.side_effect = RuntimeError(
            "no physics view"
        )
        self.configuration = mock.MagicMock(enabled=True)
        self.service = MotionGroupService()
        self.service.timeline = mock.MagicMock()
        self.service.timeline.is_stopped.return_value = False
        for name, value in (
            ("get_all_motion_group_prim_paths", ["/World/mg_0"]),
            ("get_motion_group_configuration", self.configuration),
        ):
            start_patch(self, mock.patch.object(self.service, name, return_value=value))
        service_module = "wandelbots.omni.manipulators.motion_group_service"
        start_patch(self, mock.patch(f"{service_module}.MotionGroup"))
        start_patch(
            self,
            mock.patch(
                f"{service_module}.MotionStreamConnector", return_value=self.connector
            ),
        )

    async def test_it_is_closed_and_dropped(self):
        live = await self.service.ensure_stream_live(
            self.configuration.motion_stream_configuration
        )
        closed_by_the_failed_start = self.connector.close.await_count
        await self.service.stop_streams()

        self.assertFalse(live)
        self.assertEqual(1, closed_by_the_failed_start)
        # Dropped: the stop finds nothing left to close.
        self.assertEqual(1, self.connector.close.await_count)


class TestPhysicsStepSubscription(omni.kit.test.AsyncTestCase):
    """SimulationManager forgets every callback when a stage opens or closes,
    and tells nobody."""

    async def setUp(self):
        self.simulation_manager = start_patch(
            self,
            mock.patch(
                "wandelbots.omni.manipulators.motion_group_service.SimulationManager"
            ),
        )
        self.simulation_manager.register_callback.side_effect = itertools.count(1)
        self.connector = mock.MagicMock()
        self.connector.close = mock.AsyncMock()
        self.service = _service_with(self.connector)
        # No motion group on the stage: the starts below only subscribe.
        start_patch(
            self,
            mock.patch.object(
                self.service, "get_all_motion_group_prim_paths", return_value=[]
            ),
        )

    async def tearDown(self):
        # Drops the subscription to the application's update events too.
        await self.service.stop_streams()

    async def test_every_start_registers_the_callback_anew(self):
        """The id of the start before may stand for nothing by now."""
        await self.service.start_streams()
        await self.service.start_streams()

        self.assertEqual(2, self.simulation_manager.register_callback.call_count)
        self.simulation_manager.deregister_callback.assert_called_once_with(1)

    async def test_a_callback_that_is_gone_does_not_block_the_next_start(self):
        """Isaac Sim 5.1 raises for an id it has dropped itself."""
        self.simulation_manager.deregister_callback.side_effect = Exception(
            "no callback 1"
        )
        await self.service.start_streams()

        await self.service.start_streams()

        self.assertEqual(2, self.simulation_manager.register_callback.call_count)

    async def test_a_callback_from_before_a_stage_change_is_not_deregistered(self):
        """SimulationManager counts its ids anew then, so the number kept
        from before may be somebody else's callback by now."""
        await self.service.start_streams()
        self.service.on_stage_changed()

        await self.service.stop_streams()

        self.simulation_manager.deregister_callback.assert_not_called()

    async def test_a_stage_change_closes_the_open_streams(self):
        """Without the callback no target reaches PhysX any more, and the
        streams' motion groups belong to the stage that is gone."""
        await self.service.start_streams()

        self.service.on_stage_changed()
        await settle()

        self.connector.close.assert_awaited_once_with()

    async def test_a_callback_that_is_gone_does_not_keep_the_streams_open(self):
        self.simulation_manager.deregister_callback.side_effect = Exception(
            "no callback 1"
        )
        await self.service.start_streams()

        await self.service.stop_streams()

        self.connector.close.assert_awaited_once_with()


def _stream_connector(configuration: mock.MagicMock) -> mock.MagicMock:
    """A stream connector for *configuration* that opens, closes and is live."""
    connector = mock.MagicMock()
    connector.configuration = configuration
    connector.close = mock.AsyncMock()
    connector.open = mock.AsyncMock()
    return connector


class _ServiceWithOneRobot(omni.kit.test.AsyncTestCase):
    """A service whose stage has one motion group, /World/mg_0. The stream
    connector it builds for it is self.connector, and the timeline plays."""

    async def setUp(self):
        self.configuration = mock.MagicMock(enabled=True)
        self.stream_configuration = self.configuration.motion_stream_configuration
        self.connector = _stream_connector(self.stream_configuration)
        self.service = MotionGroupService()
        self.service.timeline = mock.MagicMock()
        self.service.timeline.is_stopped.return_value = False
        self.service.timeline.is_playing.return_value = True
        for name, value in (
            ("get_all_motion_group_prim_paths", ["/World/mg_0"]),
            ("get_motion_group_configuration", self.configuration),
        ):
            start_patch(self, mock.patch.object(self.service, name, return_value=value))
        service_module = "wandelbots.omni.manipulators.motion_group_service"
        start_patch(self, mock.patch(f"{service_module}.SimulationManager"))
        start_patch(self, mock.patch(f"{service_module}.MotionGroup"))
        self.connector_class = start_patch(
            self,
            mock.patch(
                f"{service_module}.MotionStreamConnector", return_value=self.connector
            ),
        )

    async def tearDown(self):
        # Drops the subscription to the application's update events too.
        await self.service.stop_streams()

    async def _ensure_stream_live(self) -> bool:
        return await self.service.ensure_stream_live(self.stream_configuration)


class TestStreamWhilePaused(_ServiceWithOneRobot):
    """The replies of an external joint stream wait for physics steps. Opened
    while the timeline is paused, it would hold NOVA's controller."""

    async def test_no_stream_is_opened_while_the_timeline_is_paused(self):
        self.service.timeline.is_playing.return_value = False

        live = await self._ensure_stream_live()

        self.assertFalse(live)
        self.connector_class.assert_not_called()

    async def test_a_playing_timeline_gets_its_stream(self):
        live = await self._ensure_stream_live()

        self.assertTrue(live)
        self.connector.open.assert_awaited_once_with()


class TestStreamThatFailsToOpen(_ServiceWithOneRobot):
    """open() runs as a task of its own. A stream it could not open never
    connects, and left behind every ensure_stream_live would wait for it."""

    async def setUp(self):
        await super().setUp()
        self.connector.is_live = False
        self.connector.open.side_effect = ValueError("no controller cycle time")

    async def test_it_is_closed_and_dropped(self):
        with mock.patch.object(msc.carb, "log_error"):
            live = await self._ensure_stream_live()
        closed_by_the_failed_open = self.connector.close.await_count
        await self.service.stop_streams()

        self.assertFalse(live)
        self.assertEqual(1, closed_by_the_failed_open)
        # Dropped: the stop finds nothing left to close.
        self.assertEqual(1, self.connector.close.await_count)

    async def test_nobody_waits_for_it_to_come_up(self):
        with mock.patch.object(msc.carb, "log_error"):
            started_s = time.perf_counter()
            await self._ensure_stream_live()

        self.assertLess(time.perf_counter() - started_s, 2.0)

    async def _notifications_of_a_failed_open(self, error: Exception) -> mock.MagicMock:
        self.connector.open.side_effect = error
        notification_manager = start_patch(
            self, mock.patch("wandelbots.omni.manipulators.motion_group_service.nm")
        )
        with mock.patch.object(msc.carb, "log_error"):
            await self._ensure_stream_live()
        return notification_manager.post_notification

    async def test_a_missing_cycle_time_is_shown_to_the_user(self):
        """The robot stands still, and a log line alone does not say why."""
        post_notification = await self._notifications_of_a_failed_open(
            msc.MissingCycleTimeError("NOVA reports no controller cycle time")
        )

        post_notification.assert_called_once()
        self.assertIn("no controller cycle time", post_notification.call_args.args[0])
        self.assertFalse(post_notification.call_args.kwargs["hide_after_timeout"])

    async def test_other_failures_are_only_logged(self):
        post_notification = await self._notifications_of_a_failed_open(
            RuntimeError("connection refused")
        )

        post_notification.assert_not_called()


class TestPauseWhileStreamsStart(_ServiceWithOneRobot):
    """Play probes every host before it opens a stream, which takes a while.
    A pause in that time is no failure of the streams."""

    async def setUp(self):
        await super().setUp()
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, "/World/mg_0")
        start_patch(
            self,
            mock.patch(
                "wandelbots.omni.manipulators.motion_group_service"
                ".get_motion_group_configuration_from_prim",
                return_value=self.configuration,
            ),
        )

        async def pause_during_the_probe():
            self.service.timeline.is_playing.return_value = False

        self.configuration.check_connection = pause_during_the_probe

    async def tearDown(self):
        await super().tearDown()
        await omni.usd.get_context().new_stage_async()

    async def test_no_stream_is_opened_and_nothing_is_reported(self):
        with mock.patch.object(msc.carb, "log_error") as log_error:
            await self.service.start_streams()

        self.connector_class.assert_not_called()
        log_error.assert_not_called()


class TestFirstTargetOfALaterStream(_ServiceWithOneRobot):
    """After Play the robot stands in its authored pose, and after a pause
    NOVA's robot may have moved on, so the first target sets the joints. A
    stream restarted while the timeline plays drives them instead."""

    async def _stream_opened_after_a_pause(self) -> bool:
        """Whether the stream opened after a pause sets its first target."""
        self.service.timeline.is_playing.return_value = False
        await self.service.stop_streams()
        self.service.timeline.is_playing.return_value = True
        await self._ensure_stream_live()
        return self.connector_class.call_args.kwargs["place_first_target"]

    async def _stream_restarted(self) -> bool:
        """Whether a stream that is no longer live, restarted while the
        timeline plays, sets its first target."""
        self.connector.is_live = False
        self.connector_class.return_value = _stream_connector(self.stream_configuration)
        await self.service.ensure_stream_live(self.stream_configuration, timeout_s=0.0)
        return self.connector_class.call_args.kwargs["place_first_target"]

    async def test_the_first_stream_of_a_play_sets_the_joints(self):
        await self._ensure_stream_live()

        self.assertTrue(self.connector_class.call_args.kwargs["place_first_target"])

    async def test_a_stream_opened_after_a_pause_sets_the_joints(self):
        self.connector.has_applied_target = True
        await self._ensure_stream_live()

        self.assertTrue(await self._stream_opened_after_a_pause())

    async def test_a_stream_restarted_while_playing_drives_the_joints(self):
        self.connector.has_applied_target = True
        await self._ensure_stream_live()

        self.assertFalse(await self._stream_restarted())

    async def test_a_stream_restarted_for_another_controller_sets_the_joints(self):
        """The prim was assigned to another controller since. Its robot may
        stand anywhere, and driven there it would shove what it stands on."""
        self.connector.has_applied_target = True
        await self._ensure_stream_live()
        self.connector.configuration = mock.MagicMock()

        self.assertTrue(await self._stream_restarted())

    async def test_a_stream_before_it_that_wrote_no_target_does_not_count(self):
        self.connector.has_applied_target = False
        await self._ensure_stream_live()

        self.assertTrue(await self._stream_restarted())

    async def test_after_a_stop_the_joints_are_set_again(self):
        """The stop resets the robot to its authored pose."""
        self.connector.has_applied_target = True
        await self._ensure_stream_live()
        await self.service.stop_streams()

        self.service.on_timeline_stop()
        await self._ensure_stream_live()

        self.assertTrue(self.connector_class.call_args.kwargs["place_first_target"])

    async def test_a_stage_change_under_running_streams_sets_the_joints_again(
        self,
    ):
        """The streams are closed after the change. Their targets belong to
        the stage that is gone."""
        self.connector.has_applied_target = True
        await self._ensure_stream_live()

        self.service.on_stage_changed()
        await settle()
        await self._ensure_stream_live()

        self.assertTrue(self.connector_class.call_args.kwargs["place_first_target"])

    async def test_after_a_stage_change_the_joints_are_set_again(self):
        self.connector.has_applied_target = True
        await self._ensure_stream_live()
        await self.service.stop_streams()

        self.service.on_stage_changed()
        await self._ensure_stream_live()

        self.assertTrue(self.connector_class.call_args.kwargs["place_first_target"])


ROBOT_PATH = "/World/SleepRobot"
LINK_0_PATH = f"{ROBOT_PATH}/link_0"


class _SleepRobotStage(omni.kit.test.AsyncTestCase):
    """A stage with the two rigid bodies the sleep interface addresses, on the
    context because that is what the encoding reads."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, "/World")
        for path in (ROBOT_PATH, LINK_0_PATH):
            UsdPhysics.RigidBodyAPI.Apply(
                UsdGeom.Xform.Define(self.stage, path).GetPrim()
            )

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()


def _sleep_ready_connector() -> MotionStreamConnector:
    """A connector for the robot of _SleepRobotStage, whose bodies idle-sleep
    can address."""
    connector = _bare_connector()
    connector.motion_group.identifier = ROBOT_PATH
    connector.motion_group.articulation.prim_path = ROBOT_PATH
    return connector


def _frames(connector: MotionStreamConnector, count: int) -> None:
    """*count* rendered frames, as the service's frame hub runs them."""
    for _ in range(count):
        connector.on_frame()
        connector.maybe_sleep_when_idle()


def _slept_connector() -> MotionStreamConnector:
    """Put to sleep after a while without new states."""
    connector = _sleep_ready_connector()
    with mock.patch.object(msc, "get_physx_simulation_interface"):
        _frames(connector, msc.IDLE_SLEEP_FRAMES)
    return connector


def _bodies(physx_call: mock.MagicMock) -> list[int]:
    """The bodies a mocked PhysX sleep or wake call was made for, in order."""
    return [call.args[1] for call in physx_call.call_args_list]


def _encoded_robot_bodies() -> list[int]:
    return [
        PhysicsSchemaTools.sdfPathToInt(ROBOT_PATH),
        PhysicsSchemaTools.sdfPathToInt(LINK_0_PATH),
    ]


def _bodies_encoded_by_a_wake(connector: MotionStreamConnector) -> int:
    """How many bodies a wake resolves anew, instead of addressing the ones
    it resolved before."""
    with (
        mock.patch.object(msc, "get_physx_simulation_interface"),
        mock.patch.object(
            msc.PhysicsSchemaTools,
            "sdfPathToInt",
            wraps=PhysicsSchemaTools.sdfPathToInt,
        ) as encode,
    ):
        connector.wake_for_reset()
    return encode.call_count


async def _step_with_a_new_state(
    connector: MotionStreamConnector, joints: float = 1.0, second: float = 53.0
) -> list[str]:
    """What a step does once a state with all joints at *joints* has arrived:
    "wake" per body PhysX is told to wake, and "target" per target the
    articulation gets."""
    done: list[str] = []
    articulation = connector.motion_group.articulation
    articulation.apply_action.side_effect = lambda _action: done.append("target")
    await connector.receive_message(_state([joints] * 6, second))
    with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
        physx.return_value.wake_up.side_effect = lambda *_body: done.append("wake")
        _step(connector)
    return done


class TestSleepWhenIdle(_SleepRobotStage):
    """A robot without new states is put to sleep once, IDLE_SLEEP_FRAMES
    frames after the last frame that brought some."""

    async def test_a_robot_without_new_states_is_put_to_sleep_once(self):
        connector = _sleep_ready_connector()

        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            _frames(connector, msc.IDLE_SLEEP_FRAMES - 1)
            slept_too_early = _bodies(physx.return_value.put_to_sleep)
            _frames(connector, msc.IDLE_SLEEP_FRAMES + 1)

        self.assertEqual([], slept_too_early)
        self.assertEqual(
            _encoded_robot_bodies(), _bodies(physx.return_value.put_to_sleep)
        )

    async def test_a_frame_that_brought_states_starts_the_count_anew(self):
        connector = _sleep_ready_connector()

        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            _frames(connector, msc.IDLE_SLEEP_FRAMES - 1)
            await connector.receive_message(_state([1.0] * 6))
            _frames(connector, msc.IDLE_SLEEP_FRAMES - 1)
            slept_too_early = _bodies(physx.return_value.put_to_sleep)
            _frames(connector, 1)

        self.assertEqual([], slept_too_early)
        self.assertEqual(
            _encoded_robot_bodies(), _bodies(physx.return_value.put_to_sleep)
        )


class TestIdleSleepTargets(_SleepRobotStage):
    """Sleep targets must follow a rebuilt simulation view, and a target that
    is only temporarily gone must not disable idle-sleep for good."""

    async def test_rebuilt_physics_view_re_resolves_targets(self):
        connector = _slept_connector()
        connector.motion_group.articulation._articulation_view._physics_view = object()

        self.assertEqual(2, _bodies_encoded_by_a_wake(connector))

    async def test_unchanged_physics_view_keeps_resolved_targets(self):
        connector = _slept_connector()

        self.assertEqual(0, _bodies_encoded_by_a_wake(connector))

    async def test_disabled_body_does_not_disable_idle_sleep(self):
        """A playback merge disables the bodies for a while."""
        connector = _sleep_ready_connector()
        link_0_enabled = self.stage.GetPrimAtPath(LINK_0_PATH).GetAttribute(
            "physics:rigidBodyEnabled"
        )

        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            link_0_enabled.Set(False)
            _frames(connector, msc.IDLE_SLEEP_FRAMES)
            slept_while_disabled = _bodies(physx.return_value.put_to_sleep)
            link_0_enabled.Set(True)
            await connector.receive_message(_state([1.0] * 6))
            _frames(connector, msc.IDLE_SLEEP_FRAMES)

        self.assertEqual([], slept_while_disabled)
        self.assertEqual(
            _encoded_robot_bodies(), _bodies(physx.return_value.put_to_sleep)
        )

    async def test_interface_failure_logs_once_and_keeps_retrying(self):
        connector = _sleep_ready_connector()

        with (
            mock.patch.object(msc, "get_physx_simulation_interface") as physx,
            mock.patch.object(msc.carb, "log_warn") as log_warn,
        ):
            physx.return_value.put_to_sleep.side_effect = RuntimeError("no such body")
            physx.return_value.wake_up.side_effect = RuntimeError("no such body")
            _frames(connector, msc.IDLE_SLEEP_FRAMES)
            await connector.receive_message(_state([1.0] * 6))
            _frames(connector, msc.IDLE_SLEEP_FRAMES)

        # Every while without new states tries again, and only the first
        # failure is logged.
        self.assertEqual(2, physx.return_value.put_to_sleep.call_count)
        self.assertEqual(1, log_warn.call_count)

    async def test_a_call_that_works_lets_the_next_failure_log_again(self):
        connector = _sleep_ready_connector()

        with (
            mock.patch.object(msc, "get_physx_simulation_interface") as physx,
            mock.patch.object(msc.carb, "log_warn") as log_warn,
        ):
            physx.return_value.put_to_sleep.side_effect = RuntimeError("no such body")
            _frames(connector, msc.IDLE_SLEEP_FRAMES)
            # The new state wakes the robot, and that call works.
            await connector.receive_message(_state([1.0] * 6))
            _frames(connector, msc.IDLE_SLEEP_FRAMES)

        self.assertEqual(2, log_warn.call_count)

    async def test_missing_interface_disables_idle_sleep(self):
        connector = _sleep_ready_connector()

        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            physx.return_value.put_to_sleep.side_effect = AttributeError("gone")
            _frames(connector, msc.IDLE_SLEEP_FRAMES)
            await connector.receive_message(_state([1.0] * 6))
            _frames(connector, msc.IDLE_SLEEP_FRAMES)

        # A changed interface shape never recovers, so this one does latch.
        self.assertEqual(1, physx.return_value.put_to_sleep.call_count)
        physx.return_value.wake_up.assert_not_called()


class TestTargetWakesTheArticulation(_SleepRobotStage):
    """The frame hub wakes a sleeping robot for new states only after the
    physics steps of its frame, and a target written to a sleeping robot does
    nothing."""

    async def test_a_sleeping_robot_is_woken_before_its_target_is_written(self):
        connector = _slept_connector()

        done = await _step_with_a_new_state(connector)

        self.assertEqual(["wake", "wake", "target"], done)

    async def test_a_robot_that_was_woken_is_not_woken_again(self):
        connector = _slept_connector()
        await _step_with_a_new_state(connector)

        done = await _step_with_a_new_state(connector, joints=2.0, second=53.008)

        self.assertEqual(["target"], done)

    async def test_a_wake_that_did_not_happen_is_tried_again(self):
        link_0_enabled = self.stage.GetPrimAtPath(LINK_0_PATH).GetAttribute(
            "physics:rigidBodyEnabled"
        )
        connector = _slept_connector()
        link_0_enabled.Set(False)
        not_woken = await _step_with_a_new_state(connector)
        link_0_enabled.Set(True)

        done = await _step_with_a_new_state(connector, joints=2.0, second=53.008)

        self.assertEqual(["target"], not_woken)
        self.assertEqual(["wake", "wake", "target"], done)

    async def test_a_wake_for_new_states_that_did_not_happen_is_tried_again(self):
        """The frame hub wakes the robot for new states too. Had it counted
        its failed wake as done, no target would wake the robot any more."""
        link_0_enabled = self.stage.GetPrimAtPath(LINK_0_PATH).GetAttribute(
            "physics:rigidBodyEnabled"
        )
        connector = _slept_connector()
        link_0_enabled.Set(False)
        await connector.receive_message(_state([0.5] * 6))
        with mock.patch.object(msc, "get_physx_simulation_interface"):
            _frames(connector, 1)
        link_0_enabled.Set(True)

        done = await _step_with_a_new_state(connector, joints=1.0, second=53.008)

        self.assertEqual(["wake", "wake", "target"], done)

    async def test_a_target_that_changes_nothing_does_not_wake_the_robot(self):
        """A stream that went silent repeats its last target on every step.
        Waking for it would end every sleep one step after it began."""
        connector = _slept_connector()
        connector.apply_joints([1.0] * 6, [0.0] * 6)
        await connector.receive_message(_state([1.0] * 6))

        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            _step(connector)

        physx.return_value.wake_up.assert_not_called()


class TestWakeForReset(_SleepRobotStage):
    """A STOP has to wake the articulation or its reset never reaches the stage.

    Idle-sleep suppresses PhysX's per-frame transform writeback, which is the
    same path reset-on-stop uses to publish the restored joint values to USD
    and Fabric alike.
    """

    async def test_the_articulation_is_woken(self):
        connector = _slept_connector()
        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            connector.wake_for_reset()
        self.assertEqual(_encoded_robot_bodies(), _bodies(physx.return_value.wake_up))
        physx.return_value.put_to_sleep.assert_not_called()

    async def test_a_woken_robot_sleeps_again_after_a_while_without_states(self):
        """The wake starts that while anew. Left at its end, the robot would
        not be put to sleep again in the next play."""
        connector = _slept_connector()
        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            connector.wake_for_reset()
            _frames(connector, msc.IDLE_SLEEP_FRAMES)
        self.assertEqual(
            _encoded_robot_bodies(), _bodies(physx.return_value.put_to_sleep)
        )

    async def test_a_wake_that_did_not_happen_is_tried_again_by_the_next_target(
        self,
    ):
        """A wake that issued nothing must not look like one that worked."""
        connector = _slept_connector()
        link_0_enabled = self.stage.GetPrimAtPath(LINK_0_PATH).GetAttribute(
            "physics:rigidBodyEnabled"
        )
        # Targets no longer live: the documented playback-merge case.
        link_0_enabled.Set(False)
        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            connector.wake_for_reset()
        link_0_enabled.Set(True)

        done = await _step_with_a_new_state(connector)

        physx.return_value.wake_up.assert_not_called()
        self.assertEqual(["wake", "wake", "target"], done)

    async def test_waking_does_not_need_a_playing_timeline(self):
        connector = _slept_connector()
        connector.timeline.is_playing.return_value = False
        connector.timeline.is_stopped.return_value = True
        with mock.patch.object(msc, "get_physx_simulation_interface") as physx:
            connector.wake_for_reset()
        self.assertEqual(_encoded_robot_bodies(), _bodies(physx.return_value.wake_up))

    async def test_an_unavailable_sleep_interface_is_not_an_error(self):
        connector = _slept_connector()
        with (
            mock.patch.object(msc, "get_physx_simulation_interface") as physx,
            mock.patch.object(msc.carb, "log_warn"),
        ):
            physx.return_value.wake_up.side_effect = AttributeError("gone")
            connector.wake_for_reset()
            connector.wake_for_reset()
        # The second STOP leaves the interface that is gone alone.
        self.assertEqual(1, physx.return_value.wake_up.call_count)


class TestOnTimelineStop(omni.kit.test.AsyncTestCase):
    """The STOP reaches every stream, and one bad stream must not stop it."""

    async def test_every_stream_is_woken(self):
        first, second = mock.MagicMock(), mock.MagicMock()
        _service_with(first, second).on_timeline_stop()
        first.wake_for_reset.assert_called_once_with()
        second.wake_for_reset.assert_called_once_with()

    async def test_a_failing_stream_does_not_block_the_others(self):
        broken, healthy = mock.MagicMock(), mock.MagicMock()
        broken.wake_for_reset.side_effect = RuntimeError("no physics view")
        _service_with(broken, healthy).on_timeline_stop()
        healthy.wake_for_reset.assert_called_once_with()

    async def test_no_streams_is_not_an_error(self):
        _service_with().on_timeline_stop()


class TestOnFrame(omni.kit.test.AsyncTestCase):
    """The frame reaches every stream, like the physics step."""

    async def test_a_failing_stream_does_not_skip_the_robots_after_it(self):
        broken, healthy = mock.MagicMock(), mock.MagicMock()
        broken.on_frame.side_effect = RuntimeError("no physics view")

        with mock.patch.object(msc.carb, "log_error"):
            _service_with(broken, healthy).on_frame(mock.MagicMock())

        healthy.on_frame.assert_called_once_with()
        healthy.maybe_sleep_when_idle.assert_called_once_with()

    async def test_a_failure_that_repeats_every_frame_is_logged_once(self):
        broken = mock.MagicMock()
        broken.on_frame.side_effect = RuntimeError("no physics view")
        service = _service_with(broken)

        with mock.patch.object(msc.carb, "log_error") as log_error:
            service.on_frame(mock.MagicMock())
            service.on_frame(mock.MagicMock())

        log_error.assert_called_once()


class TestOnPrePhysicsStep(omni.kit.test.AsyncTestCase):
    def _step_of(self, stream: mock.MagicMock) -> PlaybackStep:
        """The step *stream* was last advanced by."""
        return stream.advance_playback.call_args.args[0]

    async def test_every_playback_moves_on_before_any_target_is_written(self):
        """One robot's failing target write must not hold back another
        robot's controller, and must not skip the robots after it."""
        streams = mock.MagicMock()
        broken, healthy = streams.broken, streams.healthy
        broken.apply_step_targets.side_effect = RuntimeError("no physics view")

        with mock.patch.object(msc.carb, "log_error"):
            _service_with(broken, healthy).on_pre_physics_step(PHYSICS_STEP_S)

        step_calls = [
            name
            for name, _, _ in streams.mock_calls
            if name.endswith(("advance_playback", "apply_step_targets"))
        ]
        self.assertEqual(
            [
                "broken.advance_playback",
                "healthy.advance_playback",
                "broken.apply_step_targets",
                "healthy.apply_step_targets",
            ],
            step_calls,
        )

    async def test_a_playback_moves_on_by_the_length_of_the_step(self):
        stream = mock.MagicMock()

        _service_with(stream).on_pre_physics_step(PHYSICS_STEP_S)

        self.assertEqual(PHYSICS_STEP_S, self._step_of(stream).length_s)

    async def test_a_failing_playback_does_not_skip_the_robots_after_it(self):
        broken, healthy = mock.MagicMock(), mock.MagicMock()
        broken.advance_playback.side_effect = RuntimeError("bad command")

        with mock.patch.object(msc.carb, "log_error"):
            _service_with(broken, healthy).on_pre_physics_step(PHYSICS_STEP_S)

        healthy.advance_playback.assert_called_once()
        healthy.apply_step_targets.assert_called_once_with()

    async def test_a_failure_that_repeats_every_step_is_logged_once(self):
        broken = mock.MagicMock()
        broken.apply_step_targets.side_effect = RuntimeError("no physics view")
        service = _service_with(broken)

        with mock.patch.object(msc.carb, "log_error") as log_error:
            service.on_pre_physics_step(PHYSICS_STEP_S)
            service.on_pre_physics_step(PHYSICS_STEP_S)

        log_error.assert_called_once()

    async def test_every_stream_gets_the_time_it_is_advanced_at(self):
        """A stream may wait for its commands. The ones after it would play
        their states by a clock that is that much behind."""
        clock = FakeClock()
        first, second = mock.MagicMock(), mock.MagicMock()
        # The first stream waits a quarter of a second for its commands.
        first.advance_playback.side_effect = lambda _step: clock.advance(0.25)

        _service_with(first, second, clock=clock).on_pre_physics_step(PHYSICS_STEP_S)

        waited_s = self._step_of(second).now_s - self._step_of(first).now_s
        self.assertAlmostEqual(0.25, waited_s)

    async def test_a_step_gives_its_streams_time_to_wait(self):
        stream = mock.MagicMock()

        _service_with(stream).on_pre_physics_step(PHYSICS_STEP_S)

        step = self._step_of(stream)
        self.assertAlmostEqual(
            MAX_WAIT_FOR_COMMAND_S, step.wait_limits.time_left_s(step.now_s)
        )

    async def test_what_one_stream_waited_is_gone_for_the_streams_after_it(self):
        """They all wait on Kit's thread, so an allowance for each would
        never run out."""
        first, second = mock.MagicMock(), mock.MagicMock()
        waited_s = MAX_WAIT_ALLOWANCE_S - 0.1
        first.advance_playback.side_effect = lambda step: step.wait_limits.spend(
            waited_s
        )

        _service_with(first, second).on_pre_physics_step(PHYSICS_STEP_S)

        step = self._step_of(second)
        self.assertAlmostEqual(0.1, step.wait_limits.time_left_s(step.now_s))

    async def test_what_one_step_waited_is_gone_for_the_steps_after_it(self):
        stream = mock.MagicMock()
        service = _service_with(stream)
        service.on_pre_physics_step(PHYSICS_STEP_S)
        self._step_of(stream).wait_limits.spend(MAX_WAIT_ALLOWANCE_S)

        # In the same frame, which earns nothing back.
        service.on_pre_physics_step(PHYSICS_STEP_S)

        step = self._step_of(stream)
        self.assertAlmostEqual(0.0, step.wait_limits.time_left_s(step.now_s))

    async def test_steps_of_one_frame_carry_the_same_frame_number(self):
        stream = mock.MagicMock()
        service = _service_with(stream)

        service.on_pre_physics_step(PHYSICS_STEP_S)
        first = self._step_of(stream).frame
        service.on_pre_physics_step(PHYSICS_STEP_S)

        self.assertEqual(first, self._step_of(stream).frame)

    async def test_a_new_frame_carries_a_new_frame_number(self):
        stream = mock.MagicMock()
        service = _service_with(stream)

        service.on_pre_physics_step(PHYSICS_STEP_S)
        first = self._step_of(stream).frame
        service.on_frame(mock.MagicMock())
        service.on_pre_physics_step(PHYSICS_STEP_S)

        self.assertNotEqual(first, self._step_of(stream).frame)


class TestInvalidatedPhysicsView(omni.kit.test.AsyncTestCase):
    """A stage edit can invalidate the tensor simulation view mid-play. Until
    the next Play every target write and readback raises, so both are skipped."""

    def _simulation_view(self, is_valid: bool) -> mock.MagicMock:
        simulation_view = mock.MagicMock()
        simulation_view.is_valid = is_valid
        start_patch(
            self,
            mock.patch.object(
                msc, "get_physics_simulation_view", return_value=simulation_view
            ),
        )
        return simulation_view

    def _connector_with_view(self, is_valid: bool) -> MotionStreamConnector:
        self._simulation_view(is_valid)
        return _bare_connector()

    async def test_targets_are_dropped_while_the_view_is_invalid(self):
        connector = self._connector_with_view(is_valid=False)

        with mock.patch.object(msc.carb, "log_error") as log_error:
            connector.apply_joints([0.1] * 6)
            connector.apply_joints([0.2] * 6)

        self.assertEqual(0, connector.motion_group.articulation.apply_action.call_count)
        self.assertEqual(1, log_error.call_count)

    async def test_targets_are_applied_with_a_valid_view(self):
        connector = self._connector_with_view(is_valid=True)

        connector.apply_joints([0.1] * 6)

        self.assertEqual(1, connector.motion_group.articulation.apply_action.call_count)

    async def test_reply_echoes_command_while_the_view_is_invalid(self):
        simulation_view = self._simulation_view(is_valid=True)
        connector = await _open_external_connector(self)
        await _placed(connector)
        _read_back(connector, [0.5] * 6, [0.1] * 6)
        simulation_view.is_valid = False

        with mock.patch.object(msc.carb, "log_error"):
            connector.on_frame()
        await _receive(connector, [1.0] * 6)

        assert_close(self, ([1.0] * 6, [0.0] * 6), connector.stream.replies[-1])
