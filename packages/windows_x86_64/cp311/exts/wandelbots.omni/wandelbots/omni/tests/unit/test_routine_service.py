"""Every way a request to the routines service fails comes back as one error."""

from __future__ import annotations

from contextlib import asynccontextmanager
from types import SimpleNamespace
from unittest.mock import patch

import aiohttp
import omni.kit.test
from wandelbots_api_client.v2.exceptions import ApiException

import wandelbots.omni.ui.tool.command_routine_planner.routine_service as service_module
from wandelbots.omni.ui.tool.command_routine_planner.routine_service import (
    RoutineServiceError,
    RUN_STATE_PAUSED,
    FINAL_RUN_STATES,
    get_run,
    plan_routine,
    routines_api_available,
    run_failure,
    run_state,
    start_run,
    stop_run,
)


class _FailingApi:
    """Answers every request by raising *error*."""

    def __init__(self, error: Exception) -> None:
        self._error = error

    async def get_command_routine_run(self, **_kwargs):
        raise self._error

    async def start_command_routine_run(self, **_kwargs):
        raise self._error


class _RecordingApi:
    """Records the keyword arguments of every call and answers with them."""

    def __init__(self) -> None:
        self.calls: dict = {}

    async def plan_command_routine(self, **kwargs):
        self.calls["plan"] = kwargs
        return "plan"

    async def start_command_routine_run(self, **kwargs):
        self.calls["start"] = kwargs
        return "started"

    async def get_command_routine_run(self, **kwargs):
        self.calls["get"] = kwargs
        return "run"

    async def stop_command_routine_run(self, **kwargs):
        self.calls["stop"] = kwargs
        return "stopped"


class _Plan:
    """Stands in for a plan response, which carries no controller."""

    def to_dict(self) -> dict:
        return {
            "command_routine": "routine-1",
            "motion_group": {"type": "id", "id": "0@ur"},
            "commands": [],
        }


class TestRoutineServiceRuns(omni.kit.test.AsyncTestCase):
    async def _call_with(self, api: _RecordingApi, request):
        @asynccontextmanager
        async def client(_api_config):
            yield object()

        with (
            patch.object(service_module, "get_api_client_from_config", client),
            patch.object(
                service_module.wb_v2, "CommandRoutinesApi", lambda _client: api
            ),
        ):
            return await request()

    async def test_a_run_is_started_on_its_controller(self):
        api = _RecordingApi()

        await self._call_with(api, lambda: start_run(object(), "cell", "ur", _Plan()))

        call = api.calls["start"]
        self.assertEqual("ur", call["controller"])
        start = call["start_command_routine_run_request"]
        self.assertEqual("0@ur", start.motion_group.id)
        self.assertFalse(hasattr(start, "controller"))

    async def test_a_run_is_read_and_stopped_on_its_controller(self):
        api = _RecordingApi()

        await self._call_with(api, lambda: get_run(object(), "cell", "ur", "run-1"))
        await self._call_with(api, lambda: stop_run(object(), "cell", "ur", "run-1"))

        expected = {"cell": "cell", "controller": "ur", "run": "run-1"}
        self.assertEqual(expected, api.calls["get"])
        self.assertEqual(expected, api.calls["stop"])

    async def test_a_routine_is_planned_for_its_controller(self):
        api = _RecordingApi()
        routine = {"id": "routine-1", "commands": []}

        with patch.object(
            service_module.wb_v2_models,
            "PlanCommandRoutineRequest",
            lambda **fields: fields,
        ):
            await self._call_with(
                api, lambda: plan_routine(object(), "cell", routine, "ur")
            )

        call = api.calls["plan"]
        self.assertEqual("cell", call["cell"])
        self.assertEqual(
            {"command_routine": routine, "controller": "ur"},
            call["plan_command_routine_request"],
        )

    async def test_a_failed_run_names_its_command(self):
        run = SimpleNamespace(
            error=SimpleNamespace(message="Collision ahead", command_index=4)
        )

        failure = run_failure(run)

        self.assertEqual("Collision ahead", str(failure))
        self.assertEqual(4, failure.command_index)
        self.assertFalse(failure.retryable)

    async def test_a_failed_run_without_an_error_says_it_failed(self):
        failure = run_failure(SimpleNamespace(error=None))

        self.assertEqual("The run failed.", str(failure))
        self.assertIsNone(failure.command_index)

    async def test_the_run_state_is_the_enum_value(self):
        self.assertEqual(
            "RUNNING",
            run_state(SimpleNamespace(state=SimpleNamespace(value="RUNNING"))),
        )
        self.assertEqual("PAUSED", run_state(SimpleNamespace(state="PAUSED")))
        self.assertEqual("", run_state(object()))

    async def test_a_paused_run_is_not_final(self):
        self.assertNotIn(RUN_STATE_PAUSED, FINAL_RUN_STATES)

    async def test_the_installed_client_has_the_routines_api(self):
        self.assertTrue(routines_api_available())


class TestRoutineServiceFailures(omni.kit.test.AsyncTestCase):
    async def _poll_failing_with(
        self, error: Exception, request=None
    ) -> RoutineServiceError:
        @asynccontextmanager
        async def client(_api_config):
            yield object()

        request = request or (lambda: get_run(object(), "cell", "controller", "run-1"))
        with (
            patch.object(service_module, "get_api_client_from_config", client),
            patch.object(
                service_module.wb_v2,
                "CommandRoutinesApi",
                lambda _client: _FailingApi(error),
            ),
        ):
            with self.assertRaises(RoutineServiceError) as caught:
                await request()
        return caught.exception

    async def _start_failing_with(self, error: Exception) -> RoutineServiceError:
        return await self._poll_failing_with(
            error, lambda: start_run(object(), "cell", "ur", _Plan())
        )

    async def test_a_lost_connection_may_be_asked_again(self):
        failure = await self._poll_failing_with(aiohttp.ClientConnectionError("reset"))

        self.assertTrue(failure.retryable)

    async def test_no_answer_in_time_may_be_asked_again(self):
        failure = await self._poll_failing_with(TimeoutError())

        self.assertTrue(failure.retryable)

    async def test_a_refusal_names_the_command_and_is_not_asked_again(self):
        failure = await self._poll_failing_with(
            ApiException(
                status=409,
                reason="Conflict",
                body='{"message": "Motion group is busy", "command_index": 2}',
            )
        )

        self.assertFalse(failure.retryable)
        self.assertEqual("Motion group is busy", str(failure))
        self.assertEqual(2, failure.command_index)

    async def test_a_gateway_error_may_be_asked_again(self):
        for status in (502, 503, 504):
            with self.subTest(status=status):
                failure = await self._poll_failing_with(
                    ApiException(status=status, reason="Gateway", body="")
                )

                self.assertTrue(failure.retryable)
                self.assertEqual(status, failure.status)

    async def test_a_socket_error_may_be_asked_again(self):
        failure = await self._poll_failing_with(OSError("network is unreachable"))

        self.assertTrue(failure.retryable)

    async def test_a_refusal_with_an_empty_body_gives_the_status(self):
        failure = await self._poll_failing_with(
            ApiException(status=400, reason="Bad Request", body="")
        )

        self.assertFalse(failure.retryable)
        self.assertEqual("400: Bad Request", str(failure))

    async def test_a_typed_refusal_names_the_command(self):
        data = SimpleNamespace(message="Routine is invalid", command_index=3)

        failure = await self._poll_failing_with(
            ApiException(status=409, reason="Conflict", body="", data=data)
        )

        self.assertEqual("Routine is invalid", str(failure))
        self.assertEqual(3, failure.command_index)
        self.assertEqual(409, failure.status)

    async def test_a_start_without_an_answer_is_not_asked_again(self):
        # The run may have started; a second start could move the robot twice.
        for error in (
            TimeoutError(),
            aiohttp.ServerDisconnectedError(),
            ApiException(status=504, reason="Gateway Timeout", body=""),
        ):
            with self.subTest(error=type(error).__name__):
                failure = await self._start_failing_with(error)

                self.assertFalse(failure.retryable)

    async def test_a_start_that_never_connected_may_be_asked_again(self):
        connection = SimpleNamespace(host="nova", port=443, ssl=True)
        error = aiohttp.ClientConnectorError(connection, OSError(111, "refused"))

        failure = await self._start_failing_with(error)

        self.assertTrue(failure.retryable)

    async def test_the_status_of_a_refusal_is_kept(self):
        failure = await self._poll_failing_with(
            ApiException(status=404, reason="Not Found", body="")
        )

        self.assertEqual(404, failure.status)

    async def test_a_body_that_is_no_object_gives_the_status(self):
        # An auth proxy may answer with a JSON string instead of NOVA's object.
        failure = await self._poll_failing_with(
            ApiException(status=401, reason="Unauthorized", body='"Unauthorized"')
        )

        self.assertEqual("401: Unauthorized", str(failure))

    async def test_an_answer_the_client_cannot_read_is_one_error_too(self):
        failure = await self._poll_failing_with(ValueError("unknown run state"))

        self.assertFalse(failure.retryable)
        self.assertIn("unknown run state", str(failure))
