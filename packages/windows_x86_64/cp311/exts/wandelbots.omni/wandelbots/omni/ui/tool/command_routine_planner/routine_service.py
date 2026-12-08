"""NOVA's command routines service: plan a resolved routine, run the plan, follow it.

A run belongs to its controller: starting, reading and stopping a run take the
controller the run was started on, and the run names it in ``controller``.
"""

from __future__ import annotations

import asyncio
import json
from typing import Any, Awaitable, Callable, Optional

import aiohttp
import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config

#: A run in one of these states does not change any more.
FINAL_RUN_STATES = frozenset({"COMPLETED", "FAILED", "STOPPED"})
#: A PAUSED run waits on a ``pause_on_io`` condition and goes on by itself when the
#: condition clears, so it is not final and not stuck.
RUN_STATE_PAUSED = "PAUSED"


#: What a request fails with when NOVA is not reached or does not answer in time.
CONNECTION_ERRORS = (aiohttp.ClientError, asyncio.TimeoutError, OSError)
#: Answers of a gateway in front of NOVA: the service itself may be fine, so the
#: request is worth asking again.
GATEWAY_STATUSES = frozenset({502, 503, 504})
#: NOVA does not know the run, or it is over already.
RUN_GONE_STATUSES = frozenset({404, 409})


class RoutineServiceError(Exception):
    """A refused request or a failed run, with the routine command it is about.

    *retryable*: the request did not reach NOVA or got no answer, so asking again
    may work; a refusal or a failed run is not retryable. A start that may have
    reached NOVA is never retryable, even when no answer came back: the run may have
    started, and asking again could start the robot a second time. *status* is the
    HTTP status NOVA answered with, if it answered.
    """

    def __init__(
        self,
        message: str,
        command_index: Optional[int] = None,
        *,
        retryable: bool = False,
        status: Optional[int] = None,
    ) -> None:
        super().__init__(message)
        self.command_index = command_index
        self.retryable = retryable
        self.status = status


_ROUTINES_API_METHODS = (
    "plan_command_routine",
    "start_command_routine_run",
    "get_command_routine_run",
    "stop_command_routine_run",
)


def routines_api_available() -> bool:
    """Whether the installed client has the command routines endpoints."""
    api = getattr(wb_v2, "CommandRoutinesApi", None)
    return api is not None and all(
        hasattr(api, method) for method in _ROUTINES_API_METHODS
    )


def run_state(run: Any) -> str:
    state = getattr(run, "state", "")
    return str(getattr(state, "value", state))


async def _call(
    api_config: ApiConfiguration,
    request: Callable[[Any], Awaitable[Any]],
    *,
    repeatable: bool = True,
) -> Any:
    """One request to the routines API. Every way it can fail comes back as a
    RoutineServiceError, so a caller never loses a run to an exception it did not
    expect: a refusal, a lost connection or timeout (retryable), or a request or
    answer the client cannot build or read.

    *repeatable* is False for a request that must not run twice. Its failure is then
    retryable only when no connection was made, so the request never left.
    """
    try:
        async with get_api_client_from_config(api_config) as client:
            return await request(wb_v2.CommandRoutinesApi(client))
    except ApiException as exc:
        failure = _failure(exc)
        failure.retryable = failure.retryable and repeatable
        raise failure from exc
    except CONNECTION_ERRORS as exc:
        never_sent = isinstance(exc, aiohttp.ClientConnectorError)
        raise RoutineServiceError(
            f"NOVA could not be reached ({exc or type(exc).__name__}).",
            retryable=repeatable or never_sent,
        ) from exc
    except ValueError as exc:
        # pydantic's ValidationError is a ValueError.
        raise RoutineServiceError(
            f"NOVA's request or answer is invalid: {exc}"
        ) from exc


async def plan_routine(
    api_config: ApiConfiguration, cell: str, routine: Any, controller: str
) -> Any:
    """Plan *routine*, which has to be resolved, for *controller*. Moves nothing."""
    return await _call(
        api_config,
        lambda api: api.plan_command_routine(
            cell=cell,
            plan_command_routine_request=wb_v2_models.PlanCommandRoutineRequest(
                command_routine=routine, controller=controller
            ),
        ),
    )


async def start_run(
    api_config: ApiConfiguration, cell: str, controller: str, plan: Any
) -> Any:
    """Start executing *plan* on *controller* as it was planned; it is not planned
    again. The plan already names the routine's motion group. Returns the run while
    it prepares."""

    def request(api: Any) -> Any:
        start = wb_v2_models.StartCommandRoutineRunRequest.from_dict(plan.to_dict())
        return api.start_command_routine_run(
            cell=cell,
            controller=controller,
            start_command_routine_run_request=start,
        )

    return await _call(api_config, request, repeatable=False)


async def get_run(
    api_config: ApiConfiguration, cell: str, controller: str, run: str
) -> Any:
    return await _call(
        api_config,
        lambda api: api.get_command_routine_run(
            cell=cell, controller=controller, run=run
        ),
    )


async def stop_run(
    api_config: ApiConfiguration, cell: str, controller: str, run: str
) -> Any:
    """Stop the run; the robot stops where it is."""
    return await _call(
        api_config,
        lambda api: api.stop_command_routine_run(
            cell=cell, controller=controller, run=run
        ),
    )


def run_failure(run: Any) -> RoutineServiceError:
    """Why a run ended FAILED, from the failure it carries."""
    error = getattr(run, "error", None)
    return RoutineServiceError(
        getattr(error, "message", None) or "The run failed.",
        getattr(error, "command_index", None),
    )


def _json_object(text: str | None) -> dict:
    try:
        body = json.loads(text or "")
    except (TypeError, ValueError):
        return {}
    # A proxy may answer with a JSON string or list instead of NOVA's object.
    return body if isinstance(body, dict) else {}


def _failure_fields(exc: ApiException) -> tuple[str | None, int | None]:
    """The message and command index of the typed failure, else of the raw body."""
    data = getattr(exc, "data", None)
    message = getattr(data, "message", None)
    if message:
        return message, getattr(data, "command_index", None)
    body = _json_object(exc.body)
    return body.get("message"), body.get("command_index")


def _failure(exc: ApiException) -> RoutineServiceError:
    message, command_index = _failure_fields(exc)
    return RoutineServiceError(
        message or f"{exc.status}: {exc.reason}",
        command_index,
        retryable=exc.status in GATEWAY_STATUSES,
        status=exc.status,
    )
