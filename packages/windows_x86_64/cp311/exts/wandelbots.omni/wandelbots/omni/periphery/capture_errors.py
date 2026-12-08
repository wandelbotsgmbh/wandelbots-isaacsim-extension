"""Capture failures with a code a client can branch on.

Every capture endpoint answers a failure as {"code": ..., "detail": ...}, so a
camera app can tell "try again" from "fix the request" without reading the
message.
"""

import functools
from collections.abc import Awaitable, Callable
from typing import Literal, ParamSpec, TypeVar

from pydantic import BaseModel, Field

from wandelbots.omni.periphery.camera_capture_service import (
    CaptureBusyError,
    CaptureTimeoutError,
    NoCameraAtPathError,
    NoLabeledObjectsError,
)

#: Largest width or height a capture accepts. A 20000 x 20000 normals capture
#: would take several GB of memory in the renderer and in the answer.
MAX_IMAGE_SIDE_PX = 8192

CaptureErrorCode = Literal[
    "camera_not_found",
    "invalid_request",
    "invalid_resolution",
    "no_labeled_objects",
    "capture_busy",
    "capture_timeout",
    "capture_failed",
]

CAPTURE_ERROR_CODES_DESCRIPTION = (
    "Stable error code. camera_not_found (404): no camera prim at the path, or "
    "no active viewport to take one from. invalid_request (422): a query "
    "value the endpoint does not accept, such as an unknown output. "
    f"invalid_resolution (422): width or height below 1 or above {MAX_IMAGE_SIDE_PX}. "
    "no_labeled_objects (422): the capture needs semantic labels "
    "and none is in view. capture_busy (503): another capture held the renderer "
    "for the whole timeout; retry. capture_timeout (503): the renderer "
    "delivered no data in time, usually while it is still starting; retry. "
    "capture_failed (500): anything else, the detail says what."
)


class CaptureErrorBody(BaseModel):
    code: CaptureErrorCode = Field(..., description=CAPTURE_ERROR_CODES_DESCRIPTION)
    detail: str = Field(..., description="What went wrong, for a person to read")


class CaptureFailure(Exception):
    """Answered by the omniservice as a CaptureErrorBody with status_code."""

    def __init__(self, status_code: int, code: CaptureErrorCode, detail: str):
        super().__init__(detail)
        self.status_code = status_code
        self.code = code
        self.detail = detail


def capture_failure(error: Exception, action: str) -> CaptureFailure:
    """The failure to answer for an error raised while capturing.

    action names what was attempted, e.g. "Unable to capture normals"; it
    prefixes the detail of anything that has no code of its own.
    """
    if isinstance(error, CaptureFailure):
        return error
    if isinstance(error, NoCameraAtPathError):
        return CaptureFailure(404, "camera_not_found", str(error))
    if isinstance(error, NoLabeledObjectsError):
        return CaptureFailure(422, "no_labeled_objects", str(error))
    if isinstance(error, CaptureBusyError):
        return CaptureFailure(503, "capture_busy", str(error))
    if isinstance(error, CaptureTimeoutError):
        return CaptureFailure(503, "capture_timeout", str(error))
    return CaptureFailure(500, "capture_failed", f"{action}: {error}")


P = ParamSpec("P")
R = TypeVar("R")


def answers_capture_failures(
    action: str,
) -> Callable[[Callable[P, Awaitable[R]]], Callable[P, Awaitable[R]]]:
    """Lets a capture route raise anything and answer it as a CaptureFailure.

    Goes between the route decorator and the route. FastAPI reads the
    parameters through functools.wraps, so the route keeps its signature.
    """

    def decorate(route: Callable[P, Awaitable[R]]) -> Callable[P, Awaitable[R]]:
        @functools.wraps(route)
        async def answer(*args: P.args, **kwargs: P.kwargs) -> R:
            try:
                return await route(*args, **kwargs)
            except CaptureFailure:
                raise
            except Exception as error:
                raise capture_failure(error, action) from error

        return answer

    return decorate


CAPTURE_ERROR_RESPONSES: dict[int | str, dict] = {
    404: {"model": CaptureErrorBody, "description": "camera_not_found"},
    422: {
        "model": CaptureErrorBody,
        "description": "invalid_request, invalid_resolution or no_labeled_objects",
    },
    500: {"model": CaptureErrorBody, "description": "capture_failed"},
    503: {
        "model": CaptureErrorBody,
        "description": "capture_busy or capture_timeout; retry after Retry-After seconds",
    },
}
