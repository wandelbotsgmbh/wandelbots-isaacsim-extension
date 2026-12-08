"""Dataset API failures by meaning, so callers do not branch on status codes."""

from __future__ import annotations

from typing import Optional

from wandelbots_api_client.v2.exceptions import ApiException

__all__ = [
    "TeachingApiError",
    "TeachingConflictError",
    "TeachingForbiddenError",
    "TeachingNotSupportedError",
    "TeachingContractError",
    "TeachingValidationError",
    "translate_api_error",
]


class TeachingApiError(Exception):
    """A request to the dataset API failed; *status* and *body* are the raw response."""

    def __init__(
        self,
        message: str,
        *,
        status: Optional[int] = None,
        body: Optional[str] = None,
    ) -> None:
        super().__init__(message)
        self.status = status
        self.body = body


class TeachingConflictError(TeachingApiError):
    """HTTP 409 - the resource already exists."""


class TeachingForbiddenError(TeachingApiError):
    """HTTP 401/403 - the token lacks ``can_read_datasets`` or ``can_write_datasets``."""


class TeachingNotSupportedError(TeachingApiError):
    """HTTP 404 on the collection - the instance is older than NOVA 26.7."""


class TeachingValidationError(TeachingApiError):
    """HTTP 422 - usually an identifier that is not a slug; the body names the field."""


class TeachingContractError(TeachingApiError):
    """The server's response contradicts the API contract."""


#: Failures a user can act on: a translated API error, or a precondition the UI states
#: as a RuntimeError. Anything else is a defect and is not shown as a notification.
EXPECTED_FAILURES = (TeachingApiError, RuntimeError)


def translate_api_error(exc: ApiException, *, action: str) -> TeachingApiError:
    """Map *exc* onto the matching error type, naming *action* in the message."""
    status = getattr(exc, "status", None)
    body = getattr(exc, "body", None)
    message = f"{action} failed ({status}): {body or getattr(exc, 'reason', '')}"

    if status == 404:
        return TeachingNotSupportedError(message, status=status, body=body)
    if status in (401, 403):
        return TeachingForbiddenError(message, status=status, body=body)
    if status == 409:
        return TeachingConflictError(message, status=status, body=body)
    if status == 422:
        return TeachingValidationError(message, status=status, body=body)
    return TeachingApiError(message, status=status, body=body)
