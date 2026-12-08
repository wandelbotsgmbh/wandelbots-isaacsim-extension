from enum import Enum

import nova_sim_sdk


class NovaSdkError(Exception):
    """A nova-sim-sdk call failed. ``str()`` is a message to show the user."""


class TokenProblem(Enum):
    SIGNED_OUT = "not signed in"
    REFRESH_REFUSED = "the sign-in expired, please sign in again"
    PROVIDER_UNREACHABLE = "the sign-in provider is not reachable"
    TOKEN_REFUSED = "the token was refused"


class TokenUnavailable(NovaSdkError):
    """No usable token. ``problem`` tells whether to sign in again or retry."""

    def __init__(self, auth_config_id: str, problem: TokenProblem, detail: str = ""):
        self.auth_config_id = auth_config_id
        self.problem = problem
        message = f"{auth_config_id}: {problem.value}"
        super().__init__(f"{message} ({detail})" if detail else message)


def describe(error: nova_sim_sdk.NovaError) -> str:
    """A message for the user that says what kind of failure it was."""
    if isinstance(error, nova_sim_sdk.NovaError.Auth):
        return f"refused: {error}"
    if isinstance(
        error, (nova_sim_sdk.NovaError.Transport, nova_sim_sdk.NovaError.Timeout)
    ):
        return f"not reachable: {error}"
    if isinstance(error, nova_sim_sdk.NovaError.Storage):
        return f"cannot use the file: {error}"
    return str(error)


def token_problem(error: nova_sim_sdk.NovaError) -> TokenProblem:
    """What a failed token refresh means for the user. A refused refresh has
    removed the tokens; anything else keeps them for a retry."""
    if isinstance(error, nova_sim_sdk.NovaError.Auth):
        return TokenProblem.REFRESH_REFUSED
    return TokenProblem.PROVIDER_UNREACHABLE
