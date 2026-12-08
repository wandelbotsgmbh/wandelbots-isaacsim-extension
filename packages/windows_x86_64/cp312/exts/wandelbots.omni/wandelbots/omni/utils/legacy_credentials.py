"""Moves the sign-in tokens of releases up to 2.80 into nova-sim-sdk's store.

Those releases kept each provider's tokens as JSON in Kit's persistent
settings. Delete this module once nobody upgrades from 2.80 or older.
"""

import json
import os
import time
from typing import Any, Optional

import carb

from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.session import Session

LEGACY_CREDENTIALS_SETTING = "/persistent/wandelbots/credentials"
# Beside the credential file. Kit saves the cleared settings only on a clean
# exit; after a crash this keeps a token the user signed out of from coming back.
MOVED_MARKER = "legacy-credentials-moved"
# The providers already moved, one per line, while the marker is not written
# yet; a provider the user signed out of since then must not be moved again.
MOVED_PROVIDERS_FILE = "legacy-credentials-moved-providers"


def legacy_settings_key(auth_config_id: str) -> str:
    sanitized_name = auth_config_id.replace(".", "_").replace(":", "_")
    return f"{LEGACY_CREDENTIALS_SETTING}/{sanitized_name}/data"


def move_legacy_credentials(session: Session, settings: Any) -> list[str]:
    """Move the tokens in Kit's *settings* into the session's store, once,
    and clear every token left in the settings.

    The marker gates only the move. Tokens of a provider the session does not
    know (renamed or dropped) cannot be moved and are cleared anyway, so no
    token stays in Kit's settings for good. While authentication.toml is
    missing or reported a problem, nothing else is cleared and no marker is
    written, so a start with a good file moves the rest. A
    provider whose tokens cannot be stored is skipped with a warning and keeps
    its setting for the next start; every other provider moves only once.
    Nothing here stops the extension from loading. Returns the providers moved.
    """
    marker = os.path.join(session.data_folder, MOVED_MARKER)
    moved: list[str] = []
    kept: set[str] = set()
    if not os.path.exists(marker):
        moved, kept = _move_providers(session, settings)
        if not kept and session.providers_complete:
            _write_file(marker, "moved\n")
    if not session.providers_complete:
        # The providers the TOML would add are unknown now; their tokens stay
        # for a start that has the file.
        return moved
    for key in _stored_keys(settings):
        if key not in kept:
            carb.log_info(f"Clearing the stored tokens in {key}")
            settings.set(key, "")
    return moved


def _move_providers(session: Session, settings: Any) -> tuple[list[str], set[str]]:
    """Move the tokens of every provider not moved at an earlier start.
    Returns the providers moved and the setting keys kept for the next start."""
    done_path = os.path.join(session.data_folder, MOVED_PROVIDERS_FILE)
    done = _read_lines(done_path)
    moved: list[str] = []
    kept: set[str] = set()
    for entry in session.provider_entries():
        identifier = entry.identifier
        if identifier in done:
            continue
        try:
            if _move_provider(session, identifier, settings):
                moved.append(identifier)
        except NovaSdkError as error:
            # The setting stays, so the next start tries again.
            carb.log_warn(f"Could not move the tokens of {identifier}: {error}")
            kept.add(legacy_settings_key(identifier))
            continue
        done.add(identifier)
    _write_file(done_path, "".join(f"{identifier}\n" for identifier in sorted(done)))
    return moved, kept


def _read_lines(path: str) -> set[str]:
    try:
        with open(path, encoding="utf-8") as file:
            return {line.strip() for line in file if line.strip()}
    except OSError:
        return set()


def _stored_keys(settings: Any) -> list[str]:
    """The setting keys under LEGACY_CREDENTIALS_SETTING that still hold a
    value, for every provider, configured or not."""
    stored = settings.get(LEGACY_CREDENTIALS_SETTING)
    if not isinstance(stored, dict):
        return []
    return [
        f"{LEGACY_CREDENTIALS_SETTING}/{name}/data"
        for name, entry in stored.items()
        if isinstance(entry, dict) and entry.get("data")
    ]


def _move_provider(session: Session, auth_config_id: str, settings: Any) -> bool:
    key = legacy_settings_key(auth_config_id)
    stored = settings.get(key)
    if not stored:
        return False
    tokens = _parse_tokens(auth_config_id, stored)
    if tokens is None:
        settings.set(key, "")
        return False
    access_token, expires_in, refresh_token = tokens
    if session.has_tokens(auth_config_id):
        if not _is_half_moved(session, auth_config_id, access_token):
            # A sign-in since then is newer than what the settings hold.
            settings.set(key, "")
            return False
        # An earlier start stored the access token, then failed on the
        # refresh token; store only that.
        access_token = None
    session.store_tokens(auth_config_id, access_token, expires_in, refresh_token)
    settings.set(key, "")
    return True


def _is_half_moved(
    session: Session, auth_config_id: str, access_token: Optional[str]
) -> bool:
    credentials = session.credentials
    return (
        access_token is not None
        and credentials.token(auth_config_id) == access_token
        and not credentials.refresh_token(auth_config_id)
    )


def _parse_tokens(
    auth_config_id: str, stored: Any
) -> Optional[tuple[Optional[str], Optional[int], Optional[str]]]:
    """Access token, seconds until it expires and refresh token, or None for
    an entry that holds none it could use."""
    try:
        data = json.loads(stored)
    except (json.JSONDecodeError, TypeError):
        carb.log_warn(f"Dropping unreadable stored tokens of {auth_config_id}")
        return None
    if not isinstance(data, dict):
        carb.log_warn(f"Dropping stored tokens of {auth_config_id}: no JSON object")
        return None
    access_token = data.get("access_token")
    refresh_token = data.get("refresh_token")
    if not isinstance(access_token, str):
        access_token = None
    if not isinstance(refresh_token, str):
        refresh_token = None
    if access_token is None and refresh_token is None:
        return None
    return (
        access_token,
        _seconds_left(auth_config_id, data.get("expires_at")),
        refresh_token,
    )


def _seconds_left(auth_config_id: str, expires_at: Any) -> Optional[int]:
    # The settings hold an absolute expiry; the SDK takes seconds from now. An
    # expired or unreadable one is kept as expired, so a refresh renews it.
    if expires_at is None:
        return None
    try:
        return max(0, int(float(expires_at) - time.time()))
    except (TypeError, ValueError, OverflowError):
        carb.log_warn(f"Unreadable expiry of the stored token of {auth_config_id}")
        return 0


def _write_file(path: str, text: str) -> None:
    try:
        with open(path, "w", encoding="utf-8") as file:
            file.write(text)
    except OSError as error:
        carb.log_warn(f"Could not write {path}: {error}")
