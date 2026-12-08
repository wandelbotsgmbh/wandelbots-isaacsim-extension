"""Unit tests for sign-in, tokens and providers, which nova-sim-sdk keeps.

Every test works on a temporary data folder; none reads the user's settings
or credentials.
"""

import ast
import base64
import json
import os
import pathlib
import time
from unittest.mock import Mock, patch

import nova_sim_sdk
import omni.kit.test

from wandelbots.omni.datatypes import Auth0Credentials
from wandelbots.omni.environment import config_file_path
from wandelbots.omni.nova_sdk import DEFAULT_PROVIDER_ID
from wandelbots.omni.nova_sdk.errors import NovaSdkError, TokenProblem, TokenUnavailable
from wandelbots.omni.nova_sdk.hosts import is_safe_verification_url
from wandelbots.omni.nova_sdk.session import PROVIDERS_FILE
from wandelbots.omni.utils.legacy_credentials import (
    MOVED_MARKER,
    legacy_settings_key,
    move_legacy_credentials,
)

from .sdk_session_doubles import AUTH0_ID, ENTRA_ID, SlowServer, TemporarySession

SHIPPED_TOML = """
[[wandelbots.environments]]
provider = "auth0"
name = "NOVA (Production)"
id = "auth0-production"
domain = "auth.portal.wandelbots.io"
client_id = "client"
audience = "nova-api"

[[wandelbots.environments]]
provider = "entra"
name = "Nova Cloud (Production)"
id = "entra-production"
domain = "novacloud.wb.wandelbots.io/api"
tenant_id = "tenant"
client_id = "client"
scope = "openid profile email offline_access api/.default"

[[wandelbots.environments]]
provider = "entra"
name = "No tenant"
id = "entra-broken"
domain = "novacloud.example.wandelbots.io/api"
client_id = "client"
"""


class _Settings:
    """Kit's persistent settings, as far as the token move reads them."""

    def __init__(self, values: dict):
        self.values = dict(values)

    def get(self, key):
        if key in self.values:
            return self.values[key]
        # Kit returns a dictionary for a key with keys below it.
        prefix = key.rstrip("/") + "/"
        nested: dict = {}
        for path, value in self.values.items():
            if path.startswith(prefix):
                *parents, leaf = path[len(prefix) :].split("/")
                level = nested
                for parent in parents:
                    level = level.setdefault(parent, {})
                level[leaf] = value
        return nested or None

    def set(self, key, value):
        self.values[key] = value


def _jwt(claims: dict) -> str:
    def encode(part: dict) -> str:
        return base64.urlsafe_b64encode(json.dumps(part).encode()).decode().rstrip("=")

    return f"{encode({'alg': 'none'})}.{encode(claims)}.signature"


def _legacy(auth_config_id: str, data) -> dict:
    stored = data if isinstance(data, str) else json.dumps(data)
    return {legacy_settings_key(auth_config_id): stored}


class TestProvidersFromToml(omni.kit.test.AsyncTestCase):
    async def test_shipped_format_loads_and_names_the_skipped_entry(self):
        with TemporarySession(providers_toml=SHIPPED_TOML) as temporary:
            entries = temporary.session.provider_entries()
            notices = list(temporary.session.notices)
            toml_path = temporary.path("authentication.toml")

        self.assertEqual(
            [(entry.identifier, entry.name) for entry in entries],
            [
                ("auth0-production", "NOVA (Production)"),
                ("entra-production", "Nova Cloud (Production)"),
            ],
        )
        self.assertEqual(len(notices), 1)
        self.assertIn(toml_path, notices[0])
        self.assertIn("entra-broken", notices[0])

    async def test_the_extension_ships_its_providers_file(self):
        # The file is not in git: the build copies public/authentication.toml to
        # config/. Without it the sign-in offers only the default provider.
        self.assertIsNotNone(
            config_file_path(PROVIDERS_FILE),
            "config/authentication.toml is missing; copy public/authentication.toml",
        )

    async def test_the_shipped_file_loads_without_a_notice(self):
        shipped = config_file_path(PROVIDERS_FILE)
        self.assertIsNotNone(shipped)
        with open(shipped, encoding="utf-8") as file:
            shipped_toml = file.read()

        with TemporarySession(providers_toml=shipped_toml) as temporary:
            identifiers = [
                entry.identifier for entry in temporary.session.provider_entries()
            ]
            notices = list(temporary.session.notices)

        self.assertEqual(notices, [])
        self.assertIn("auth0-production", identifiers)
        self.assertIn("entra-production", identifiers)

    async def test_unreadable_file_names_the_file_and_falls_back(self):
        with TemporarySession(providers_toml="[[wandelbots.environments") as temporary:
            notices = list(temporary.session.notices)
            identifiers = [
                entry.identifier for entry in temporary.session.provider_entries()
            ]
            toml_path = temporary.path("authentication.toml")

        self.assertIn(toml_path, notices[0])
        self.assertIn("TOML", notices[0])
        self.assertEqual(identifiers, [DEFAULT_PROVIDER_ID])

    async def test_no_file_falls_back_to_the_default_provider(self):
        with TemporarySession(providers_toml=None) as temporary:
            entries = temporary.session.provider_entries()

        self.assertEqual([entry.identifier for entry in entries], ["default"])
        self.assertEqual(entries[0].name, "NOVA (Default)")

    async def test_no_file_says_so(self):
        with TemporarySession(providers_toml=None) as temporary:
            notices = list(temporary.session.notices)

        self.assertEqual(len(notices), 1)
        self.assertIn(PROVIDERS_FILE, notices[0])

    async def test_default_provider_keeps_the_identifier_of_stored_tokens(self):
        with TemporarySession(providers_toml=None) as temporary:
            temporary.sign_in("default", token="default-token")
            token = temporary.session.auth_token("default")

        self.assertEqual(DEFAULT_PROVIDER_ID, "default")
        self.assertEqual(Auth0Credentials(access_token="x").id, "default")
        self.assertEqual(token, "default-token")


class TestLegacyCredentials(omni.kit.test.AsyncTestCase):
    async def test_signed_in_user_stays_signed_in(self):
        expires_at = time.time() + 1800
        settings = _Settings(
            _legacy(
                AUTH0_ID,
                {
                    "access_token": "old-access",
                    "refresh_token": "old-refresh",
                    "expires_at": expires_at,
                },
            )
        )
        with TemporarySession() as temporary:
            moved = move_legacy_credentials(temporary.session, settings)
            token = temporary.session.auth_token(AUTH0_ID)
            credentials = temporary.session.credentials
            refresh_token = credentials.refresh_token(AUTH0_ID)
            expiration = credentials.token_expiration(AUTH0_ID)

        self.assertEqual(moved, [AUTH0_ID])
        self.assertEqual(token, "old-access")
        self.assertEqual(refresh_token, "old-refresh")
        self.assertAlmostEqual(expiration, expires_at, delta=5)
        self.assertEqual(settings.get(legacy_settings_key(AUTH0_ID)), "")

    async def test_bad_entries_are_skipped_and_the_rest_moves(self):
        settings = _Settings(
            {
                **_legacy(AUTH0_ID, ["not", "an", "object"]),
                **_legacy(ENTRA_ID, {"access_token": "entra", "expires_at": "soon"}),
            }
        )
        with TemporarySession() as temporary:
            moved = move_legacy_credentials(temporary.session, settings)
            entra_token = temporary.session.credentials.token(ENTRA_ID)
            expired = temporary.session.credentials.is_token_expired(ENTRA_ID, 0.0)

        self.assertEqual(moved, [ENTRA_ID])
        self.assertEqual(entra_token, "entra")
        self.assertTrue(expired)

    async def test_a_storage_error_keeps_the_entry_for_the_next_start(self):
        settings = _Settings(_legacy(AUTH0_ID, {"access_token": "old"}))
        with TemporarySession() as temporary:
            with patch.object(
                temporary.session, "store_tokens", side_effect=NovaSdkError("disk full")
            ):
                moved = move_legacy_credentials(temporary.session, settings)
            marker_written = os.path.exists(temporary.path(MOVED_MARKER))

        self.assertEqual(moved, [])
        self.assertFalse(marker_written)
        self.assertNotEqual(settings.get(legacy_settings_key(AUTH0_ID)), "")

    async def test_marker_keeps_a_signed_out_token_from_coming_back(self):
        old = _legacy(AUTH0_ID, {"access_token": "old"})
        with TemporarySession() as temporary:
            move_legacy_credentials(temporary.session, _Settings(old))
            temporary.session.sign_out(AUTH0_ID)
            # Kit crashed before it saved the cleared settings.
            moved_again = move_legacy_credentials(temporary.session, _Settings(old))
            token = temporary.session.credentials.token(AUTH0_ID)

        self.assertEqual(moved_again, [])
        self.assertIsNone(token)

    async def test_a_failed_provider_keeps_a_signed_out_one_from_coming_back(self):
        old = {
            **_legacy(AUTH0_ID, {"access_token": "old"}),
            **_legacy(ENTRA_ID, {"access_token": "entra"}),
        }
        with TemporarySession() as temporary:
            store_tokens = temporary.session.store_tokens

            def fail_for_entra(auth_config_id, *tokens):
                if auth_config_id == ENTRA_ID:
                    raise NovaSdkError("disk full")
                store_tokens(auth_config_id, *tokens)

            with patch.object(
                temporary.session, "store_tokens", side_effect=fail_for_entra
            ):
                moved = move_legacy_credentials(temporary.session, _Settings(old))
            temporary.session.sign_out(AUTH0_ID)
            # Kit crashed before it saved the cleared settings.
            moved_again = move_legacy_credentials(temporary.session, _Settings(old))
            token = temporary.session.credentials.token(AUTH0_ID)

        self.assertEqual(moved, [AUTH0_ID])
        self.assertEqual(moved_again, [ENTRA_ID])
        self.assertIsNone(token)

    async def test_tokens_of_an_unknown_provider_are_cleared(self):
        # A provider renamed or dropped from the TOML since the old release.
        settings = _Settings(_legacy("auth0-staging", {"access_token": "stale"}))
        with TemporarySession() as temporary:
            moved = move_legacy_credentials(temporary.session, settings)

        self.assertEqual(moved, [])
        self.assertEqual(settings.get(legacy_settings_key("auth0-staging")), "")

    async def test_tokens_stay_while_the_providers_file_is_missing(self):
        settings = _Settings(_legacy(AUTH0_ID, {"access_token": "old"}))
        with TemporarySession(providers_toml=None) as temporary:
            moved = move_legacy_credentials(temporary.session, settings)
            marker_written = os.path.exists(temporary.path(MOVED_MARKER))

        self.assertEqual(moved, [])
        self.assertFalse(marker_written)
        self.assertNotEqual(settings.get(legacy_settings_key(AUTH0_ID)), "")

    async def test_tokens_stay_while_the_providers_file_is_unreadable(self):
        settings = _Settings(_legacy(AUTH0_ID, {"access_token": "old"}))
        with TemporarySession(providers_toml="[[wandelbots.environments") as temporary:
            move_legacy_credentials(temporary.session, settings)
            marker_written = os.path.exists(temporary.path(MOVED_MARKER))

        self.assertFalse(marker_written)
        self.assertNotEqual(settings.get(legacy_settings_key(AUTH0_ID)), "")

    async def test_the_marker_still_clears_tokens_left_in_the_settings(self):
        old = _legacy(AUTH0_ID, {"access_token": "old"})
        with TemporarySession() as temporary:
            move_legacy_credentials(temporary.session, _Settings(old))
            temporary.session.sign_out(AUTH0_ID)
            # Kit crashed before it saved the cleared settings.
            settings = _Settings({**old, **_legacy("gone", {"access_token": "x"})})
            moved_again = move_legacy_credentials(temporary.session, settings)
            token = temporary.session.credentials.token(AUTH0_ID)

        self.assertEqual(moved_again, [])
        self.assertIsNone(token)
        self.assertEqual(settings.get(legacy_settings_key(AUTH0_ID)), "")
        self.assertEqual(settings.get(legacy_settings_key("gone")), "")

    async def test_tokens_already_in_the_sdk_store_win(self):
        settings = _Settings(_legacy(AUTH0_ID, {"access_token": "old"}))
        with TemporarySession() as temporary:
            temporary.sign_in(AUTH0_ID, token="new")
            moved = move_legacy_credentials(temporary.session, settings)
            token = temporary.session.credentials.token(AUTH0_ID)

        self.assertEqual(moved, [])
        self.assertEqual(token, "new")

    async def test_a_half_finished_move_keeps_the_refresh_token(self):
        settings = _Settings(
            _legacy(AUTH0_ID, {"access_token": "old", "refresh_token": "old-refresh"})
        )
        with TemporarySession() as temporary:
            # The start before stored the access token, then failed.
            temporary.sign_in(AUTH0_ID, token="old")
            moved = move_legacy_credentials(temporary.session, settings)
            credentials = temporary.session.credentials
            token = credentials.token(AUTH0_ID)
            refresh_token = credentials.refresh_token(AUTH0_ID)

        self.assertEqual(moved, [AUTH0_ID])
        self.assertEqual(token, "old")
        self.assertEqual(refresh_token, "old-refresh")
        self.assertEqual(settings.get(legacy_settings_key(AUTH0_ID)), "")

    async def test_importing_the_extension_moves_nothing(self):
        # The move reads Kit's real settings, so it runs from startup only.
        package = pathlib.Path(__file__).resolve().parents[2]
        for path in package.rglob("*.py"):
            if "tests" in path.parts:
                continue
            tree = ast.parse(path.read_text(encoding="utf-8"))
            for node in tree.body:
                if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call):
                    called = ast.unparse(node.value.func)
                    self.assertNotIn(
                        "legacy", called, f"{path} calls {called} on import"
                    )


class TestTokens(omni.kit.test.AsyncTestCase):
    async def test_valid_token_is_returned_without_refresh(self):
        with TemporarySession() as temporary:
            temporary.sign_in(AUTH0_ID)
            token = temporary.session.auth_token(AUTH0_ID)

        self.assertEqual(token, "token-123")

    async def test_a_stored_token_lists_the_instances_again(self):
        with TemporarySession() as temporary:
            # Listed while signed out: the provider's hosts are unknown.
            temporary.session.reload_cloud_instances([])
            listed_before = temporary.session.providers_loaded
            temporary.session.store_access_token(AUTH0_ID, "token")
            listed_after = temporary.session.providers_loaded

        self.assertTrue(listed_before)
        self.assertFalse(listed_after)

    async def test_a_stored_token_drops_the_refresh_token_and_keeps_its_expiry(self):
        expires_at = time.time() + 1800
        with TemporarySession() as temporary:
            credentials = temporary.session.credentials
            credentials.store_refresh_token(AUTH0_ID, "refresh of another user")
            temporary.session.store_access_token(AUTH0_ID, _jwt({"exp": expires_at}))
            refresh_token = credentials.refresh_token(AUTH0_ID)
            expiration = credentials.token_expiration(AUTH0_ID)

        self.assertIsNone(refresh_token)
        self.assertAlmostEqual(expiration, expires_at, delta=5)

    async def test_a_stored_token_reads_as_signed_out_once_it_expired(self):
        with TemporarySession() as temporary:
            temporary.session.store_access_token(
                AUTH0_ID, _jwt({"exp": time.time() - 60})
            )
            signed_in = temporary.session.is_signed_in(AUTH0_ID)

        self.assertFalse(signed_in)

    async def test_signed_out(self):
        with TemporarySession() as temporary:
            with self.assertRaises(TokenUnavailable) as raised:
                temporary.session.auth_token(AUTH0_ID)

        self.assertEqual(raised.exception.problem, TokenProblem.SIGNED_OUT)

    async def test_unreachable_provider_keeps_the_sign_in(self):
        with SlowServer(delay=0.1) as provider:
            toml = f"""
[[wandelbots.environments]]
id = "slow"
domain = "http://{provider.host}"
client_id = "client"
"""
            with TemporarySession(providers_toml=toml) as temporary:
                credentials = temporary.session.credentials
                credentials.store_token("slow", "expired", 0)
                credentials.store_refresh_token("slow", "refresh")
                with self.assertRaises(TokenUnavailable) as raised:
                    temporary.session.auth_token("slow")
                refresh_token = credentials.refresh_token("slow")

        self.assertEqual(raised.exception.problem, TokenProblem.PROVIDER_UNREACHABLE)
        self.assertEqual(refresh_token, "refresh")

    async def test_refused_refresh_asks_for_a_new_sign_in(self):
        refused = nova_sim_sdk.NovaError.Auth(message="refused", status=400)
        with TemporarySession() as temporary:
            sdk = temporary.wrap_sdk(token=Mock(side_effect=refused))
            with self.assertRaises(TokenUnavailable) as raised:
                temporary.session.auth_token(AUTH0_ID, refresh_buffer_seconds=60)

        self.assertEqual(raised.exception.problem, TokenProblem.REFRESH_REFUSED)
        self.assertEqual(sdk.token.call_args.args, (AUTH0_ID, 60))

    async def test_an_unknown_provider_is_signed_out(self):
        with TemporarySession() as temporary:
            with self.assertRaises(TokenUnavailable) as raised:
                temporary.session.auth_token("unknown")

        self.assertEqual(raised.exception.problem, TokenProblem.SIGNED_OUT)

    async def test_sign_in_state_never_waits_on_the_provider(self):
        # An expired token with a refresh token is signed in; finding that out
        # must not ask the (hanging) provider.
        with SlowServer(delay=2.0) as provider:
            toml = f"""
[[wandelbots.environments]]
id = "slow"
domain = "http://{provider.host}"
client_id = "client"
"""
            with TemporarySession(providers_toml=toml) as temporary:
                temporary.session.credentials.store_token("slow", "expired", 0)
                temporary.session.credentials.store_refresh_token("slow", "refresh")
                started = time.monotonic()
                signed_in = temporary.session.is_signed_in("slow")
                took = time.monotonic() - started

        self.assertTrue(signed_in)
        self.assertLess(took, 0.5)

    async def test_expired_token_without_refresh_token_is_signed_out(self):
        with TemporarySession() as temporary:
            temporary.sign_in(AUTH0_ID, token="expired", expires_in=0)
            signed_in = temporary.session.is_signed_in(AUTH0_ID)

        self.assertFalse(signed_in)

    async def test_sign_out_removes_the_tokens(self):
        with TemporarySession() as temporary:
            temporary.sign_in(AUTH0_ID)
            temporary.session.credentials.store_refresh_token(AUTH0_ID, "refresh")
            temporary.session.sign_out(AUTH0_ID)
            signed_in = temporary.session.is_signed_in(AUTH0_ID)

        self.assertFalse(signed_in)


class TestSignIn(omni.kit.test.AsyncTestCase):
    async def test_code_reaches_the_dialog_and_the_token_is_kept(self):
        shown = []

        async def device_flow(auth_config_id, on_code):
            on_code("https://example.wandelbots.io/activate", "ABCD-EFGH", None)
            temporary.sign_in(auth_config_id, token="signed-in")
            return "signed-in"

        with TemporarySession() as temporary:
            temporary.wrap_sdk(sign_in_async=Mock(side_effect=device_flow))
            await temporary.session.sign_in(AUTH0_ID, lambda *code: shown.append(code))
            token = temporary.session.auth_token(AUTH0_ID)

        self.assertEqual(
            shown, [("https://example.wandelbots.io/activate", "ABCD-EFGH", None)]
        )
        self.assertEqual(token, "signed-in")

    async def test_unknown_provider_is_refused(self):
        with TemporarySession() as temporary:
            with self.assertRaises(NovaSdkError):
                await temporary.session.sign_in("unknown", lambda *code: None)

    async def test_only_https_or_this_machine_is_opened(self):
        self.assertTrue(is_safe_verification_url("https://login.example.com/device"))
        self.assertTrue(is_safe_verification_url("http://127.0.0.1:8080/activate"))
        self.assertTrue(is_safe_verification_url("http://localhost/activate"))
        self.assertFalse(is_safe_verification_url("http://login.example.com/device"))
        self.assertFalse(is_safe_verification_url("javascript:alert(1)"))
        self.assertFalse(is_safe_verification_url("file:///etc/passwd"))


class TestAdapterBoundary(omni.kit.test.AsyncTestCase):
    async def test_only_the_adapter_imports_the_sdk(self):
        package = pathlib.Path(__file__).resolve().parents[2]
        importers = sorted(
            str(path.relative_to(package))
            for path in package.rglob("*.py")
            if "tests" not in path.parts
            and "nova_sdk" not in path.parts
            and "nova_sim_sdk" in path.read_text(encoding="utf-8")
        )

        self.assertEqual(importers, [])
