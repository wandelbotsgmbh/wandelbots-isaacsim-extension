"""nova-sim-sdk's stores for the extension: sign-in providers, tokens, custom
instances and which provider's token a cloud host takes.

The extension starts one session at startup (``start_session``); everything
else reaches it through ``session()``.
"""

import base64
import json
import os
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Optional, TypeVar

import carb
import nova_sim_sdk
from pydantic import ValidationError

from wandelbots.omni.environment import config_file_path
from wandelbots.omni.instances.models import (
    NOVACloudInstance,
    NOVACustomInstance,
    NOVAInstance,
)
from wandelbots.omni.nova_sdk.errors import (
    NovaSdkError,
    TokenProblem,
    TokenUnavailable,
    describe,
    token_problem,
)
from wandelbots.omni.nova_sdk.hosts import address_to_send, normalize_host
from wandelbots.omni.utils.database import data_file_path

_Store = TypeVar("_Store")

# A token that expires within this window is refreshed first, as the SDK does.
TOKEN_REFRESH_WINDOW_SECONDS = 300.0
CREDENTIALS_FILE = "credentials.json"
INSTANCES_FILE = "instances.json"
PROVIDERS_FILE = "authentication.toml"


@dataclass(frozen=True)
class ProviderEntry:
    identifier: str
    name: str


def cloud_instance_from_record(record: nova_sim_sdk.CloudInstance) -> NOVACloudInstance:
    # The portal says nothing about reachability; the version probe sets it.
    return NOVACloudInstance(
        host=record.host,
        is_secure_connection=record.secure,
        auth_config_id=record.auth_config_id,
        expires_at=record.expires_at,
        instance_id=record.instance_id,
        obsolete_at=record.obsolete_at,
        sandbox_name=record.sandbox_name,
        status=record.status.word(),
    )


def custom_instance_from_record(
    record: nova_sim_sdk.CustomInstance,
) -> NOVACustomInstance:
    return NOVACustomInstance(
        host=record.host, is_secure_connection=record.secure, name=record.name
    )


def instance_from_record(record: nova_sim_sdk.NovaInstance) -> NOVAInstance:
    cloud = record.as_cloud()
    if cloud is not None:
        return cloud_instance_from_record(cloud)
    custom = record.as_custom()
    if custom is not None:
        return custom_instance_from_record(custom)
    raise TypeError(f"Unknown kind of instance: {record!r}")


class Session:
    """The extension's view of one ``nova_sim_sdk.Session``: the provider
    configs, the stored tokens and which provider owns which host."""

    def __init__(self, data_folder: str, providers_toml: Optional[str]):
        """Raises NovaSdkError when a store cannot be opened at all."""
        self.data_folder = data_folder
        # Problems found while opening the stores, for the user to see.
        self.notices: list[str] = []
        # False when authentication.toml is missing or reported a problem, so
        # the configured providers may not be all the user has.
        self.providers_complete = True
        try:
            credentials = self._open_credentials()
            self.instances = self._open_instances()
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(
                f"The stores in {data_folder} could not be opened, {describe(error)}"
            ) from error
        self.sdk = nova_sim_sdk.Session(
            self._load_providers(providers_toml), credentials
        )
        # One token source per host, which its IO service, registry streams
        # and responders share.
        self._sign_ins: dict[str, nova_sim_sdk.SignIn] = {}
        self._sign_ins_lock = threading.Lock()

    @property
    def credentials(self) -> nova_sim_sdk.CredentialStore:
        return self.sdk.credentials

    @property
    def auth_configs(self) -> nova_sim_sdk.AuthConfigStore:
        return self.sdk.configs

    @property
    def providers(self) -> nova_sim_sdk.ProviderResolver:
        return self.sdk.resolver

    # -- opening -----------------------------------------------------------

    def _notice(self, notice: str) -> None:
        carb.log_warn(notice)
        self.notices.append(notice)

    def _open(
        self,
        open_store: Callable[[str], _Store],
        make_store: Callable[[str], _Store],
        path: str,
        suffix: str,
        what: str,
    ) -> _Store:
        """Open the store in *path*. A file the SDK cannot read (``Corrupt``)
        moves to *path* + *suffix*, and the store starts empty. Any other
        storage error (a lock or read failure) leaves the file alone and only
        becomes a notice; the store then reads it at its first change."""
        try:
            return open_store(path)
        except nova_sim_sdk.NovaError.Storage as error:
            if error.kind != nova_sim_sdk.StorageKind.CORRUPT:
                self._notice(f"{what} {path} could not be used ({error}).")
                return make_store(path)
            aside = f"{path}{suffix}"
            try:
                os.replace(path, aside)
            except OSError as move_error:
                self._notice(
                    f"{what} {path} could not be read ({error}) "
                    f"and not moved aside ({move_error})."
                )
                return make_store(path)
            self._notice(
                f"{what} {path} could not be read and was moved to {aside} ({error})."
            )
            return open_store(path)

    def _open_credentials(self) -> nova_sim_sdk.CredentialStore:
        # Releases before 2.25 wrote {"<id>": "<token>"} here, which the SDK
        # cannot read; every sign-in would fail until the file goes.
        return self._open(
            nova_sim_sdk.CredentialStore.open,
            lambda path: nova_sim_sdk.CredentialStore(path=path),
            os.path.join(self.data_folder, CREDENTIALS_FILE),
            ".old",
            "The sign-in file",
        )

    def _open_instances(self) -> nova_sim_sdk.InstanceRegistry:
        path = os.path.join(self.data_folder, INSTANCES_FILE)
        suffix = f".corrupt-{time.strftime('%Y%m%d-%H%M%S')}"
        registry = self._open(
            nova_sim_sdk.InstanceRegistry.open,
            lambda path: nova_sim_sdk.InstanceRegistry(instances_path=path),
            path,
            suffix,
            "The custom instances file",
        )
        if os.path.exists(path + suffix):
            self._add_readable_instances(registry, path + suffix)
        return registry

    def _add_readable_instances(
        self, registry: nova_sim_sdk.InstanceRegistry, aside: str
    ) -> None:
        """Add the entries of the file set aside that the SDK can read. The SDK
        refuses the whole file for one bad entry; the user keeps the rest."""
        dropped = []
        for key, entry in _json_object(aside).items():
            try:
                registry.add_custom_instance(
                    host=entry["host"],
                    name=entry["name"],
                    secure=entry["is_secure_connection"],
                )
            except (TypeError, KeyError, nova_sim_sdk.NovaError):
                dropped.append(key)
        if dropped:
            self._notice(
                f"Custom instances {', '.join(dropped)} in {aside} could not be "
                "kept; the others were."
            )

    def _load_providers(self, toml_path: Optional[str]) -> nova_sim_sdk.AuthConfigStore:
        store = nova_sim_sdk.AuthConfigStore()
        if toml_path is None:
            self._provider_notice(
                f"{PROVIDERS_FILE} is missing from the extension's config folder, "
                "so only the default sign-in provider is available."
            )
        else:
            try:
                report = store.load_toml_file(toml_path)
            except nova_sim_sdk.NovaError as error:
                self._provider_notice(
                    f"The sign-in providers in {toml_path} could not be read: {describe(error)}"
                )
            else:
                for warning in report.warnings:
                    self._provider_notice(f"{toml_path}: {warning}")
        # The built-in provider duplicates the production tenant, so it only
        # stands in when the file gives none.
        store.add_default_if_empty()
        return store

    def _provider_notice(self, notice: str) -> None:
        self.providers_complete = False
        self._notice(notice)

    # -- providers and tokens ------------------------------------------------

    def provider_entries(self) -> list[ProviderEntry]:
        return [
            ProviderEntry(entry.identifier, entry.name)
            for entry in self.auth_configs.entries()
        ]

    def has_provider(self, auth_config_id: str) -> bool:
        return self.auth_configs.get(auth_config_id) is not None

    def is_signed_in(self, auth_config_id: str) -> bool:
        """Whether the provider has a token that works or can be renewed. Reads
        the stored tokens only, so it never waits on the network."""
        if self.credentials.refresh_token(auth_config_id):
            return True
        if not self.credentials.token(auth_config_id):
            return False
        return not self.credentials.is_token_expired(auth_config_id, 0.0)

    def has_tokens(self, auth_config_id: str) -> bool:
        return bool(
            self.credentials.token(auth_config_id)
            or self.credentials.refresh_token(auth_config_id)
        )

    def auth_token(
        self,
        auth_config_id: str,
        refresh_buffer_seconds: float = TOKEN_REFRESH_WINDOW_SECONDS,
    ) -> str:
        """A usable access token, refreshed first when it expires within
        *refresh_buffer_seconds*; a refresh blocks until the provider answers.

        Raises TokenUnavailable: signed out, the refresh refused (the tokens are
        gone), or the provider not reachable (the tokens stay).
        """
        try:
            token = self.sdk.token(auth_config_id, refresh_buffer_seconds)
        except nova_sim_sdk.NovaError.InvalidInput as error:
            # The id names no configured provider.
            raise TokenUnavailable(
                auth_config_id, TokenProblem.SIGNED_OUT, str(error)
            ) from error
        except nova_sim_sdk.NovaError as error:
            raise TokenUnavailable(
                auth_config_id, token_problem(error), str(error)
            ) from error
        if token is None:
            raise TokenUnavailable(auth_config_id, TokenProblem.SIGNED_OUT)
        return token

    async def sign_in(
        self,
        auth_config_id: str,
        on_code: Callable[[str, str, Optional[str]], None],
    ) -> None:
        """Run the device-code sign-in and keep the tokens. *on_code* gets the
        verification URL, the user code and the URL with the code filled in,
        if the provider gives one. Cancelling the task keeps nothing."""
        if not self.has_provider(auth_config_id):
            raise NovaSdkError(f"No sign-in provider named '{auth_config_id}'")
        try:
            await self.sdk.sign_in_async(auth_config_id, on_code)
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(f"Sign-in failed, {describe(error)}") from error

    def sign_out(self, auth_config_id: str) -> None:
        """Remove the provider's tokens and forget which hosts it listed."""
        try:
            self.sdk.sign_out(auth_config_id)
        except nova_sim_sdk.NovaError as error:
            carb.log_error(
                f"Failed to remove the tokens of {auth_config_id}: {describe(error)}"
            )
            self.providers.invalidate()

    def store_access_token(self, auth_config_id: str, access_token: str) -> None:
        """Keep a token obtained elsewhere, without refresh, and forget the
        instance listing, so the next lookup lists the provider's hosts with it.
        The expiry comes from the token's ``exp`` claim, if it has one."""
        try:
            # The SDK keeps the refresh token beside a new access token. It may
            # belong to another user, and a refresh would bring that user back.
            self.credentials.remove_token(auth_config_id)
            self.credentials.store_token(
                auth_config_id, access_token, _seconds_until_expiry(access_token)
            )
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error
        self.providers.invalidate()

    def store_tokens(
        self,
        auth_config_id: str,
        access_token: Optional[str],
        expires_in_seconds: Optional[int],
        refresh_token: Optional[str],
    ) -> None:
        try:
            if access_token:
                self.credentials.store_token(
                    auth_config_id, access_token, expires_in_seconds
                )
            if refresh_token:
                self.credentials.store_refresh_token(auth_config_id, refresh_token)
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error

    async def check_portal_token(self, auth_config_id: str, access_token: str) -> None:
        """Raise unless the provider's portal accepts *access_token*:
        TokenUnavailable when it refuses it, NovaSdkError when it cannot be
        asked."""
        if not self.has_provider(auth_config_id):
            raise NovaSdkError(f"No sign-in provider named '{auth_config_id}'")
        try:
            await self.sdk.check_token_async(auth_config_id, access_token)
        except nova_sim_sdk.NovaError.Auth as error:
            raise TokenUnavailable(
                auth_config_id, TokenProblem.TOKEN_REFUSED, str(error)
            ) from error
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error

    # -- cloud instances -----------------------------------------------------

    @property
    def providers_loaded(self) -> bool:
        return self.providers.is_loaded

    def reload_cloud_instances(
        self, custom_hosts: list[str]
    ) -> dict[str, list[NOVACloudInstance]]:
        """Ask every signed-in provider's portal for its instances and rebuild
        which provider owns which host. Blocks until every portal answered.

        Every provider has an entry, empty when it is not signed in or its
        portal failed.
        """
        try:
            report = self.sdk.reload(custom_hosts)
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(
                f"Listing the cloud instances failed, {describe(error)}"
            ) from error
        for failure in report.failures:
            no_token = failure.reason.is_no_token()
            log = carb.log_verbose if no_token else carb.log_warn
            log(f"No cloud instances of {failure.provider}: {failure.message}")
        for skipped in report.skipped:
            carb.log_warn(
                f"Skipping a cloud instance of {skipped.provider}: {skipped.message}"
            )
        instances: dict[str, list[NOVACloudInstance]] = {
            entry.identifier: [] for entry in self.provider_entries()
        }
        for record in self.providers.cloud_instances():
            # One entry the model refuses (an expiry of 0, say) must not cost
            # the whole listing.
            try:
                instance = cloud_instance_from_record(record)
            except ValidationError as error:
                carb.log_warn(
                    f"Skipping cloud instance {record.instance_id} of "
                    f"{record.auth_config_id}: {error}"
                )
                continue
            instances.setdefault(record.auth_config_id, []).append(instance)
        return instances

    def provider_of_host(self, host: str) -> Optional[str]:
        return self.sdk.provider_for_host(host)

    def stored_token_for_host(self, host: str) -> Optional[str]:
        """The stored token of the provider that listed *host* while it stays
        valid beyond the SDK's refresh window, else None. Reads what is stored:
        it never waits for the network and never refreshes."""
        provider = self.sdk.provider_for_host(host)
        if provider is None:
            return None
        if self.credentials.is_token_expired(provider, TOKEN_REFRESH_WINDOW_SECONDS):
            return None
        return self.credentials.token(provider)

    async def token_for_host_async(self, host: str, secure: bool) -> Optional[str]:
        """``token_for_host`` for coroutines: a refresh runs beside the event
        loop, and cancelling the call cancels it."""
        if not secure:
            return None
        try:
            return await self.sdk.token_for_host_async(host)
        except nova_sim_sdk.NovaError as error:
            carb.log_warn(f"No token for {host}: {describe(error)}")
            return None

    def token_for_host(self, host: str, secure: bool) -> Optional[str]:
        """The token of the provider that listed *host*, or None for a host that
        takes none. A provider's token never goes over a plain connection.
        A refresh blocks until the provider answers."""
        if not secure:
            return None
        try:
            return self.sdk.token_for_host(host)
        except nova_sim_sdk.NovaError as error:
            carb.log_warn(f"No token for {host}: {describe(error)}")
            return None

    def set_instance_status(
        self, auth_config_id: str, instance_id: str, running: bool
    ) -> None:
        """Start or stop a cloud instance. Raises TokenUnavailable when the
        provider refuses the token (the tokens are removed) and NovaSdkError
        when the portal fails."""
        # Tells a provider that is signed out from one that refuses the token.
        self.auth_token(auth_config_id)
        status = (
            nova_sim_sdk.InstanceStatus.RUNNING
            if running
            else nova_sim_sdk.InstanceStatus.STOPPED
        )
        try:
            self.sdk.set_instance_status(auth_config_id, instance_id, status)
        except nova_sim_sdk.NovaError.Auth as error:
            self.sign_out(auth_config_id)
            raise TokenUnavailable(
                auth_config_id, TokenProblem.TOKEN_REFUSED, str(error)
            ) from error
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error

    def sign_in_for(self, host: str, secure: bool) -> Optional[nova_sim_sdk.SignIn]:
        """The token source of the instance at *host*, which its IO service,
        motion streams and responders share, so a token renewed for one
        reaches the others. None over a plain connection, which never
        carries a provider's token. Never waits."""
        if not secure:
            return None
        key = normalize_host(host)
        with self._sign_ins_lock:
            sign_in = self._sign_ins.get(key)
            if sign_in is None:
                sign_in = self.sdk.sign_in_for(
                    nova_sim_sdk.NovaTarget(host=address_to_send(host), secure=True)
                )
                self._sign_ins[key] = sign_in
            return sign_in

    # -- custom instances ----------------------------------------------------

    def custom_instances(self) -> list[NOVACustomInstance]:
        return [
            custom_instance_from_record(record)
            for record in self.instances.custom_instances()
        ]

    def add_custom_instance(self, host: str, name: str, secure: bool) -> None:
        """Keep a custom instance, replacing one under the same host. Raises
        ValueError for an invalid host and NovaSdkError when the file cannot be
        written."""
        try:
            self.instances.add_custom_instance(host=host, name=name, secure=secure)
        except nova_sim_sdk.NovaError.InvalidInput as error:
            raise ValueError(str(error)) from error
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error

    def remove_custom_instance(self, host: str) -> None:
        try:
            self.instances.remove_custom_instance(host)
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error

    def find_instance(
        self, host: str, include_cloud: bool = True
    ) -> Optional[NOVAInstance]:
        """The custom or cloud instance under *host*, among the custom instances
        and the last cloud listing. A cloud host prefers the cloud instance, so a
        custom duplicate never takes its token away."""
        cloud = self.providers.cloud_instances() if include_cloud else []
        found = self.instances.find_instance_by_host(host, cloud)
        return instance_from_record(found) if found is not None else None

    # -- instances themselves ------------------------------------------------

    async def probe_version(self, host: str, secure: bool, token: Optional[str]) -> str:
        """The NOVA version the instance reports, within the SDK's probe timeout
        (3 s). Raises NovaSdkError when it does not answer or refuses."""
        address = address_to_send(host)
        try:
            target = nova_sim_sdk.NovaTarget(host=address, secure=secure, token=token)
            return await nova_sim_sdk.probe_version_async(target)
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error


_current: Optional[Session] = None
_starting = threading.Lock()


def _json_object(path: str) -> dict:
    """The JSON object in *path*, or an empty one for a file that holds none."""
    try:
        with open(path, encoding="utf-8") as file:
            data = json.load(file)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _seconds_until_expiry(access_token: str) -> Optional[int]:
    """Seconds until the ``exp`` claim of a JWT, 0 once it passed, or None for a
    token that is no JWT or has no expiry. The signature is not checked: the
    portal decides whether the token is valid."""
    parts = access_token.split(".")
    if len(parts) != 3:
        return None
    payload = parts[1] + "=" * (-len(parts[1]) % 4)
    try:
        claims = json.loads(base64.urlsafe_b64decode(payload))
    except ValueError:
        return None
    expires_at = claims.get("exp") if isinstance(claims, dict) else None
    if isinstance(expires_at, bool) or not isinstance(expires_at, (int, float)):
        return None
    return max(0, int(expires_at - time.time()))


def start_session(
    data_folder: Optional[str] = None, providers_toml: Optional[str] = None
) -> Session:
    """Open the stores in Kit's data folder and load the providers from the
    extension's authentication.toml, unless given others. Called at startup."""
    global _current
    with _starting:
        if _current is None:
            folder = data_folder or os.path.dirname(data_file_path(CREDENTIALS_FILE))
            toml = providers_toml or config_file_path(PROVIDERS_FILE)
            _current = Session(folder, toml)
        return _current


def session() -> Session:
    """The started session; starts it if a caller comes before startup."""
    return _current if _current is not None else start_session()


def replace_session(new: Optional[Session]) -> Optional[Session]:
    """Use *new* from now on and return the one before; for tests."""
    global _current
    with _starting:
        previous, _current = _current, new
    return previous
