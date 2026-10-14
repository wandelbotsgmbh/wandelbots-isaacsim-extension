import json
from typing import Any, Protocol
from urllib.parse import urlparse
import omni.kit.app
import carb.settings
import omni.client
from omni.kit.window.content_browser import get_content_instance
from omni.kit.window.filepicker.collections.filesystem_collection import (
    FileSystemCollectionItem,
)
from pydantic import BaseModel, Field, field_validator

try:
    # Isaac Sim 6.1 (filepicker 3.x): the connection manager owns the server
    # registry, and the global event below is gone.
    from omni.kit.widget.connection_manager import (
        get_instance as get_connection_manager,
    )

    _HAS_CONNECTION_MANAGER = True
except ImportError:
    # Isaac Sim 5.1 and 6.0 (filepicker 2.x): servers are added by event.
    from omni.kit.window.filepicker.extension import NUCLEUS_SERVER_ADDED_GLOBAL_EVENT

    _HAS_CONNECTION_MANAGER = False

try:
    # Filepicker 3.x shows each address a discovery server resolved to under
    # this name, so the API lists them the way the content browser does.
    from omni.kit.window.filepicker.collections.discovery_server_item import (
        _name_for_address as discovered_address_name,
    )
except ImportError:

    def discovered_address_name(url: str) -> str:
        return urlparse(url).hostname or url


class ServerRegistry(Protocol):
    """The part of the 6.1 connection manager's registry the listing reads."""

    def get_manual_servers(self) -> list[Any]: ...

    def get_discovery_servers(self) -> list[Any]: ...

    def get_bookmarks(self) -> dict[str, str]: ...


_CARB_TOKENS_KEY = "/persistent/exts/wandelbots.omni/nucleus/api_tokens"


class NucleusServerModel(BaseModel):
    name: str = Field(description="Display name for the Nucleus server connection.")
    url: str = Field(
        description="Nucleus server URL, e.g. omniverse://nucleus.example.com."
    )

    @field_validator("name")
    @classmethod
    def name_must_not_be_empty(cls, v: str) -> str:
        v = v.strip()
        if not v:
            raise ValueError("name must not be empty")
        return v

    @field_validator("url")
    @classmethod
    def url_must_be_omniverse(cls, v: str) -> str:
        parsed = urlparse(v)
        if parsed.scheme != "omniverse":
            raise ValueError("url must use the omniverse:// protocol")
        if not parsed.hostname:
            raise ValueError("url must include a valid hostname")
        return v


class ServerUserMetadata(BaseModel):
    username: str
    groups: list[str]


class NucleusServerMetadata(BaseModel):
    name: str
    url: str
    token_auth_configured: bool | None = None
    user_metadata: ServerUserMetadata | None = None


class NucleusService:
    def __init__(self):
        self._auth_subs: dict = {}

    def add_nucleus_server(self, server: NucleusServerModel) -> None:
        if _HAS_CONNECTION_MANAGER:
            connection_manager = get_connection_manager()
            if connection_manager is None:
                raise RuntimeError("Connection manager is not available")
            connection_manager.registry.add_manual_server(server.name, server.url)
            return
        omni.kit.app.queue_event(
            NUCLEUS_SERVER_ADDED_GLOBAL_EVENT,
            {"name": server.name, "url": server.url},
        )

    def list_nucleus_servers(self) -> dict[str, NucleusServerMetadata]:
        return {
            name: self._server_metadata(name, url)
            for name, url in self._known_servers()
            # Filter Add new connection item
            if urlparse(url).scheme == "omniverse"
        }

    def _known_servers(self) -> list[tuple[str, str]]:
        if _HAS_CONNECTION_MANAGER:
            connection_manager = get_connection_manager()
            if connection_manager is None:
                return []
            return self._registry_servers(connection_manager.registry)
        # Filepicker 2.x has no registry to ask, so the content browser's own
        # collection is the only place the servers it knows about are listed.
        omniverse: FileSystemCollectionItem | None = (
            get_content_instance()._window._widget._view.collections.get(
                "omniverse", None
            )
        )
        if omniverse is None:
            return []
        return [(name, item.path) for name, item in omniverse.children.items()]

    @staticmethod
    def _registry_servers(registry: ServerRegistry) -> list[tuple[str, str]]:
        """The same set the content browser lists.

        The filepicker fills its omniverse collection from manual servers,
        the addresses each discovery server resolved to, and bookmarks, so
        reading only one of the three would drop servers the token
        endpoints still have to resolve by name.
        """
        servers: list[tuple[str, str]] = [
            (server.name, server.url) for server in registry.get_manual_servers()
        ]
        for discovered in registry.get_discovery_servers():
            servers.extend(
                (discovered_address_name(address), address)
                for address in discovered.cached_addresses
            )
        servers.extend(registry.get_bookmarks().items())

        seen_urls: set[str] = set()
        taken_names: set[str] = set()
        unique: list[tuple[str, str]] = []
        for name, url in servers:
            if url in seen_urls:
                continue
            seen_urls.add(url)
            # The token endpoints resolve servers by name, so a name another
            # URL already has would hide this one; its URL is unique instead.
            if name in taken_names:
                name = url
            taken_names.add(name)
            unique.append((name, url))
        return unique

    def _server_metadata(self, name: str, url: str) -> NucleusServerMetadata:
        token_auth_configured = self._token_auth_configured(url)
        return NucleusServerMetadata(
            name=name,
            url=url,
            token_auth_configured=token_auth_configured,
            user_metadata=self.get_server_user_metadata(url)
            if token_auth_configured
            else None,
        )

    def get_server_user_metadata(self, url: str) -> ServerUserMetadata | None:
        try:
            server_info: omni.client.ServerInfo
            _, server_info = omni.client.get_server_info(url)
            username = server_info.username
            _, groups = omni.client.get_user_groups(url, username)
            return ServerUserMetadata(username=username, groups=groups)
        except Exception as e:
            print(f"Error getting user metadata for {url}: {e}")
            return None

    def add_api_token(self, url: str, token: str) -> None:
        self._register_token_callback(url, token)
        self._persist_tokens({url: token})

    def remove_api_token(self, url: str) -> None:
        self._auth_subs.pop(url, None)
        stored = self._load_stored_tokens()
        stored.pop(url, None)
        carb.settings.get_settings().set_string(_CARB_TOKENS_KEY, json.dumps(stored))

    def remove_all_api_tokens(self):
        self._auth_subs.clear()
        carb.settings.get_settings().set_string(_CARB_TOKENS_KEY, json.dumps({}))

    def load_tokens_from_settings(self):
        for url, token in self._load_stored_tokens().items():
            carb.log_verbose(f"Restoring Nucleus API token for {url}")
            self._register_token_callback(url, token)

    def _token_auth_configured(self, url: str) -> bool:
        return self._auth_subs.get(url) is not None

    def _register_token_callback(self, url: str, token: str) -> None:
        def authenticate(omniverse_url: str) -> tuple[str, str] | None:
            if not omniverse_url.startswith(url):
                return None
            return (
                "$omni-api-token",
                token,
            )

        self._auth_subs[url] = omni.client.register_authentication_callback(
            authenticate
        )

    def _load_stored_tokens(self) -> dict[str, str]:
        raw = carb.settings.get_settings().get_as_string(_CARB_TOKENS_KEY)
        if not raw:
            return {}
        try:
            tokens: dict[str, str] = json.loads(raw)
        except json.JSONDecodeError:
            return {}
        return tokens

    def _persist_tokens(self, new_tokens: dict[str, str]) -> None:
        stored = self._load_stored_tokens()
        stored.update(new_tokens)
        carb.settings.get_settings().set_string(_CARB_TOKENS_KEY, json.dumps(stored))


service = NucleusService()


def get_nucleus_service():
    return service
