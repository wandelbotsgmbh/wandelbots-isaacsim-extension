"""A nova-sim-sdk session on a temporary data folder, and small local servers
that stand in for a NOVA instance or a provider that never answers."""

import os
import socket
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from unittest.mock import Mock

from wandelbots.omni.nova_sdk.session import Session, replace_session

AUTH0_ID = "nova"
ENTRA_ID = "nova-cloud"

PROVIDERS_TOML = """
[[wandelbots.environments]]
provider = "auth0"
name = "NOVA"
id = "nova"
domain = "auth.portal.example.wandelbots.io"
client_id = "client"
audience = "nova-api"

[[wandelbots.environments]]
provider = "entra"
name = "NOVA Cloud"
id = "nova-cloud"
domain = "novacloud.example.wandelbots.io/api"
tenant_id = "tenant"
client_id = "client"
"""


class TemporarySession:
    """A session on a temporary data folder, used by the extension while the
    context is open.

    *files* are written to the data folder first, as earlier releases or a
    damaged disk left them.
    """

    def __init__(
        self,
        providers_toml: Optional[str] = PROVIDERS_TOML,
        files: Optional[dict[str, str]] = None,
    ):
        self._directory = tempfile.TemporaryDirectory()
        self.folder = self._directory.name
        for name, content in (files or {}).items():
            with open(self.path(name), "w") as file:
                file.write(content)
        toml_path = None
        if providers_toml is not None:
            toml_path = self.path("authentication.toml")
            with open(toml_path, "w") as file:
                file.write(providers_toml)
        self.session = Session(self.folder, toml_path)
        self._previous: Optional[Session] = None

    def path(self, name: str) -> str:
        return os.path.join(self.folder, name)

    def __enter__(self) -> "TemporarySession":
        self._previous = replace_session(self.session)
        return self

    def __exit__(self, *exc) -> None:
        replace_session(self._previous)
        self._directory.cleanup()

    def sign_in(
        self, auth_config_id: str, token: str = "token-123", expires_in: int = 3600
    ) -> None:
        self.session.credentials.store_token(auth_config_id, token, expires_in)

    def wrap_sdk(self, **calls) -> Mock:
        """Put a Mock around the session's ``nova_sim_sdk.Session`` that passes
        every call through except *calls*, which it answers itself."""
        sdk = Mock(wraps=self.session.sdk)
        for name, mock in calls.items():
            setattr(sdk, name, mock)
        self.session.sdk = sdk
        return sdk


class _VersionHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/api/v2/system/version":
            self.send_error(404)
            return
        body = b'"26.7.0"'
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


class VersionServer:
    """A NOVA instance on this machine that answers only the version probe."""

    def __enter__(self) -> "VersionServer":
        self._server = ThreadingHTTPServer(("127.0.0.1", 0), _VersionHandler)
        self.host = f"127.0.0.1:{self._server.server_address[1]}"
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        return self

    def __exit__(self, *exc) -> None:
        self._server.shutdown()
        self._server.server_close()


def closed_port_host() -> str:
    """A host on this machine where nothing listens."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return f"127.0.0.1:{probe.getsockname()[1]}"


class SlowServer:
    """Accepts connections and closes each after *delay* seconds without an
    answer, like a provider or portal that hangs."""

    def __init__(self, delay: float = 1.0):
        self._delay = delay
        self._listener = socket.socket()
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen()
        self.host = f"127.0.0.1:{self._listener.getsockname()[1]}"
        self._open = True

    def __enter__(self) -> "SlowServer":
        threading.Thread(target=self._serve, daemon=True).start()
        return self

    def __exit__(self, *exc) -> None:
        self._open = False
        self._listener.close()

    def _serve(self) -> None:
        while self._open:
            try:
                connection, _ = self._listener.accept()
            except OSError:
                return
            threading.Thread(target=self._hold, args=(connection,), daemon=True).start()

    def _hold(self, connection: socket.socket) -> None:
        time.sleep(self._delay)
        connection.close()
