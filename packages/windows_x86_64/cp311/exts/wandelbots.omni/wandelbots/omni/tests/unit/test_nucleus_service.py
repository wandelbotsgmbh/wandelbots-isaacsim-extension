"""Unit tests for the Nucleus server API flow.

Regression coverage for POST /nucleus/server: writing a plain omni.client
bookmark is not enough on Isaac Sim 6.1, because the filepicker 3.x omniverse
collection is fed by omni.kit.widget.connection_manager instead of client
bookmarks. add_nucleus_server() therefore has to go through the connection
manager (6.1) or the filepicker global event (5.1 and 6.0) so that the server
shows up in list_nucleus_servers() and the token endpoints can resolve its
name.
"""

import asyncio
from unittest import mock

import omni.client
import omni.kit.app
import omni.kit.test
from omni.kit.window.content_browser import get_content_instance

from wandelbots.omni.core.nucleus import nucleus_service
from wandelbots.omni.core.nucleus.nucleus_service import (
    NucleusServerModel,
    NucleusService,
)

_TEST_SERVER = NucleusServerModel(
    name="wandelbots-unit-test-server",
    url="omniverse://unit-test-nucleus.invalid",
)


class TestAddNucleusServerWiring(omni.kit.test.AsyncTestCase):
    """Pin add_nucleus_server() to the version-appropriate connection path."""

    async def test_uses_connection_manager_when_available(self):
        if not nucleus_service._HAS_CONNECTION_MANAGER:
            self.skipTest("connection manager not available on this Isaac Sim version")
        connection_manager = mock.Mock()
        with mock.patch.object(
            nucleus_service, "get_connection_manager", return_value=connection_manager
        ):
            NucleusService().add_nucleus_server(_TEST_SERVER)
        connection_manager.registry.add_manual_server.assert_called_once_with(
            _TEST_SERVER.name, _TEST_SERVER.url
        )

    async def test_raises_when_connection_manager_is_not_running(self):
        if not nucleus_service._HAS_CONNECTION_MANAGER:
            self.skipTest("connection manager not available on this Isaac Sim version")
        with mock.patch.object(
            nucleus_service, "get_connection_manager", return_value=None
        ):
            with self.assertRaises(RuntimeError):
                NucleusService().add_nucleus_server(_TEST_SERVER)

    async def test_queues_filepicker_event_without_connection_manager(self):
        if nucleus_service._HAS_CONNECTION_MANAGER:
            self.skipTest("connection manager available on this Isaac Sim version")
        with mock.patch.object(omni.kit.app, "queue_event") as queue_event:
            NucleusService().add_nucleus_server(_TEST_SERVER)
        queue_event.assert_called_once_with(
            nucleus_service.NUCLEUS_SERVER_ADDED_GLOBAL_EVENT,
            {"name": _TEST_SERVER.name, "url": _TEST_SERVER.url},
        )


class TestRegistryServerSet(omni.kit.test.AsyncTestCase):
    """The filepicker lists manual servers, resolved discovery addresses and
    bookmarks. Reading fewer of them, or listing two under one name, drops
    servers the token endpoints still resolve by name."""

    class _Registry:
        def __init__(self):
            self.manual = []
            self.discovery = []
            self.bookmarks = {}

        def get_manual_servers(self):
            return self.manual

        def get_discovery_servers(self):
            return self.discovery

        def get_bookmarks(self):
            return self.bookmarks

    def _list(self, registry) -> dict[str, str]:
        connection_manager = mock.Mock(registry=registry)
        with (
            mock.patch.object(nucleus_service, "_HAS_CONNECTION_MANAGER", True),
            mock.patch.object(
                nucleus_service,
                "get_connection_manager",
                return_value=connection_manager,
                create=True,
            ),
        ):
            servers = NucleusService().list_nucleus_servers()
        return {name: server.url for name, server in servers.items()}

    @staticmethod
    def _manual(name: str, url: str) -> mock.Mock:
        server = mock.Mock(url=url)
        server.name = name
        return server

    async def test_every_address_of_a_discovery_server_is_listed(self):
        registry = self._Registry()
        registry.manual = [self._manual("manual", "omniverse://manual.invalid")]
        discovered = mock.Mock(
            cached_addresses=[
                "omniverse://nucleus-a.invalid",
                # Also reachable as a bookmark below; it must not be listed twice.
                "omniverse://nucleus-b.invalid",
            ]
        )
        discovered.name = "discovered"
        registry.discovery = [discovered]
        registry.bookmarks = {"bookmarked": "omniverse://nucleus-b.invalid"}

        listed = self._list(registry)

        name_a = nucleus_service.discovered_address_name(
            "omniverse://nucleus-a.invalid"
        )
        name_b = nucleus_service.discovered_address_name(
            "omniverse://nucleus-b.invalid"
        )
        self.assertEqual(
            {
                "manual": "omniverse://manual.invalid",
                name_a: "omniverse://nucleus-a.invalid",
                name_b: "omniverse://nucleus-b.invalid",
            },
            listed,
        )

    async def test_a_taken_name_falls_back_to_the_url(self):
        registry = self._Registry()
        registry.manual = [self._manual("shared", "omniverse://first.invalid")]
        registry.bookmarks = {"shared": "omniverse://second.invalid"}

        listed = self._list(registry)

        self.assertEqual(
            {
                "shared": "omniverse://first.invalid",
                "omniverse://second.invalid": "omniverse://second.invalid",
            },
            listed,
        )


class TestNucleusServerRoundTrip(omni.kit.test.AsyncTestCase):
    """Add + list round-trip through the real filepicker collections.

    This is the flow that regressed when add_nucleus_server() wrote a plain
    bookmark: the server never appeared in GET /nucleus/servers, so the token
    endpoints returned 404 for its name.
    """

    async def test_added_server_is_listed(self):
        if not self._server_source_available():
            self.skipTest("neither the connection manager nor the content browser ran")

        service = NucleusService()
        service.add_nucleus_server(_TEST_SERVER)
        try:
            app = omni.kit.app.get_app()
            # Where the registry answers, the server is there at once; on
            # filepicker 2.x it reaches the content browser asynchronously.
            # Poll with a wall-clock bound, frames alone pass too quickly in
            # headless test runs.
            for _ in range(100):
                if _TEST_SERVER.name in service.list_nucleus_servers():
                    break
                await app.next_update_async()
                await asyncio.sleep(0.05)
            self.assertIn(_TEST_SERVER.name, service.list_nucleus_servers())
        finally:
            self._remove_test_server()
            for _ in range(5):
                await omni.kit.app.get_app().next_update_async()

    @classmethod
    def _server_source_available(cls) -> bool:
        if nucleus_service._HAS_CONNECTION_MANAGER:
            return nucleus_service.get_connection_manager() is not None
        return cls._content_browser_view_available()

    @staticmethod
    def _content_browser_view_available() -> bool:
        content_instance = get_content_instance()
        if content_instance is None:
            return False
        try:
            return content_instance._window._widget._view is not None
        except AttributeError:
            return False

    @staticmethod
    def _remove_test_server():
        if nucleus_service._HAS_CONNECTION_MANAGER:
            connection_manager = nucleus_service.get_connection_manager()
            if connection_manager is not None:
                connection_manager.registry.remove_manual_server(_TEST_SERVER.url)
            return
        omni.client.remove_bookmark(_TEST_SERVER.name)
