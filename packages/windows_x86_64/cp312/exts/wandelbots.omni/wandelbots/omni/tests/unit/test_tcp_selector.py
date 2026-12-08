"""Unit tests for the TCP selector.

A pick made in the dropdown is told apart from the selection the list falls
back to when NOVA stops reporting the chosen TCP.
"""

import contextlib
from types import SimpleNamespace
from unittest import mock

import omni.kit.app
import omni.kit.test
import omni.ui as ui

import wandelbots.omni.ui.widgets.tcp_selector as tcp_selector_module
from wandelbots.omni.ui.widgets.tcp_selector import TcpSelector


class _FakeMotionGroupApi:
    tcps: dict = {}

    def __init__(self, _api_client):
        pass

    async def get_motion_group_description(self, **_kwargs):
        return SimpleNamespace(tcps=dict(self.tcps))


@contextlib.asynccontextmanager
async def _fake_api_client(_api_configuration):
    yield None


class TestTcpSelectorPicks(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        _FakeMotionGroupApi.tcps = {"tcp": object(), "flange": object()}
        self._patches = [
            mock.patch.object(
                tcp_selector_module, "get_api_client_from_config", new=_fake_api_client
            ),
            mock.patch.object(
                tcp_selector_module.wb, "MotionGroupApi", _FakeMotionGroupApi
            ),
            mock.patch.object(
                tcp_selector_module, "subscribe_tcp_list_changed", return_value=None
            ),
        ]
        for patch in self._patches:
            patch.start()
        self.changed: list[str] = []
        self.picked: list[str] = []
        self.window = ui.Window("TestTcpSelectorPicks", width=300, height=100)
        with self.window.frame:
            self.selector = TcpSelector(
                api_configuration=None,
                cell="cell",
                controller="controller",
                motion_group="0@controller",
                tcp_changed_fn=self.changed.append,
                tcp_picked_fn=self.picked.append,
            )
        await self.selector.refresh_tcp_names()
        # The constructor started its own refresh too; let it finish.
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self.selector = None
        self.window.destroy()
        self.window = None
        for patch in self._patches:
            patch.stop()

    async def test_the_initial_selection_is_a_change_but_not_a_pick(self):
        self.assertEqual("tcp", self.selector.selected_tcp)
        self.assertIn("tcp", self.changed)
        self.assertEqual([], self.picked)

    async def test_a_dropdown_pick_is_reported_as_a_pick(self):
        self.assertTrue(self.selector.select_tcp("flange"))

        self.assertEqual(["flange"], self.picked)
        self.assertEqual("flange", self.changed[-1])
        self.assertEqual("flange", self.selector.selected_tcp)
        self.assertFalse(self.selector.select_tcp("unknown"))

    async def test_a_fallback_on_refresh_is_not_a_pick(self):
        self.selector.select_tcp("flange")
        _FakeMotionGroupApi.tcps = {"tcp": object()}

        await self.selector.refresh_tcp_names()

        self.assertEqual("tcp", self.selector.selected_tcp)
        self.assertEqual("tcp", self.changed[-1])
        self.assertEqual(["flange"], self.picked)
