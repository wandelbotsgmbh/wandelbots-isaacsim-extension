"""The Motion Group Inspector lists the connected motion groups of the stage
and hands the selected one to its safety zones card."""

import asyncio
import os
import tempfile

import omni.kit.app
import omni.kit.test
import omni.usd
from pxr import Usd, UsdGeom

import wandelbots.omni.ui.instances.safety.safety_zone_service as safety_zone_service_module
from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.instances.events import push_motion_group_connection_changed
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
)
from wandelbots.omni.tests.inspector_io import hermetic_inspector_io
from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.ui.tool.motion_group_inspector import MotionGroupInspectorWindow


def _apply_motion_group(stage: Usd.Stage, prim_path: str, host: str) -> None:
    UsdGeom.Xform.Define(stage, prim_path)
    MotionGroupConfiguration(
        name="0@controller",
        prim_path=prim_path,
        enabled=True,
        motion_stream_configuration=MotionStreamConfiguration(
            host=host,
            secure_connection=False,
            cell="cell",
            controller="controller",
            motion_group="0@controller",
        ),
    ).apply_to_prim(stage)


class TestMotionGroupInspector(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._stage = Usd.Stage.CreateInMemory("TestMotionGroupInspector")
        UsdGeom.Xform.Define(self._stage, "/World")
        _apply_motion_group(self._stage, "/World/Connected", "nova.example.com")
        _apply_motion_group(self._stage, "/World/Second", "nova.example.com")
        _apply_motion_group(self._stage, "/World/Unassigned", "")
        self._io = hermetic_inspector_io()
        self._io.__enter__()
        self._window = MotionGroupInspectorWindow(title="Test Motion Group Inspector")

    async def tearDown(self):
        self._window.destroy()
        self._window.window.destroy()
        self._io.__exit__(None, None, None)

    async def _settle(self) -> None:
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        await asyncio.sleep(0)

    async def test_only_the_safety_zones_are_open_at_first(self):
        self.assertTrue(self._window.motion_group_section.collapsed)
        self.assertFalse(self._window.safety_zones.collapsed)
        self.assertTrue(self._window.joint_limits.collapsed)
        self.assertTrue(self._window.legend.collapsed)

    async def test_lists_only_connected_motion_groups(self):
        with use_stage(self._stage):
            self._window.refresh_motion_groups()
        self.assertEqual("/World/Connected", self._window.selected.prim_path)
        self.assertEqual(
            "/World/Connected", self._window.safety_zones.motion_group.prim_path
        )

    async def test_selecting_a_motion_group_reads_its_zones(self):
        with use_stage(self._stage):
            self._window.select_motion_group("/World/Second")
        await self._settle()
        self.assertEqual(
            "/World/Second", self._window.safety_zones.motion_group.prim_path
        )
        self.assertFalse(self._window.safety_zones.loading)
        zone_set = safety_zone_service_module.get_safety_zone_service().zone_set(
            self._window.safety_zones.motion_group
        )
        self.assertEqual([], zone_set.zones)

    async def test_an_unknown_prim_falls_back_to_the_first_connection(self):
        with use_stage(self._stage):
            self._window.select_motion_group("/World/Unassigned")
        self.assertEqual("/World/Connected", self._window.selected.prim_path)


class TestMotionGroupInspectorFollowsTheStage(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.fetches = 0

        async def fetch(_configuration) -> SafetyZoneSet:
            self.fetches += 1
            return SafetyZoneSet()

        self.limit_fetches = 0

        async def fetch_limits(_configuration, _joint_names):
            self.limit_fetches += 1
            return None

        self._io = hermetic_inspector_io(zones=fetch, limits=fetch_limits)
        self._io.__enter__()
        self.window = MotionGroupInspectorWindow(title="Test Inspector Follows Stage")
        self.window.window.visible = True

    async def tearDown(self):
        self.window.destroy()
        self.window.window.destroy()
        self._io.__exit__(None, None, None)
        await omni.usd.get_context().new_stage_async()

    async def _settle(self) -> None:
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        await asyncio.sleep(0)

    def _connect(self, prim_path: str) -> None:
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, prim_path)
        _apply_motion_group(stage, prim_path, "nova.example.com")

    async def test_a_robot_connected_while_the_inspector_is_open_shows_up(self):
        self.assertIsNone(self.window.selected)
        self._connect("/World/robot")
        push_motion_group_connection_changed(prim_path="/World/robot")
        await self._settle()
        self.assertEqual("/World/robot", self.window.selected.prim_path)

    async def test_a_new_stage_clears_the_selection(self):
        self._connect("/World/robot")
        self.window.refresh_motion_groups()
        self.assertIsNotNone(self.window.selected)
        await omni.usd.get_context().new_stage_async()
        await self._settle()
        self.assertIsNone(self.window.selected)

    async def test_refresh_reads_the_zones_of_the_selected_robot_again(self):
        self.window.safety_zones.refresh()
        self.assertEqual(0, self.fetches)
        self._connect("/World/robot")
        self.window.refresh_motion_groups()
        await self._settle()
        fetched = self.fetches
        self.window.safety_zones.refresh()
        await self._settle()
        self.assertGreater(self.fetches, fetched)

    async def test_a_new_stage_with_the_same_robot_is_read_again_on_reopening(self):
        self._connect("/World/robot")
        self.window.refresh_motion_groups()
        await self._settle()
        fetched = self.fetches
        self.window.window.visible = False
        await omni.usd.get_context().new_stage_async()
        self._connect("/World/robot")

        self.window.window.visible = True
        await self._settle()

        self.assertGreater(self.fetches, fetched)

    async def test_reopening_the_same_saved_file_reads_both_cards_again(self):
        with tempfile.TemporaryDirectory() as directory:
            self._connect("/World/robot")
            path = os.path.join(directory, "robot.usda")
            await omni.usd.get_context().save_as_stage_async(path)
            await omni.usd.get_context().open_stage_async(path)
            self.window.refresh_motion_groups()
            await self._settle()
            zone_fetches, limit_fetches = self.fetches, self.limit_fetches
            self.assertGreater(zone_fetches, 0)
            self.assertGreater(limit_fetches, 0)

            self.window.window.visible = False
            await omni.usd.get_context().open_stage_async(path)
            self.window.window.visible = True
            await self._settle()

            self.assertGreater(self.fetches, zone_fetches)
            self.assertGreater(self.limit_fetches, limit_fetches)
            await omni.usd.get_context().new_stage_async()
