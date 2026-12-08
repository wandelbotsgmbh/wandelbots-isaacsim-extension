"""Construction tests for the planning settings and the motion group setup rows."""

from __future__ import annotations

import contextlib
from contextlib import asynccontextmanager
from functools import partial
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_group_setup import (
    MotionGroupSetup,
    motion_group_labels,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.settings_section import (
    SettingsSection,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    RoutineCollisionSetup,
    routine_entry_label,
)

_MOTION_GROUP_SETUP = (
    "wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_group_setup"
)


class TestSettingsSection(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestSettingsSection", width=600, height=800)
        self._changes: list[tuple[str, object]] = []

    async def tearDown(self):
        self._window.destroy()

    def _build(self, **kwargs) -> SettingsSection:
        section = SettingsSection(
            on_setting_changed=lambda key, value: self._changes.append((key, value)),
            **kwargs,
        )
        with self._window.frame:
            section.build()
        return section

    async def test_robot_limits_are_the_defaults_without_override(self):
        section = self._build()
        section.set_motion_group_limits(
            {"tcp_velocity": 250.0, "tcp_acceleration": 1000.0, "cycle_time": 8}
        )
        self.assertIsNone(section.global_limits)
        self.assertEqual(
            section.effective_global_limits(),
            {"velocity": 250.0, "acceleration": 1000.0},
        )
        self.assertEqual(
            section.limit_rows["velocity"].value_model.get_value_as_float(), 250.0
        )

    async def test_a_robot_without_torque_limits_still_offers_a_row_per_joint(self):
        section = self._build()

        section.set_motion_group_limits({"joint_torque_limits": [None, None]})

        self.assertEqual(2, len(section.torque_rows))
        self.assertFalse(section.torque_rows[0].enabled_model.get_value_as_bool())

    async def test_no_torque_rows_before_the_robot_s_joints_are_known(self):
        section = self._build()

        self.assertEqual([], section.torque_rows)

    async def test_the_robot_s_torque_limits_are_shown_and_can_be_set(self):
        section = self._build()
        section.set_motion_group_limits({"joint_torque_limits": [1070.0, 459.0]})
        self.assertEqual(2, len(section.torque_rows))
        row = section.torque_rows[1]
        self.assertEqual(459.0, row.value_model.get_value_as_float())

        row.enabled_model.set_value(True)
        row.value_model.set_value(300.0)

        self.assertEqual([None, 300.0], section.torque_limits)
        self.assertIn(("torque_limits", [None, 300.0]), self._changes)

        row.enabled_model.set_value(False)
        self.assertIsNone(section.torque_limits)

    async def test_a_stored_torque_limit_is_shown_as_set(self):
        section = self._build(torque_limits=[None, 300.0])

        section.set_motion_group_limits({"joint_torque_limits": [1070.0, 459.0]})

        self.assertTrue(section.torque_rows[1].enabled_model.get_value_as_bool())
        self.assertEqual(300.0, section.torque_rows[1].value_model.get_value_as_float())

    async def test_enabling_a_limit_row_stores_the_shown_value(self):
        section = self._build()
        section.set_motion_group_limits({"tcp_velocity": 250.0})
        row = section.limit_rows["velocity"]

        row.enabled_model.set_value(True)
        self.assertEqual(section.global_limits, {"velocity": 250.0})
        self.assertIn(("global_limits", {"velocity": 250.0}), self._changes)

        row.value_model.set_value(300.0)
        self.assertEqual(section.global_limits, {"velocity": 300.0})

        row.enabled_model.set_value(False)
        self.assertIsNone(section.global_limits)
        self.assertEqual(row.value_model.get_value_as_float(), 250.0)

    async def test_saved_override_overlays_the_robot_limits(self):
        section = self._build(global_limits={"acceleration": 500.0})
        section.set_motion_group_limits(
            {"tcp_velocity": 250.0, "tcp_acceleration": 1000.0}
        )
        self.assertEqual(
            section.effective_global_limits(),
            {"velocity": 250.0, "acceleration": 500.0},
        )
        self.assertTrue(
            section.limit_rows["acceleration"].enabled_model.get_value_as_bool()
        )

    async def test_rows_without_a_robot_value_show_the_hint_until_overridden(self):
        """A KUKA on a virtual controller has no TCP limits at all; the row
        must not present that as a limit of 0.0."""
        section = self._build()
        section.set_motion_group_limits({"tcp_velocity": 250.0, "cycle_time": 8})
        velocity = section.limit_rows["velocity"]
        acceleration = section.limit_rows["acceleration"]

        self.assertFalse(velocity.hint_visible)
        self.assertTrue(acceleration.hint_visible)
        self.assertNotIn("acceleration", section.effective_global_limits())

        acceleration.enabled_model.set_value(True)
        self.assertFalse(acceleration.hint_visible)
        acceleration.value_model.set_value(1000.0)
        self.assertEqual(section.global_limits, {"acceleration": 1000.0})

        acceleration.enabled_model.set_value(False)
        self.assertTrue(acceleration.hint_visible)
        section.set_motion_group_limits({"tcp_acceleration": 800.0})
        self.assertFalse(acceleration.hint_visible)

    async def test_cycle_time_override_starts_from_the_robot_value(self):
        section = self._build()
        section.set_motion_group_limits({"cycle_time": 8})

        section.cycle_time_row.enabled_model.set_value(True)
        self.assertEqual(section.cycle_time, 8)
        self.assertIn(("cycle_time", 8), self._changes)

        section.cycle_time_row.enabled_model.set_value(False)
        self.assertIsNone(section.cycle_time)

    async def test_builds_with_every_stored_setting(self):
        section = self._build(
            global_limits={"velocity": 100.0},
            global_blending={
                "blending_name": "BlendingPosition",
                "position_zone_radius": 20.0,
            },
            singularity_handling="PALLETIZING_WRIST",
            cycle_time=4,
            collision_scene_selected=True,
            cf_step_size=0.05,
        )
        await omni.kit.app.get_app().next_update_async()
        self.assertEqual(section.singularity_handling, "PALLETIZING_WRIST")
        self.assertEqual(section.cycle_time, 4)


@asynccontextmanager
async def _fake_api_client(_configuration):
    yield MagicMock()


_fake_collision_setups_api = MagicMock(
    return_value=SimpleNamespace(
        list_stored_collision_setups_keys=AsyncMock(return_value=[])
    )
)


def _motion_group_configuration(_prim, host: str = "http://nova"):
    return SimpleNamespace(
        motion_stream_configuration=SimpleNamespace(
            cell="cell",
            controller="controller",
            motion_group="motion_group",
            get_api_configuration=lambda: SimpleNamespace(host=host),
        )
    )


def _fake_prim(prim_path: str):
    return SimpleNamespace(
        GetPath=lambda: SimpleNamespace(pathString=prim_path), IsValid=lambda: True
    )


def _fake_service(prim_paths: list[str]):
    return SimpleNamespace(
        get_connectable_motion_group_prim_paths=lambda: list(prim_paths)
    )


class TestMotionGroupSetupDropdown(omni.kit.test.AsyncTestCase):
    PATHS = ["/World/cell_a/robot", "/World/cell_b/robot", "/World/gantry"]

    async def setUp(self):
        self._window = ui.Window("TestMotionGroupSetupDropdown", width=600, height=300)
        self._changes: list = []
        self._prim_paths: list[str] = []
        context = omni.usd.get_context()
        if context.get_stage() is None:
            await context.new_stage_async()
        self._stage = context.get_stage()
        for path in self.PATHS:
            self._stage.DefinePrim(path, "Xform")
        self._patches = contextlib.ExitStack()
        for name, replacement in (
            ("get_motion_group_configuration_from_prim", _motion_group_configuration),
            ("TcpSelector", MagicMock()),
            ("get_motion_group_service", lambda: _fake_service(self._prim_paths)),
            ("get_api_client_from_config", _fake_api_client),
            ("wb_v2.StoreCollisionSetupsApi", _fake_collision_setups_api),
            ("list_payload_names", AsyncMock(return_value=[])),
        ):
            self._patches.enter_context(
                patch(f"{_MOTION_GROUP_SETUP}.{name}", replacement)
            )

    async def tearDown(self):
        self._patches.close()
        for path in ("/World/cell_a", "/World/cell_b", "/World/gantry"):
            self._stage.RemovePrim(path)
        self._window.destroy()

    def _build(self, prim_paths: list[str]) -> MotionGroupSetup:
        self._prim_paths = list(prim_paths)
        setup = MotionGroupSetup(on_motion_group_changed=self._changes.append)
        with self._window.frame:
            setup.build()
        return setup

    @staticmethod
    def _item_count(combo: ui.ComboBox) -> int:
        return len(combo.model.get_item_children(None))

    @staticmethod
    def _selected_index(combo: ui.ComboBox) -> int:
        return combo.model.get_item_value_model().as_int

    async def test_labels_use_the_prim_name_unless_it_repeats(self):
        self.assertEqual(
            motion_group_labels(self.PATHS),
            ["/World/cell_a/robot", "/World/cell_b/robot", "gantry"],
        )

    async def test_lists_the_assigned_motion_groups_behind_a_none_entry(self):
        setup = self._build(self.PATHS)
        self.assertEqual(self._item_count(setup.motion_group_combo), 4)
        self.assertEqual(self._selected_index(setup.motion_group_combo), 0)
        self.assertIsNone(setup.robot_prim)

    async def test_selecting_an_entry_picks_that_robot(self):
        setup = self._build(self.PATHS)

        setup.motion_group_combo.model.get_item_value_model().set_value(3)
        self.assertEqual(setup.robot_prim.GetPath().pathString, "/World/gantry")
        self.assertEqual(self._changes[-1].motion_stream_configuration.cell, "cell")

        setup.motion_group_combo.model.get_item_value_model().set_value(0)
        self.assertIsNone(setup.robot_prim)
        self.assertIsNone(self._changes[-1])

    async def test_a_single_motion_group_is_selected_on_build(self):
        setup = self._build(self.PATHS[2:])
        self.assertEqual(setup.robot_prim.GetPath().pathString, "/World/gantry")
        self.assertEqual(self._selected_index(setup.motion_group_combo), 1)

    async def test_refresh_relists_and_keeps_the_selection(self):
        setup = self._build(self.PATHS[2:])
        self._prim_paths = list(self.PATHS)

        setup.refresh()

        self.assertEqual(self._item_count(setup.motion_group_combo), 4)
        self.assertEqual(self._selected_index(setup.motion_group_combo), 3)
        self.assertEqual(setup.robot_prim.GetPath().pathString, "/World/gantry")

    async def test_refresh_follows_a_robot_assigned_to_another_instance(self):
        setup = self._build(self.PATHS[2:])
        changes_before = len(self._changes)
        moved = partial(_motion_group_configuration, host="http://other")

        with patch(
            f"{_MOTION_GROUP_SETUP}.get_motion_group_configuration_from_prim", moved
        ):
            setup.refresh()

        self.assertEqual(len(self._changes), changes_before + 1)
        self.assertEqual(setup.get_api_configuration().host, "http://other")

    async def test_refresh_without_a_change_keeps_the_configuration(self):
        setup = self._build(self.PATHS[2:])
        changes_before = len(self._changes)

        setup.refresh()

        self.assertEqual(len(self._changes), changes_before)

    async def test_picking_a_robot_on_another_host_drops_the_stored_choices(self):
        setup = self._build(self.PATHS[:2])
        setup.set_robot_prim(_fake_prim("/World/cell_a/robot"))
        setup.set_collision_setup("scene")
        setup.set_payload_name("payload")
        moved = partial(_motion_group_configuration, host="http://other")

        with patch(
            f"{_MOTION_GROUP_SETUP}.get_motion_group_configuration_from_prim", moved
        ):
            setup.motion_group_combo.model.get_item_value_model().set_value(2)

        self.assertIsNone(setup.selected_collision_setup)
        self.assertIsNone(setup.selected_payload_name)
        self.assertIsNone(setup.collision_setup_to_save())
        self.assertIsNone(setup.payload_to_save())

    async def test_a_prim_without_motion_group_api_tells_the_owner(self):
        setup = self._build(self.PATHS[:2])
        setup.motion_group_combo.model.get_item_value_model().set_value(1)
        self.assertIsNotNone(self._changes[-1])

        with (
            patch(
                f"{_MOTION_GROUP_SETUP}.get_motion_group_configuration_from_prim",
                lambda _prim: None,
            ),
            patch(f"{_MOTION_GROUP_SETUP}.nm.post_notification"),
        ):
            setup.motion_group_combo.model.get_item_value_model().set_value(2)

        self.assertIsNone(self._changes[-1])
        self.assertIsNone(setup.mg_config)

    async def test_without_motion_groups_shows_no_combo(self):
        setup = self._build([])
        self.assertIsNone(setup.motion_group_combo)
        self.assertIsNone(setup.robot_prim)


class TestMotionGroupSetupPayloadRow(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window(
            "TestMotionGroupSetupPayloadRow", width=600, height=300
        )
        self._changes: list[str | None] = []
        self._patches = contextlib.ExitStack()

    async def tearDown(self):
        self._patches.close()
        self._window.destroy()

    async def _build(self, list_payload_names) -> MotionGroupSetup:
        # The patches stay active until tearDown, so the fetches the test body
        # starts never reach the real client.
        for name, replacement in (
            ("get_motion_group_configuration_from_prim", _motion_group_configuration),
            ("TcpSelector", MagicMock()),
            ("get_motion_group_service", lambda: _fake_service(["/World/robot"])),
            ("get_api_client_from_config", _fake_api_client),
            ("wb_v2.StoreCollisionSetupsApi", _fake_collision_setups_api),
            ("list_payload_names", list_payload_names),
            # The selected stored payload is read for the routine's own copy.
            (
                "load_payload",
                AsyncMock(return_value=MagicMock(to_dict=lambda: {"name": "p2"})),
            ),
        ):
            self._patches.enter_context(
                patch(f"{_MOTION_GROUP_SETUP}.{name}", replacement)
            )
        setup = MotionGroupSetup(on_payload_changed=self._changes.append)
        setup.set_robot_prim(_fake_prim("/World/robot"))
        setup.set_payload_name("p2")
        with self._window.frame:
            setup.build()
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        return setup

    async def test_lists_stored_payloads_and_restores_the_selection(self):
        setup = await self._build(AsyncMock(return_value=["p1", "p2"]))

        self.assertEqual(setup.payload_names, ["p1", "p2"])
        self.assertEqual(setup.selected_payload_name, "p2")
        self.assertIsNotNone(setup.payload_combo)
        self.assertIsNone(setup.payload_calculator_button)

        setup.payload_combo.model.get_item_value_model().set_value(1)
        self.assertEqual(setup.selected_payload_name, "p1")
        setup.payload_combo.model.get_item_value_model().set_value(0)
        self.assertIsNone(setup.selected_payload_name)
        self.assertEqual(self._changes, ["p1", None])

    async def test_store_failure_leaves_the_row_empty(self):
        setup = await self._build(AsyncMock(side_effect=ApiException(status=500)))

        self.assertEqual(setup.payload_names, [])
        self.assertIsNone(setup.payload_combo)
        # The stored name is kept for planning even though the list is empty.
        self.assertEqual(setup.selected_payload_name, "p2")

    async def test_without_payloads_the_row_offers_the_payload_calculator(self):
        setup = await self._build(AsyncMock(return_value=[]))

        self.assertIsNone(setup.payload_combo)
        self.assertIsNotNone(setup.payload_calculator_button)
        self.assertEqual(
            setup.payload_calculator_button.text, "Open Payload Calculator"
        )


class TestMotionGroupSetupRoutineEntries(omni.kit.test.AsyncTestCase):
    """The routine's own entries stand beside the stored ones of the same name."""

    async def test_a_segment_scene_copy_is_offered_and_sent(self):
        setup = MotionGroupSetup()
        own = RoutineCollisionSetup(name="empty gripper", setup={"colliders": {}})
        transfer = RoutineCollisionSetup(name="with part", setup={"colliders": {}})
        setup.set_routine_entries(own, None, [transfer])

        self.assertEqual(
            [routine_entry_label("empty gripper"), routine_entry_label("with part")],
            setup.collision_choices(),
        )
        self.assertEqual(
            ["with part"],
            list(setup.collision_setups_override(routine_entry_label("with part"))),
        )
        self.assertEqual([transfer], setup.segment_collision_setups)

    async def test_the_copy_is_used_only_while_its_label_is_selected(self):
        setup = MotionGroupSetup()
        own_scene = RoutineCollisionSetup(name="safety", setup={"colliders": {}})
        setup.set_routine_entries(own_scene, {"name": "gripper", "payload": 2.5})

        setup.set_collision_setup("safety")
        setup.set_payload_name("gripper")
        self.assertIsNone(setup.collision_setups_override())
        self.assertIsNone(setup.collision_setup_to_save())
        self.assertIsNone(setup.payload_to_save())

        setup.set_collision_setup(routine_entry_label("safety"))
        setup.set_payload_name(routine_entry_label("gripper"))
        self.assertEqual(list(setup.collision_setups_override()), ["safety"])
        self.assertEqual(setup.collision_setup_to_save(), own_scene)
        self.assertEqual(setup.payload_to_save()["payload"], 2.5)
