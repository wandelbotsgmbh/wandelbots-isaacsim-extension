"""Unit tests for CommandRoutinePlannerStore persistence."""

from __future__ import annotations

import json
import os
import tempfile
from unittest.mock import patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    PoseConfig,
    CommandRoutinePlannerConfig,
    CommandRoutinePlannerStore,
    migrate_blending_dict,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    RoutineCollisionSetup,
    routine_entry_label,
)


class TestCommandRoutinePlannerStore(omni.kit.test.AsyncTestCase):
    """The store reads and writes a JSON file of its own, here in a temporary folder."""

    async def setUp(self):
        self._folder = tempfile.TemporaryDirectory()
        self._file_path = os.path.join(self._folder.name, "store.json")
        self._data_file = patch(
            "wandelbots.omni.utils.database.get_or_create_data_file",
            return_value=self._file_path,
        )
        self._data_file.start()

    async def tearDown(self):
        self._data_file.stop()
        self._folder.cleanup()

    def _store_with(self, data: dict) -> CommandRoutinePlannerStore:
        with open(self._file_path, "w", encoding="utf-8") as file:
            json.dump(data, file)
        return CommandRoutinePlannerStore()

    async def test_saved_configs_are_loaded_again(self):
        configs = [
            CommandRoutinePlannerConfig(
                name="skill_1",
                robot_prim_path="/World/robot",
                poses=[PoseConfig(prim_path="/World/p0")],
            ),
            CommandRoutinePlannerConfig(name="skill_2"),
        ]

        CommandRoutinePlannerStore().save_configs(configs)

        loaded = CommandRoutinePlannerStore().load_configs()
        self.assertEqual(["skill_1", "skill_2"], [config.name for config in loaded])
        self.assertEqual("/World/robot", loaded[0].robot_prim_path)

    async def test_an_older_entry_is_loaded(self):
        store = self._store_with(
            {
                "skills": [
                    {
                        "name": "loaded_skill",
                        "robot_prim_path": "/World/ur10e",
                        "tcp_name": "flange",
                        "poses": [
                            {
                                "prim_path": "/World/p0",
                                "joint_configs": [[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]],
                            }
                        ],
                        "tcp_velocity": 300.0,
                    }
                ]
            }
        )

        configs = store.load_configs()

        self.assertEqual(len(configs), 1)
        self.assertEqual(configs[0].name, "loaded_skill")
        # A pre-upgrade entry: its TCP velocity becomes a global limit.
        self.assertEqual(configs[0].global_limits, {"velocity": 300.0})
        self.assertEqual(len(configs[0].poses), 1)
        self.assertEqual(configs[0].poses[0].prim_path, "/World/p0")

    async def test_a_corrupt_entry_is_skipped(self):
        store = self._store_with(
            {
                "skills": [
                    {"name": "valid_skill"},
                    # No name: the entry does not validate.
                    {"invalid": "missing_name_field"},
                    {"name": "another_valid"},
                ]
            }
        )

        configs = store.load_configs()

        self.assertEqual(
            ["valid_skill", "another_valid"], [config.name for config in configs]
        )

    async def test_a_missing_file_gives_no_configs(self):
        self.assertEqual([], CommandRoutinePlannerStore().load_configs())

    async def test_the_older_sections_key_is_read(self):
        store = self._store_with({"sections": [{"name": "legacy_skill", "poses": []}]})

        configs = store.load_configs()

        self.assertEqual(["legacy_skill"], [config.name for config in configs])

    async def test_a_config_comes_back_as_it_was_saved(self):
        original = [
            CommandRoutinePlannerConfig(
                name="roundtrip",
                global_limits={"velocity": 123.4},
                poses=[
                    PoseConfig(
                        prim_path="/World/p",
                        motion_type="PathLine",
                        joint_configs=[[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]],
                    )
                ],
            )
        ]

        CommandRoutinePlannerStore().save_configs(original)

        loaded = CommandRoutinePlannerStore().load_configs()
        self.assertEqual(len(loaded), 1)
        self.assertEqual(loaded[0].name, "roundtrip")
        self.assertAlmostEqual(loaded[0].global_limits["velocity"], 123.4)
        self.assertEqual(loaded[0].poses[0].motion_type, "PathLine")


class TestBlendingMigration(omni.kit.test.AsyncTestCase):
    """Blending dicts saved before the client required the `blending_name`
    discriminator must be backfilled so they still deserialize."""

    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_legacy_auto_dict_gets_discriminator(self):
        self.assertEqual(
            migrate_blending_dict({"min_velocity_in_percent": 42}),
            {"min_velocity_in_percent": 42, "blending_name": "BlendingAuto"},
        )

    async def test_legacy_position_dict_gets_discriminator(self):
        migrated = migrate_blending_dict(
            {"position_zone_radius": 10.0, "space": "CARTESIAN"}
        )
        self.assertEqual(migrated["blending_name"], "BlendingPosition")

    async def test_current_dict_and_none_pass_through(self):
        current = {"min_velocity_in_percent": 42, "blending_name": "BlendingAuto"}
        self.assertIs(migrate_blending_dict(current), current)
        self.assertIsNone(migrate_blending_dict(None))

    async def test_client_requires_discriminator(self):
        """Pins the client behavior that motivates the migration. If this ever
        fails, from_dict has been relaxed and the migration can be retired."""
        with self.assertRaises(ValueError):
            wb_v2_models.MotionCommandBlending.from_dict(
                {"min_velocity_in_percent": 42}
            )

    async def test_migrated_dicts_deserialize_via_client(self):
        auto = wb_v2_models.MotionCommandBlending.from_dict(
            migrate_blending_dict({"min_velocity_in_percent": 42})
        )
        self.assertIsInstance(auto.actual_instance, wb_v2_models.BlendingAuto)
        self.assertEqual(auto.actual_instance.min_velocity_in_percent, 42)

        pos = wb_v2_models.MotionCommandBlending.from_dict(
            migrate_blending_dict(
                {"position_zone_radius": 10.0, "position_zone_percentage": 50}
            )
        )
        self.assertIsInstance(pos.actual_instance, wb_v2_models.BlendingPosition)
        self.assertAlmostEqual(pos.actual_instance.position_zone_radius, 10.0)

    async def test_config_models_migrate_on_validation(self):
        """Pre-upgrade configs are normalized at ingestion, so a save/store
        cycle persists the migrated form."""
        config = CommandRoutinePlannerConfig(
            name="legacy",
            global_blending={"min_velocity_in_percent": 30},
            poses=[
                PoseConfig(
                    prim_path="/World/p0",
                    blending={"position_zone_radius": 5.0},
                )
            ],
        )
        self.assertEqual(config.global_blending["blending_name"], "BlendingAuto")
        self.assertEqual(config.poses[0].blending["blending_name"], "BlendingPosition")
        dumped = config.model_dump()
        self.assertEqual(
            dumped["commands"][0]["blending"]["blending_name"], "BlendingPosition"
        )


class TestRoutineOwnEntries(omni.kit.test.AsyncTestCase):
    """A routine's own collision setup and payload count while their label is selected."""

    @staticmethod
    def _config(**selection) -> CommandRoutinePlannerConfig:
        return CommandRoutinePlannerConfig(
            name="Weld seam",
            routine_collision_setup=RoutineCollisionSetup(
                name="safety", setup={"colliders": {}}
            ),
            routine_payload={"name": "gripper", "payload": 2.5},
            **selection,
        )

    async def test_a_stored_entry_of_the_same_name_is_not_the_copy(self):
        config = self._config(collision_setup="safety", payload_name="gripper")
        self.assertIsNone(config.selected_collision_setup_copy())
        self.assertIsNone(config.selected_payload_copy())

    async def test_the_copy_counts_while_its_label_is_selected(self):
        config = self._config(
            collision_setup=routine_entry_label("safety"),
            payload_name=routine_entry_label("gripper"),
        )
        self.assertEqual(config.selected_collision_setup_copy().name, "safety")
        self.assertEqual(config.selected_payload_copy()["payload"], 2.5)
        self.assertEqual(routine_entry_label("safety"), "safety (dataset import)")
