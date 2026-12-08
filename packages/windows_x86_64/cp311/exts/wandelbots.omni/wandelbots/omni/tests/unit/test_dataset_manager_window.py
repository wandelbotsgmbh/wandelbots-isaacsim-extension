"""The Dataset Exchange window against a fake NOVA instance."""

from __future__ import annotations

import asyncio
import gc
from types import SimpleNamespace

from unittest.mock import patch

import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
from wandelbots_api_client.v2.models import CommandRoutine

import wandelbots.omni.ui.tool.dataset_manager.dataset_manager_controller as controller_module
from wandelbots.omni.ui.tool.dataset_manager.merge_dialog import MergeDialog
from wandelbots.omni.ui.tool.dataset_manager.dataset_manager_window import (
    DatasetManagerSubscription,
    DatasetManagerWindow,
    frames_at,
    in_ticked_frames,
    routines_left_out,
    NOTHING_TICKED,
    routines_missing_poses,
)
from wandelbots.omni.core.teaching_datasets import PoseSource, PrimFrame
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.dataset_manager.export_service import CollectedPoses
import wandelbots.omni.ui.tool.dataset_manager.dataset_manager_window as dataset_manager_window_module
from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    LocalRoutine,
    source_routine_name,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    PoseConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    new_routine_path,
    write_routine,
)
from wandelbots.omni.ui.widgets import PrimPicker, PrimPickerDialogProperties

from wandelbots.omni.tests.unit.pose_window_doubles import (
    WindowTest,
    dataset_item,
    full_dataset,
)
from wandelbots.omni.tests.unit.test_fixtures import settle
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    COMMAND_ROUTINE_SINGLE_TCP,
    fixture,
)
from wandelbots.omni.ui.tool.dataset_manager.pose_preview_tree import (
    PosePreviewTree,
    PreviewNode,
    cascade_ticks,
    walk_nodes,
)


class TestRoutinesLeftOut(omni.kit.test.AsyncTestCase):
    """An upload can drop a routine it cannot build; the window names it."""

    def _uploaded(self, *routine_names: str):
        return full_dataset("cell").model_copy(
            update={
                "command_routines": [
                    SimpleNamespace(name=name) for name in routine_names
                ]
            }
        )

    async def test_a_routine_the_version_holds_is_not_left_out(self):
        self.assertEqual(
            [], routines_left_out(["Weld"], self._uploaded("Weld #1", "Weld #2"))
        )

    async def test_a_routine_the_version_lacks_is_left_out(self):
        self.assertEqual(
            ["Pick and place"],
            routines_left_out(["Weld", "Pick and place"], self._uploaded("Weld")),
        )

    async def test_a_routine_whose_name_starts_another_is_left_out(self):
        self.assertEqual(
            ["Pick"], routines_left_out(["Pick"], self._uploaded("Pickup"))
        )


class TestUploadTarget(WindowTest):
    def _ready_window(self, cell="cell-a"):
        window = self.make_window(cell)
        window.new_dataset_id = "Fresh"
        window.refresh_preview()
        return window

    async def test_an_upload_goes_to_the_cell_selected_when_it_started(self):
        # The cell changes while the postures are still being resolved.
        self.nova.gates["postures"] = asyncio.Event()
        window = self._ready_window("cell-a")

        window.publish()
        await settle()
        window.controller.selected_cell = "cell-b"
        self.nova.gates["postures"].set()
        await settle()

        self.assertEqual([("cell-a", "fresh")], self.nova.published)

    async def test_a_second_click_while_an_upload_runs_starts_no_second_upload(self):
        self.nova.gates["publish"] = asyncio.Event()
        window = self._ready_window()

        window.publish()
        window.publish()
        await settle()
        self.nova.gates["publish"].set()
        await settle()

        self.assertEqual(1, len(self.nova.published))
        self.assertIn("An upload is still running.", self.notified())

    async def test_the_next_upload_can_start_once_the_last_one_is_done(self):
        window = self._ready_window()

        window.publish()
        await settle()
        window.publish()
        await settle()

        self.assertEqual(2, len(self.nova.published))


class TestPublishAsNew(WindowTest):
    def _window_for(self, dataset_id):
        window = self.make_window()
        window.new_dataset_id = dataset_id
        window.refresh_preview()
        return window

    async def test_a_new_dataset_does_not_replace_one_with_the_same_identifier(self):
        self.nova.latest["cell-a"] = [dataset_item("example")]
        window = self._window_for("Example")

        window.publish()
        await settle()

        self.assertEqual([], self.nova.published)
        self.assertTrue(any("already exists" in text for text in self.notified()))

    async def test_ids_that_fold_to_one_id_collide_too(self):
        self.nova.latest["cell-a"] = [dataset_item("my-cell")]
        window = self._window_for("My  Cell!")

        window.publish()
        await settle()

        self.assertEqual([], self.nova.published)

    async def test_an_id_nobody_uses_is_published_as_a_new_dataset(self):
        self.nova.latest["cell-a"] = [dataset_item("example")]
        window = self._window_for("Brand new")

        window.publish()
        await settle()

        self.assertEqual([("cell-a", "brand-new")], self.nova.published)

    async def test_an_existing_dataset_picked_explicitly_gets_a_new_version(self):
        self.nova.latest["cell-a"] = [dataset_item("example")]
        window = self.make_window()
        await window.controller.fetch_datasets()
        window.choose_export_target(1)
        window.refresh_preview()
        await settle()

        window.publish()
        await settle()

        self.assertEqual([("cell-a", "example")], self.nova.published)


class TestRevisionAnswers(WindowTest):
    async def _window(self):
        self.nova.latest["cell-a"] = [dataset_item("a", 2), dataset_item("b", 1)]
        self.nova.revisions["a"] = [dataset_item("a", 1), dataset_item("a", 2)]
        self.nova.revisions["b"] = [dataset_item("b", 1)]
        window = self.make_window()
        await window.controller.fetch_datasets()
        return window

    async def test_a_late_answer_for_the_dataset_left_behind_is_ignored(self):
        window = await self._window()
        self.nova.gates["revisions:a"] = asyncio.Event()

        window.choose_import_dataset(1)
        window.choose_import_dataset(2)
        await settle()
        self.nova.gates["revisions:a"].set()
        await settle()

        self.assertEqual(["b"], [item.dataset for item in window.controller.revisions])
        self.assertEqual("b", window.selected_import_revision().dataset)

    async def test_the_old_versions_are_gone_the_moment_another_dataset_is_picked(self):
        window = await self._window()
        window.choose_import_dataset(1)
        await settle()
        self.assertEqual(2, len(window.controller.revisions))
        self.nova.gates["revisions:b"] = asyncio.Event()

        window.choose_import_dataset(2)

        self.assertEqual([], window.controller.revisions)
        self.assertIsNone(window.selected_import_revision())

    async def test_the_newest_version_is_selected_once_the_answer_arrives(self):
        window = await self._window()

        window.choose_import_dataset(1)
        await settle()

        self.assertEqual(2, window.selected_import_revision().revision)


class TestRefreshAll(WindowTest):
    """The one refresh button reads everything again and keeps what is selected."""

    async def _window(self):
        self.nova.latest["cell-a"] = [dataset_item("a", 2), dataset_item("b", 1)]
        self.nova.revisions["a"] = [dataset_item("a", 1), dataset_item("a", 2)]
        window = self.make_window()
        await window.controller.fetch_datasets()
        return window

    async def test_the_newest_version_moves_on_to_one_published_since(self):
        window = await self._window()
        window.choose_import_dataset(1)
        await settle()
        self.nova.revisions["a"].append(dataset_item("a", 3))

        window.refresh_all()
        await settle()

        self.assertEqual("a", window.selected_import_revision().dataset)
        self.assertEqual(3, window.selected_import_revision().revision)

    async def test_an_older_version_stays_selected(self):
        window = await self._window()
        window.choose_import_dataset(1)
        await settle()
        window.choose_import_revision(0)
        self.nova.revisions["a"].append(dataset_item("a", 3))

        window.refresh_all()
        await settle()

        self.assertEqual(1, window.selected_import_revision().revision)

    async def test_the_selection_follows_the_dataset_id_when_the_list_changes(self):
        window = await self._window()
        window.choose_export_target(2)
        self.nova.latest["cell-a"].insert(0, dataset_item("new", 1))

        window.refresh_all()
        await settle()

        self.assertEqual("b", window.export_target_dataset().dataset)

    async def test_an_instance_and_a_cell_still_listed_stay_selected(self):
        window = await self._window()

        window.refresh_all()
        await settle()

        self.assertEqual("nova.example", window.controller.selected_instance.host)
        self.assertEqual("cell-a", window.controller.selected_cell)

    async def test_a_cell_that_is_gone_is_no_longer_selected(self):
        window = await self._window()
        self.cells = ["cell-b"]

        window.refresh_all()
        await settle()

        self.assertIsNone(window.controller.selected_cell)
        self.assertEqual([], window.controller.datasets)


def _routine() -> CommandRoutine:
    return CommandRoutine.model_validate(fixture(COMMAND_ROUTINE_SINGLE_TCP))


def _on_stage(configs) -> list[LocalRoutine]:
    """*configs* stored on the open stage, where an upload reads them again."""
    stage = omni.usd.get_context().get_stage()
    stage.SetDefaultPrim(stage.DefinePrim("/World", "Xform"))
    stored = []
    for config in configs:
        prim_path = new_routine_path(stage, config.name)
        write_routine(None, prim_path, config)
        stored.append(LocalRoutine(prim_path, config))
    return stored


class TestRenamedRoutineReplacesItsOldName(WindowTest):
    """A stage routine renamed after its export replaces the routine published under
    its old name instead of being published beside it."""

    async def _window_with_renamed_routine(self):
        await omni.usd.get_context().new_stage_async()
        published = _routine()
        (renamed,) = _on_stage(
            [
                CommandRoutinePlannerConfig(
                    name="Renamed", former_names=[source_routine_name(published)]
                )
            ]
        )
        self.nova.latest["cell-a"] = [dataset_item("welding-cell", 2)]
        self.nova.documents["welding-cell"] = full_dataset(
            "welding-cell", 2, routines=(published,)
        )
        window = self.make_window()
        await window.controller.fetch_datasets()
        window.choose_export_target(1)
        with patch.object(
            dataset_manager_window_module,
            "read_stage_routines",
            lambda _stage: ([renamed], []),
        ):
            window.refresh_preview()
            await settle()
        return window, published

    async def test_the_export_offers_the_stage_routine_and_not_the_old_one(self):
        window, _ = await self._window_with_renamed_routine()

        offered = window.routines_tree.included("routine")

        self.assertEqual(
            ["Renamed"],
            [r.config.name for r in offered if isinstance(r, LocalRoutine)],
        )
        self.assertFalse(any(isinstance(r, CommandRoutine) for r in offered))

    async def test_the_publish_keeps_no_routine_of_the_old_name(self):
        window, published = await self._window_with_renamed_routine()

        window.publish()
        await settle()

        self.assertEqual([{published.command_routine}], self.nova.dropped)

    async def test_an_unticked_stage_routine_keeps_no_routine_of_its_name(self):
        window, published = await self._window_with_renamed_routine()
        window.routines_tree.roots[0].check_model.set_value(False)

        window.publish()
        await settle()

        self.assertEqual([{published.command_routine}], self.nova.dropped)


class TestExportKeepsOnlyTickedDatasetRoutines(WindowTest):
    """A new version holds no routine of the dataset that was unticked. A routine the
    preview did not show, such as one a colleague published since, is kept."""

    async def _window(self):
        # A test before may have closed the stage the preview reads units from.
        await omni.usd.get_context().new_stage_async()
        self.nova.latest["cell-a"] = [dataset_item("welding-cell", 2)]
        self.nova.documents["welding-cell"] = full_dataset(
            "welding-cell", 2, routines=(_routine(),)
        )
        window = self.make_window()
        await window.controller.fetch_datasets()
        window.choose_export_target(1)
        with patch.object(
            dataset_manager_window_module,
            "read_stage_routines",
            lambda _stage: ([], []),
        ):
            window.refresh_preview()
            await settle()
        return window

    async def test_a_ticked_dataset_routine_is_kept(self):
        window = await self._window()

        window.publish()
        await settle()

        self.assertEqual([set()], self.nova.dropped)

    async def test_an_unticked_dataset_routine_is_not_kept(self):
        window = await self._window()
        window.routines_tree.roots[0].check_model.set_value(False)

        window.publish()
        await settle()

        self.assertEqual([{_routine().command_routine}], self.nova.dropped)


_CELL_FRAME = PrimFrame("/World/cell", "cell", WSPose(pose=[0.0] * 6))


def _two_poses() -> CollectedPoses:
    return CollectedPoses(
        [
            PoseSource(
                prim_path=path,
                name=path.rsplit("/", 1)[-1],
                world_pose=WSPose(pose=[0.0] * 6),
                frame_prim=_CELL_FRAME,
            )
            for path in ("/World/pick", "/World/place")
        ]
    )


def _pick_routine() -> LocalRoutine:
    return LocalRoutine(
        "/WandelbotsNOVA/CommandRoutines/Pick",
        CommandRoutinePlannerConfig(
            name="Pick", commands=[PoseConfig(prim_path="/World/pick")]
        ),
    )


def _pose_row(window, prim_path):
    return next(
        node
        for node in walk_nodes(window.poses_tree.roots)
        if node.prim_path == prim_path
    )


class TestExportSelection(WindowTest):
    """Only the ticked poses and routines are uploaded, and nothing ticked is refused."""

    async def _window(self, routines=()):
        # A test before may have closed the stage the preview reads units from.
        await omni.usd.get_context().new_stage_async()
        stored = _on_stage(routine.config for routine in routines)
        window = self.make_window()
        window.new_dataset_id = "Picked"
        with (
            patch.object(
                dataset_manager_window_module, "collect_pose_sources", _two_poses
            ),
            patch.object(
                dataset_manager_window_module,
                "read_stage_routines",
                lambda _stage: (stored, []),
            ),
        ):
            window.refresh_preview()
            await settle()
        return window

    async def _publish(self, window):
        with patch.object(
            dataset_manager_window_module, "collect_pose_sources", _two_poses
        ):
            window.publish()
            await settle()

    async def test_a_cleared_pose_is_not_uploaded(self):
        window = await self._window()
        _pose_row(window, "/World/place").check_model.set_value(False)

        await self._publish(window)

        self.assertEqual([["/World/pick"]], self.nova.published_poses)

    async def test_a_pose_ticked_again_under_a_cleared_frame_is_uploaded(self):
        window = await self._window()
        window.poses_tree.roots[0].check_model.set_value(False)
        _pose_row(window, "/World/place").check_model.set_value(True)

        await self._publish(window)

        self.assertEqual([["/World/place"]], self.nova.published_poses)

    async def test_a_frame_ticked_without_its_poses_is_uploaded(self):
        window = await self._window()
        for path in ("/World/pick", "/World/place"):
            _pose_row(window, path).check_model.set_value(False)

        await self._publish(window)

        self.assertEqual([[]], self.nova.published_poses)
        self.assertEqual([["/World/cell"]], self.nova.published_frames)

    async def test_nothing_ticked_uploads_nothing(self):
        window = await self._window()
        window.poses_tree.roots[0].check_model.set_value(False)

        await self._publish(window)

        self.assertEqual([], self.nova.published)
        self.assertIn(NOTHING_TICKED, self.notified())

    async def test_ticking_a_routine_ticks_its_poses(self):
        window = await self._window(routines=[_pick_routine()])
        routine_row = window.routines_tree.roots[0]
        routine_row.check_model.set_value(False)
        window.poses_tree.roots[0].check_model.set_value(False)

        routine_row.check_model.set_value(True)

        self.assertEqual(
            ["/World/pick"],
            [source.prim_path for source in window.poses_tree.ticked("pose")],
        )

    async def test_a_routine_without_its_ticked_poses_is_not_uploaded(self):
        window = await self._window(routines=[_pick_routine()])
        _pose_row(window, "/World/pick").check_model.set_value(False)

        await self._publish(window)

        self.assertEqual([], self.nova.published)
        self.assertTrue(any("'Pick'" in text for text in self.notified()))

    async def test_a_target_that_is_not_loaded_stops_the_upload(self):
        window = await self._window()
        window._export_target = None
        with patch.object(
            window, "export_target_dataset", return_value=SimpleNamespace(dataset="d")
        ):
            await self._publish(window)

        self.assertEqual([], self.nova.published)
        self.assertTrue(any("not loaded" in text for text in self.notified()))

    async def test_a_routine_renamed_since_the_preview_stops_the_upload(self):
        window = await self._window(routines=[_pick_routine()])
        (offered,) = [
            routine
            for routine in window.routines_tree.included("routine")
            if isinstance(routine, LocalRoutine)
        ]
        renamed = offered.config.model_copy(update={"name": "Pick left"})
        write_routine(
            offered.location, "/WandelbotsNOVA/CommandRoutines/Pick_left", renamed
        )

        await self._publish(window)

        self.assertEqual([], self.nova.published)
        self.assertTrue(
            any(
                "Routine(s) Pick changed since the preview was read" in text
                for text in self.notified()
            )
        )


class TestRoutinesMissingPoses(omni.kit.test.AsyncTestCase):
    async def test_a_routine_pose_left_unticked_is_named(self):
        self.assertEqual(
            {"Pick": ["/World/pick"]},
            routines_missing_poses([_pick_routine()], {"/World/pick"}, set()),
        )

    async def test_a_routine_pose_not_on_the_stage_does_not_count(self):
        self.assertEqual({}, routines_missing_poses([_pick_routine()], set(), set()))


_WORLD_FRAME = PrimFrame("/World", "World", WSPose(pose=[0.0] * 6))
_IMPORT_FRAME = PrimFrame(
    "/World/chris_ds_v1",
    "chris_ds_v1",
    WSPose(pose=[100.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    parent_frame_path="/World",
    parent_frame=_WORLD_FRAME,
)
_POSES_FRAME = PrimFrame(
    "/World/chris_ds_v1/poses",
    "poses",
    WSPose(pose=[150.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    parent_frame_path="/World/chris_ds_v1",
    parent_frame=_IMPORT_FRAME,
)


def _imported_pose() -> PoseSource:
    """A pose a dataset import placed in its frame 'poses'."""
    return PoseSource(
        prim_path="/World/chris_ds_v1/poses/Home",
        name="Home",
        world_pose=WSPose(pose=[150.0, 0.0, 300.0, 0.0, 0.0, 0.0]),
        frame_prim=_POSES_FRAME,
        dataset_frame="poses",
        dataset_frame_world_pose=_POSES_FRAME.world_pose,
    )


class TestTickedFrames(omni.kit.test.AsyncTestCase):
    """Only ticked frames are exported; what sits below a cleared one moves up."""

    async def test_a_cleared_frame_is_left_out_of_the_pose_s_chain(self):
        (source,) = in_ticked_frames(
            [_imported_pose()], {"/World", "/World/chris_ds_v1/poses"}
        )

        self.assertEqual("/World/chris_ds_v1/poses", source.frame_prim.prim_path)
        self.assertEqual("/World", source.frame_prim.parent_frame_path)
        # Its imported frame chain held the cleared frame, so it is not kept either.
        self.assertIsNone(source.dataset_frame)
        self.assertEqual(
            ["/World", "/World/chris_ds_v1/poses"],
            sorted(
                frame.prim_path
                for frame in frames_at([source], {"/World", "/World/chris_ds_v1/poses"})
            ),
        )

    async def test_with_every_frame_ticked_an_imported_pose_keeps_its_frame(self):
        pose = _imported_pose()

        (source,) = in_ticked_frames(
            [pose], {"/World", "/World/chris_ds_v1", "/World/chris_ds_v1/poses"}
        )

        self.assertIs(pose, source)


class TestPreviewChoices(WindowTest):
    """What the user cleared stays cleared while requests complete behind it."""

    def _clear_the_world_frame(self, window):
        window.poses_tree.roots[0].check_model.set_value(False)

    async def test_a_cleared_frame_stays_cleared_when_the_postures_arrive(self):
        self.nova.gates["postures"] = asyncio.Event()
        window = self.make_window()
        window.refresh_preview()
        await settle()
        self.assertEqual(1, len(window.poses_tree.included("pose")))

        self._clear_the_world_frame(window)
        self.nova.gates["postures"].set()
        await settle()

        self.assertEqual([], window.poses_tree.included("pose"))

    async def test_a_cleared_frame_stays_cleared_when_the_preview_is_read_again(self):
        window = self.make_window()
        window.refresh_preview()
        self._clear_the_world_frame(window)

        window.refresh_preview()
        await settle()

        self.assertEqual([], window.poses_tree.included("pose"))

    async def _window_on_dataset(self, *names):
        self.nova.latest["cell-a"] = [dataset_item(name, 2) for name in names]
        for name in names:
            self.nova.documents[name] = full_dataset(name, 2, routines=(_routine(),))
        window = self.make_window()
        await window.controller.fetch_datasets()
        window.choose_export_target(1)
        window.refresh_preview()
        await settle()
        return window

    async def test_a_cleared_routine_stays_cleared_for_the_same_dataset(self):
        window = await self._window_on_dataset("welding-cell")
        self.assertEqual(1, len(window.routines_tree.included("routine")))

        window.routines_tree.roots[0].check_model.set_value(False)
        window.refresh_preview()
        await settle()

        self.assertEqual([], window.routines_tree.included("routine"))

    async def test_a_cleared_routine_stays_cleared_through_overlapping_refreshes(self):
        window = await self._window_on_dataset("welding-cell")
        window.routines_tree.roots[0].check_model.set_value(False)
        self.nova.gates["get:welding-cell"] = asyncio.Event()

        # Both refreshes ask for the dataset before either answer arrives.
        window.refresh_preview()
        await settle()
        window.refresh_preview()
        await settle()
        self.nova.gates["get:welding-cell"].set()
        await settle()

        self.assertEqual([], window.routines_tree.included("routine"))

    async def test_the_same_dataset_in_another_cell_starts_with_its_routines_ticked(
        self,
    ):
        window = await self._window_on_dataset("welding-cell")
        window.routines_tree.roots[0].check_model.set_value(False)
        self.nova.latest["cell-b"] = [dataset_item("welding-cell", 2)]

        window.controller.selected_cell = "cell-b"
        await window.controller.fetch_datasets()
        window.choose_export_target(1)
        window.refresh_preview()
        await settle()

        self.assertEqual(1, len(window.routines_tree.included("routine")))

    async def test_another_dataset_starts_with_all_its_routines_ticked(self):
        window = await self._window_on_dataset("welding-cell", "scratch-poses")
        window.routines_tree.roots[0].check_model.set_value(False)

        window.choose_export_target(2)
        window.refresh_preview()
        await settle()

        self.assertEqual(1, len(window.routines_tree.included("routine")))

    async def _window_importing(self):
        self.nova.latest["cell-a"] = [dataset_item("a", 2)]
        self.nova.revisions["a"] = [dataset_item("a", 1), dataset_item("a", 2)]
        self.nova.documents["a"] = full_dataset("a", 2, routines=(_routine(),))
        window = self.make_window()
        await window.controller.fetch_datasets()
        window.choose_import_dataset(1)
        await settle()
        window.choose_import_revision(1)
        await settle()
        return window

    async def test_a_cleared_routine_stays_cleared_when_the_same_version_is_read_again(
        self,
    ):
        window = await self._window_importing()
        window.routines_tree.roots[0].check_model.set_value(False)

        window.choose_import_revision(1)
        await settle()

        self.assertEqual([], window.routines_tree.included("routine"))

    async def test_another_version_starts_with_every_routine_ticked(self):
        window = await self._window_importing()
        window.routines_tree.roots[0].check_model.set_value(False)

        window.choose_import_revision(0)
        await settle()

        self.assertEqual(1, len(window.routines_tree.included("routine")))


class TestPreviewTreeChoices(omni.kit.test.AsyncTestCase):
    def _nodes(self):
        first = PreviewNode("frame", "first", checkable=True, prim_path="/World/first")
        first.children = [PreviewNode("pose", "p0", prim_path="/World/first/p0")]
        second = PreviewNode(
            "frame", "second", checkable=True, prim_path="/World/second"
        )
        cascade_ticks(first)
        cascade_ticks(second)
        return [first, second]

    async def test_new_nodes_take_over_what_was_cleared_for_the_same_rows(self):
        tree = PosePreviewTree()
        tree.set_nodes(self._nodes())
        tree.roots[0].check_model.set_value(False)

        tree.set_nodes(self._nodes(), keep_choices=True)

        self.assertEqual([False, True], [node.checked for node in tree.roots])

    async def test_without_asking_for_it_every_row_starts_ticked(self):
        tree = PosePreviewTree()
        tree.set_nodes(self._nodes())
        tree.roots[0].check_model.set_value(False)

        tree.set_nodes(self._nodes())

        self.assertEqual([True, True], [node.checked for node in tree.roots])

    async def test_a_row_ticked_again_under_a_cleared_one_stays_ticked(self):
        nodes = self._nodes()
        nodes[0].children = [
            PreviewNode("frame", "inner", checkable=True, prim_path="/World/inner")
        ]
        cascade_ticks(nodes[0])
        tree = PosePreviewTree()
        tree.set_nodes(nodes)
        nodes[0].check_model.set_value(False)
        nodes[0].children[0].check_model.set_value(True)

        fresh = self._nodes()
        fresh[0].children = [
            PreviewNode("frame", "inner", checkable=True, prim_path="/World/inner")
        ]
        cascade_ticks(fresh[0])
        tree.set_nodes(fresh, keep_choices=True)

        self.assertFalse(tree.roots[0].checked)
        self.assertTrue(tree.roots[0].children[0].checked)

    async def test_rows_that_are_new_start_ticked(self):
        tree = PosePreviewTree()
        tree.set_nodes(self._nodes()[:1])
        tree.roots[0].check_model.set_value(False)

        tree.set_nodes(self._nodes(), keep_choices=True)

        self.assertEqual([False, True], [node.checked for node in tree.roots])


class TestSubscriptionTeardown(omni.kit.test.AsyncTestCase):
    async def test_dropping_the_subscription_destroys_the_window(self):
        """A reload only drops the subscription; the old window must not linger."""
        window = DatasetManagerWindow()
        window.setup()
        self.assertIsNotNone(window.window)
        subscription = DatasetManagerSubscription(window=window, menu_subscriptions=[])

        del subscription
        gc.collect()

        self.assertIsNone(window.window)


class TestWorkStopsWithTheWindow(WindowTest):
    """Nothing the window started writes to NOVA once the window is gone."""

    def _window_publishing_while_nova_waits(self):
        # The upload waits for the list of datasets that tells whether the ID is free.
        self.nova.gates["latest"] = asyncio.Event()
        window = self.make_window()
        window.new_dataset_id = "Fresh"
        window.refresh_preview()
        window.publish()
        return window

    async def test_an_upload_does_not_publish_after_the_window_closes(self):
        window = self._window_publishing_while_nova_waits()
        await settle()

        window.close()
        self.nova.gates["latest"].set()
        await settle()

        self.assertEqual([], self.nova.published)

    async def test_an_upload_does_not_publish_after_the_title_bar_closes_it(self):
        window = self._window_publishing_while_nova_waits()
        window.setup()
        await settle()

        window.window.visible = False
        self.nova.gates["latest"].set()
        await settle()

        self.assertEqual([], self.nova.published)

    async def test_a_reopened_window_can_publish_again(self):
        window = self._window_publishing_while_nova_waits()
        window.setup()
        await settle()
        window.window.visible = False
        self.nova.gates["latest"].set()
        await settle()

        window.window.visible = True
        window.publish()
        await settle()

        self.assertEqual([("cell-a", "fresh")], self.nova.published)

    async def test_an_upload_closed_before_it_started_does_not_block_the_next(self):
        window = self.make_window()
        window.new_dataset_id = "Fresh"
        window.refresh_preview()
        window.setup()
        window.publish()
        window.window.visible = False
        await settle()

        window.window.visible = True
        window.publish()
        await settle()

        self.assertEqual([("cell-a", "fresh")], self.nova.published)
        self.assertNotIn("An upload is still running.", self.notified())


class TestParentPickerOnRebuild(WindowTest):
    """The form is rebuilt when a dataset's versions arrive, maybe while the Parent
    selection window is open."""

    async def setUp(self):
        await super().setUp()
        await omni.usd.get_context().new_stage_async()
        self.nova.latest["cell-a"] = [dataset_item("a", 1)]
        self.nova.revisions["a"] = [dataset_item("a", 1)]
        # Drawing the window lists the instances; none keeps the one the test picked.
        instances_api = controller_module.get_instances_api()
        instances_api.get_cloud_instances.return_value = {}
        instances_api.get_custom_instances.return_value = []

    async def tearDown(self):
        await super().tearDown()
        await omni.usd.get_context().new_stage_async()

    async def _drawn(self) -> None:
        # The form is built when the window draws, not when it is asked to rebuild.
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()

    async def test_a_rebuild_closes_the_parent_selection_it_replaces(self):
        window = self.make_window()
        window.setup()
        window.build_ui()
        window.set_mode("import")
        await window.controller.fetch_datasets()
        self.nova.gates["revisions:a"] = asyncio.Event()
        window.choose_import_dataset(1)
        await self._drawn()
        window.pick_import_parent()
        await self._drawn()
        selection = ui.Workspace.get_window("Select the parent of the import")
        self.assertTrue(selection.visible)

        self.nova.gates["revisions:a"].set()
        await settle()
        await self._drawn()

        self.assertFalse(selection.visible)


class TestPrimPickerClose(omni.kit.test.AsyncTestCase):
    async def test_closing_a_picker_closes_the_selection_window_it_opened(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        picked = []
        picker = PrimPicker(
            stage,
            picked.append,
            dialog_properties=PrimPickerDialogProperties(title="Select the test prim"),
        )
        picker.pick_prim()
        await settle()
        selection = ui.Workspace.get_window("Select the test prim")
        self.assertTrue(selection.visible)

        picker.close()
        await settle()

        self.assertFalse(selection.visible)
        self.assertEqual([None], picked)

    async def test_a_picker_closed_before_its_window_opened_never_opens_it(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        picker = PrimPicker(
            stage,
            lambda _prim: None,
            dialog_properties=PrimPickerDialogProperties(title="Select the early prim"),
        )
        picker.pick_prim()
        picker.close()
        await settle()

        selection = ui.Workspace.get_window("Select the early prim")
        self.assertFalse(selection is not None and selection.visible)


class TestDialogsCloseFromOutside(omni.kit.test.AsyncTestCase):
    async def test_the_merge_dialog_closes_when_asked_to(self):
        dialog = MergeDialog("v2", [], on_apply=lambda _accepted: None)
        dialog.show()
        self.assertTrue(dialog.is_open)

        dialog.close()
        dialog.close()

        self.assertFalse(dialog.is_open)


class TestExportOfOneRoutine(WindowTest):
    """The Command Routine Planner's Export opens the export on that routine alone."""

    _ROUTINES = [
        LocalRoutine(
            "/WandelbotsNOVA/CommandRoutines/A", CommandRoutinePlannerConfig(name="A")
        ),
        LocalRoutine(
            "/WandelbotsNOVA/CommandRoutines/B", CommandRoutinePlannerConfig(name="B")
        ),
    ]

    def _ticked_routine_names(self, window):
        return [
            routine.config.name
            for routine in window.routines_tree.included("routine")
            if isinstance(routine, LocalRoutine)
        ]

    async def setUp(self):
        await super().setUp()
        # The preview shows coordinates in the units of the open stage.
        await omni.usd.get_context().new_stage_async()

    async def _built_window(self):
        window = self.make_window()
        window.setup()
        # Shown, as the Export button shows it: a hidden window draws nothing, so its
        # body and the preview in it would not rebuild on a switch of tabs.
        window.window.visible = True
        await settle()
        return window

    async def _export_b(self, window):
        with patch.object(
            dataset_manager_window_module,
            "read_stage_routines",
            lambda _stage: (self._ROUTINES, []),
        ):
            window.export_routine(self._ROUTINES[1].location)
            await settle()

    async def test_only_the_chosen_routine_is_ticked(self):
        window = await self._built_window()
        await self._export_b(window)
        self.assertEqual(self._ticked_routine_names(window), ["B"])

    async def test_the_tab_bar_follows_an_export_opened_from_the_planner(self):
        window = await self._built_window()
        window.build_ui()
        window.set_mode("import")
        await settle()
        self.assertEqual("Import from NOVA", window.highlighted_tab)

        await self._export_b(window)

        self.assertEqual("Export to NOVA", window.highlighted_tab)

    async def test_it_switches_from_the_import_to_the_export(self):
        window = await self._built_window()
        window.set_mode("import")
        await settle()
        await self._export_b(window)
        self.assertEqual(self._ticked_routine_names(window), ["B"])
