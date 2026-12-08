"""Unit tests for comparing an incoming dataset against the poses on the stage."""

from __future__ import annotations

import dataclasses
from datetime import datetime, timezone
import math

import omni.kit.test

from wandelbots_api_client.v2.models import (
    DatasetPose,
    GetDatasetResponse,
    KinematicBranch,
    KinematicConfiguration,
    Pose,
)
from wandelbots.omni.core.teaching_datasets.anchoring import (
    UNKNOWN_TCP_KEY,
    anchored_configuration,
    frame_reference,
)
from wandelbots.omni.core.teaching_datasets.pose_merge import (
    DiffKind,
    ExistingPose,
    diff_dataset,
    routine_fingerprint,
    pose_key,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures_teaching import DATASET, FRAME_ID

LINK0 = WSPose(pose=[1000.0, 0.0, 500.0, 0.0, 0.0, 0.0])
FRAMES = {FRAME_ID: LINK0}


def _incoming(
    name: str, local, *, frame: str | None = FRAME_ID, tcp: str = "Flange"
) -> DatasetPose:
    return DatasetPose(
        dataset_pose=name.lower().replace(" ", "-"),
        dataset=DATASET,
        name=name,
        pose=Pose(position=list(local[:3]), orientation=list(local[3:])),
        frame=frame_reference(frame),
        tcp=tcp,
        kinematic_configuration=anchored_configuration(None),
    )


def _dataset(*poses, routines=()) -> GetDatasetResponse:
    return GetDatasetResponse(
        dataset=DATASET,
        name="Welding cell",
        revision=2,
        created_at="2026-08-04T10:00:00Z",
        updated_at="2026-08-04T10:00:00Z",
        poses=list(poses),
        frames=[],
        command_routines=list(routines),
    )


def _existing(name: str, world, *, frame: str | None = FRAME_ID) -> ExistingPose:
    return ExistingPose(
        name=name,
        frame=frame,
        world_pose=WSPose(pose=list(world)),
        prim_path=f"/World/import/{name}",
    )


class TestMatching(omni.kit.test.AsyncTestCase):
    async def test_identity_is_name_within_frame(self):
        self.assertEqual(pose_key("Weld", FRAME_ID), (FRAME_ID, "Weld"))

    async def test_same_name_in_different_frames_are_different_poses(self):
        self.assertNotEqual(pose_key("Weld", "frame-a"), pose_key("Weld", "frame-b"))

    async def test_unchanged_pose(self):
        local = [500.0, 200.0, 300.0, 0.0, 0.0, 0.0]
        dataset = _dataset(_incoming("Weld", local))
        existing = [_existing("Weld", [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0])]

        diff = diff_dataset(dataset, existing, frame_world_poses=FRAMES)
        self.assertEqual([d.kind for d in diff.poses], [DiffKind.UNCHANGED])
        self.assertFalse(diff.has_changes)

    async def test_new_pose_is_added(self):
        dataset = _dataset(_incoming("Weld", [500.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        diff = diff_dataset(dataset, [], frame_world_poses=FRAMES)
        self.assertEqual([d.kind for d in diff.poses], [DiffKind.ADDED])

    async def test_pose_only_on_the_stage_is_removed(self):
        diff = diff_dataset(
            _dataset(), [_existing("Weld", [0.0] * 6)], frame_world_poses=FRAMES
        )
        self.assertEqual([d.kind for d in diff.poses], [DiffKind.REMOVED])
        self.assertEqual(diff.poses[0].name, "Weld")

    async def test_renamed_pose_is_an_add_and_a_remove(self):
        """Name is the identity, so a rename is not a modification."""
        dataset = _dataset(_incoming("Weld2", [500.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
        existing = [_existing("Weld", [1500.0, 0.0, 500.0, 0.0, 0.0, 0.0])]
        diff = diff_dataset(dataset, existing, frame_world_poses=FRAMES)
        self.assertEqual(sorted(d.kind.value for d in diff.poses), ["added", "removed"])


class TestMatchingByIdentifier(omni.kit.test.AsyncTestCase):
    """An imported pose carries its dataset identifier; that is what it is matched on."""

    def _stamped(self, pose_id: str, name: str, world) -> ExistingPose:
        return dataclasses.replace(_existing(name, world), dataset_pose=pose_id)

    async def test_a_name_usd_cannot_hold_still_matches(self):
        incoming = _incoming("folge1 P0", [500.0, 200.0, 300.0, 0.0, 0.0, 0.0])
        existing = [
            self._stamped(
                incoming.dataset_pose,
                "folge1 P0",
                [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0],
            )
        ]

        diff = diff_dataset(_dataset(incoming), existing, frame_world_poses=FRAMES)

        self.assertEqual([d.kind for d in diff.poses], [DiffKind.UNCHANGED])

    async def test_a_renamed_pose_with_the_same_identifier_is_one_pose(self):
        incoming = _incoming("Weld seam", [500.0, 200.0, 300.0, 0.0, 0.0, 0.0])
        existing = [
            self._stamped(
                incoming.dataset_pose, "Weld", [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0]
            )
        ]

        diff = diff_dataset(_dataset(incoming), existing, frame_world_poses=FRAMES)

        self.assertEqual([d.kind for d in diff.poses], [DiffKind.UNCHANGED])

    async def test_an_identifier_the_dataset_lost_is_removed(self):
        existing = [self._stamped("gone", "Weld", [0.0] * 6)]

        diff = diff_dataset(_dataset(), existing, frame_world_poses=FRAMES)

        self.assertEqual([d.kind for d in diff.poses], [DiffKind.REMOVED])


class TestChangeDetection(omni.kit.test.AsyncTestCase):
    def _diff(self, local, world):
        return diff_dataset(
            _dataset(_incoming("Weld", local)),
            [_existing("Weld", world)],
            frame_world_poses=FRAMES,
        ).poses[0]

    async def test_moved_pose_is_changed(self):
        diff = self._diff(
            [500.0, 200.0, 300.0, 0.0, 0.0, 0.0],
            [1520.0, 200.0, 800.0, 0.0, 0.0, 0.0],
        )
        self.assertIs(diff.kind, DiffKind.CHANGED)
        self.assertAlmostEqual(diff.position_delta_mm, 20.0, places=3)

    async def test_movement_below_tolerance_is_unchanged(self):
        diff = self._diff(
            [500.0, 200.0, 300.0, 0.0, 0.0, 0.0],
            [1500.2, 200.0, 800.0, 0.0, 0.0, 0.0],
        )
        self.assertIs(diff.kind, DiffKind.UNCHANGED)

    async def test_rotated_pose_is_changed(self):
        diff = self._diff(
            [500.0, 200.0, 300.0, 0.0, 0.0, 0.5],
            [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0],
        )
        self.assertIs(diff.kind, DiffKind.CHANGED)
        self.assertAlmostEqual(diff.orientation_delta_rad, 0.5, places=3)

    async def test_equivalent_rotation_encoding_is_unchanged(self):
        """theta and theta - 2*pi describe one orientation.

        A component-wise comparison would report these as maximally different and mark
        every such pose as changed on every merge.
        """
        diff = self._diff(
            [500.0, 200.0, 300.0, 0.0, 0.0, 1.0],
            [1500.0, 200.0, 800.0, 0.0, 0.0, 1.0 - 2 * math.pi],
        )
        self.assertIs(diff.kind, DiffKind.UNCHANGED)

    async def test_comparison_happens_in_world_coordinates(self):
        """A local pose alone says nothing unless both sit under the same frame."""
        local = [500.0, 200.0, 300.0, 0.0, 0.0, 0.0]
        # The same numbers, but read as a world pose, are a metre away from the truth.
        diff = self._diff(local, local)
        self.assertIs(diff.kind, DiffKind.CHANGED)


class TestUnknownFrames(omni.kit.test.AsyncTestCase):
    async def test_pose_in_an_unknown_frame_replaces_its_old_copy(self):
        """It cannot be compared, and added beside the old one it would double it."""
        dataset = _dataset(_incoming("Weld", [500.0] * 3 + [0.0] * 3, frame="missing"))
        existing = [_existing("Weld", [0.0] * 6, frame="missing")]
        diff = diff_dataset(dataset, existing, frame_world_poses=FRAMES)
        self.assertIs(diff.poses[0].kind, DiffKind.CHANGED)
        self.assertIs(diff.poses[0].existing, existing[0])

    async def test_world_frame_pose_needs_no_frame_mapping(self):
        world = [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0]
        dataset = _dataset(_incoming("Marker", world, frame=None))
        existing = [_existing("Marker", world, frame=None)]
        diff = diff_dataset(dataset, existing)
        self.assertIs(diff.poses[0].kind, DiffKind.UNCHANGED)


class TestRoutineDiffs(omni.kit.test.AsyncTestCase):
    def _routine(self, name: str):
        from wandelbots_api_client.v2.models import CommandRoutine

        return CommandRoutine.from_dict(
            {
                "command_routine": name.lower().replace(" ", "-"),
                "dataset": DATASET,
                "name": name,
                "motion_group_setup": None,
                "commands": [{"type": "wait_for_time", "duration_ms": 10}],
            }
        )

    async def test_new_routine_is_added(self):
        diff = diff_dataset(_dataset(routines=[self._routine("Weld seam")]), [])
        self.assertEqual(
            [(r.kind, r.name) for r in diff.routines], [(DiffKind.ADDED, "Weld seam")]
        )

    async def test_known_routine_is_unchanged(self):
        routine = self._routine("Weld seam")
        diff = diff_dataset(
            _dataset(routines=[routine]),
            [],
            existing_routine_names=["Weld seam"],
            existing_routine_fingerprints={"Weld seam": routine_fingerprint(routine)},
        )
        self.assertIs(diff.routines[0].kind, DiffKind.UNCHANGED)

    async def test_a_routine_without_a_fingerprint_from_its_import_may_differ(self):
        diff = diff_dataset(
            _dataset(routines=[self._routine("Weld seam")]),
            [],
            existing_routine_names=["Weld seam"],
        )
        self.assertIs(diff.routines[0].kind, DiffKind.CHANGED)

    async def test_a_routine_edited_on_the_server_is_changed(self):
        before = self._routine("Weld seam")
        after = before.model_copy(deep=True)
        after.description = "Edited in NOVA"

        diff = diff_dataset(
            _dataset(routines=[after]),
            [],
            existing_routine_names=["Weld seam"],
            existing_routine_fingerprints={"Weld seam": routine_fingerprint(before)},
        )

        self.assertIs(diff.routines[0].kind, DiffKind.CHANGED)

    async def test_a_routine_saved_again_unchanged_stays_unchanged(self):
        before = self._routine("Weld seam")
        saved_again = before.model_copy(
            update={"updated_at": datetime(2026, 11, 17, 12, tzinfo=timezone.utc)}
        )

        diff = diff_dataset(
            _dataset(routines=[saved_again]),
            [],
            existing_routine_names=["Weld seam"],
            existing_routine_fingerprints={"Weld seam": routine_fingerprint(before)},
        )

        self.assertIs(diff.routines[0].kind, DiffKind.UNCHANGED)

    async def test_routine_only_on_the_stage_is_removed(self):
        diff = diff_dataset(_dataset(), [], existing_routine_names=["Gone"])
        self.assertEqual(
            [(r.kind, r.name) for r in diff.routines], [(DiffKind.REMOVED, "Gone")]
        )

    async def test_has_changes_covers_routines(self):
        diff = diff_dataset(_dataset(routines=[self._routine("New")]), [])
        self.assertTrue(diff.has_changes)


class TestGrouping(omni.kit.test.AsyncTestCase):
    async def test_of_kind_filters(self):
        dataset = _dataset(
            _incoming("A", [500.0, 200.0, 300.0, 0.0, 0.0, 0.0]),
            _incoming("B", [600.0, 200.0, 300.0, 0.0, 0.0, 0.0]),
        )
        existing = [
            _existing("A", [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0]),
            _existing("C", [0.0] * 6),
        ]
        diff = diff_dataset(dataset, existing, frame_world_poses=FRAMES)

        self.assertEqual([d.name for d in diff.of_kind(DiffKind.UNCHANGED)], ["A"])
        self.assertEqual([d.name for d in diff.of_kind(DiffKind.ADDED)], ["B"])
        self.assertEqual([d.name for d in diff.of_kind(DiffKind.REMOVED)], ["C"])


def _configuration(shoulder: str, elbow: str = "UP") -> KinematicConfiguration:
    return KinematicConfiguration(
        kinematic_branch=KinematicBranch(
            shoulder_branch=shoulder, elbow_branch=elbow, wrist_branch="NO_FLIP"
        )
    )


class TestPostureChanges(omni.kit.test.AsyncTestCase):
    """Two IK branches share one TCP pose, so a posture change is a change."""

    LOCAL = [500.0, 200.0, 300.0, 0.0, 0.0, 0.0]
    WORLD = [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0]

    def _diff(self, incoming, existing):
        pose = _incoming("Weld", self.LOCAL).model_copy(
            update={"kinematic_configuration": anchored_configuration(incoming)}
        )
        stored = dataclasses.replace(
            _existing("Weld", self.WORLD), kinematic_configuration=existing
        )
        return diff_dataset(_dataset(pose), [stored], frame_world_poses=FRAMES).poses[0]

    async def test_another_branch_at_the_same_position_is_changed(self):
        diff = self._diff(_configuration("FRONT"), _configuration("BACK"))

        self.assertIs(diff.kind, DiffKind.CHANGED)
        self.assertTrue(diff.posture_changed)
        self.assertIn("posture", diff.detail)

    async def test_the_same_branch_is_unchanged(self):
        diff = self._diff(_configuration("FRONT"), _configuration("FRONT"))

        self.assertIs(diff.kind, DiffKind.UNCHANGED)
        self.assertFalse(diff.posture_changed)

    async def test_a_posture_the_stage_pose_lacks_is_changed(self):
        self.assertIs(self._diff(_configuration("FRONT"), None).kind, DiffKind.CHANGED)

    async def test_a_posture_the_dataset_dropped_is_changed(self):
        self.assertIs(self._diff(None, _configuration("FRONT")).kind, DiffKind.CHANGED)

    async def test_a_move_and_a_posture_change_report_both(self):
        pose = _incoming("Weld", self.LOCAL).model_copy(
            update={
                "kinematic_configuration": anchored_configuration(
                    _configuration("FRONT")
                )
            }
        )
        stored = dataclasses.replace(
            _existing("Weld", [1520.0, 200.0, 800.0, 0.0, 0.0, 0.0]),
            kinematic_configuration=_configuration("BACK"),
        )

        diff = diff_dataset(_dataset(pose), [stored], frame_world_poses=FRAMES).poses[0]

        self.assertTrue(diff.posture_changed)
        self.assertIn("20.0 mm", diff.detail)


class TestTcpChanges(omni.kit.test.AsyncTestCase):
    """A pose taught with another TCP puts the robot somewhere else, so a new TCP is a
    change; an import that stored no TCP has nothing to compare."""

    LOCAL = [500.0, 200.0, 300.0, 0.0, 0.0, 0.0]
    WORLD = [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0]

    def _diff(self, incoming: str, stored):
        pose = _incoming("Weld", self.LOCAL, tcp=incoming)
        existing = dataclasses.replace(_existing("Weld", self.WORLD), tcp=stored)
        return diff_dataset(_dataset(pose), [existing], frame_world_poses=FRAMES).poses[
            0
        ]

    async def test_another_tcp_is_changed(self):
        diff = self._diff("torch", "Flange")

        self.assertIs(diff.kind, DiffKind.CHANGED)
        self.assertTrue(diff.tcp_changed)
        self.assertIn("TCP", diff.detail)

    async def test_the_same_tcp_is_unchanged(self):
        diff = self._diff("torch", "torch")

        self.assertIs(diff.kind, DiffKind.UNCHANGED)
        self.assertFalse(diff.tcp_changed)

    async def test_a_tcp_the_dataset_does_not_state_is_unchanged(self):
        pose = _incoming("Weld", self.LOCAL, tcp="Flange")
        pose.metadata = {UNKNOWN_TCP_KEY: "true"}
        existing = dataclasses.replace(_existing("Weld", self.WORLD), tcp="torch")

        diff = diff_dataset(_dataset(pose), [existing], frame_world_poses=FRAMES).poses[
            0
        ]

        self.assertIs(diff.kind, DiffKind.UNCHANGED)
        self.assertFalse(diff.tcp_changed)

    async def test_an_import_without_a_stored_tcp_is_unchanged(self):
        diff = self._diff("torch", None)

        self.assertIs(diff.kind, DiffKind.UNCHANGED)
        self.assertFalse(diff.tcp_changed)


class TestDescriptionChanges(omni.kit.test.AsyncTestCase):
    """A description edited on NOVA comes in through the merge like any change."""

    LOCAL = [500.0, 200.0, 300.0, 0.0, 0.0, 0.0]
    WORLD = [1500.0, 200.0, 800.0, 0.0, 0.0, 0.0]

    def _diff(self, incoming, stored):
        pose = _incoming("Weld", self.LOCAL).model_copy(
            update={"description": incoming}
        )
        existing = dataclasses.replace(
            _existing("Weld", self.WORLD), description=stored
        )
        return diff_dataset(_dataset(pose), [existing], frame_world_poses=FRAMES).poses[
            0
        ]

    async def test_a_new_description_is_a_change_of_only_the_text(self):
        diff = self._diff("Edited on NOVA", "Weld start")

        self.assertIs(diff.kind, DiffKind.CHANGED)
        self.assertTrue(diff.only_description_changed)
        self.assertIn("description", diff.detail)

    async def test_the_same_description_is_unchanged(self):
        self.assertIs(self._diff("Weld start", "Weld start").kind, DiffKind.UNCHANGED)

    async def test_no_description_and_an_empty_one_are_the_same(self):
        self.assertIs(self._diff("", None).kind, DiffKind.UNCHANGED)
