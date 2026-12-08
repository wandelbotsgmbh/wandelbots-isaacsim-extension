"""Unit tests for finding the poses of an earlier import before a merge."""

from __future__ import annotations

import omni.kit.test
from pxr import Usd, UsdGeom

from wandelbots.omni.core.teaching_datasets.pose_export import POSE_NAME_STAMP
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    IMPORT_CONTAINER_CUSTOM_DATA,
)
from wandelbots.omni.ui.tool.dataset_manager.merge_service import read_existing_poses

CONTAINER = "/World/demo_v2"
ROBOT = "/World/robot"


def _pose(stage: Usd.Stage, path: str, container: str | None = None) -> None:
    prim = UsdGeom.Xform.Define(stage, path).GetPrim()
    prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})
    if container:
        prim.SetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA, container)


class TestMergeExistingPoses(omni.kit.test.AsyncTestCase):
    def _stage(self) -> Usd.Stage:
        stage = Usd.Stage.CreateInMemory("TestMergeExistingPoses")
        UsdGeom.Xform.Define(stage, f"{CONTAINER}/world")
        UsdGeom.Xform.Define(stage, ROBOT)
        _pose(stage, f"{CONTAINER}/world/table", CONTAINER)
        _pose(stage, f"{ROBOT}/pick", CONTAINER)
        _pose(stage, f"{ROBOT}/taught_by_hand")
        _pose(stage, f"{ROBOT}/other_import", "/World/other_v1")
        return stage

    async def test_poses_under_a_robot_are_found_by_their_stamp(self):
        stage = self._stage()

        poses = read_existing_poses(CONTAINER, stage)

        self.assertEqual(
            sorted(pose.prim_path for pose in poses),
            [f"{CONTAINER}/world/table", f"{ROBOT}/pick"],
        )

    async def test_poses_of_another_import_are_left_out(self):
        stage = self._stage()

        poses = read_existing_poses(CONTAINER, stage)

        self.assertNotIn(f"{ROBOT}/other_import", [pose.prim_path for pose in poses])
        self.assertNotIn(f"{ROBOT}/taught_by_hand", [pose.prim_path for pose in poses])

    async def test_the_identifier_is_read_from_the_prim_name(self):
        stage = self._stage()
        _pose(stage, f"{ROBOT}/up1_p3", CONTAINER)
        # A current import stamps the name as taught; without it the import is older.
        stage.GetPrimAtPath(f"{ROBOT}/up1_p3").SetCustomDataByKey(
            POSE_NAME_STAMP, "up1 p3"
        )

        poses = read_existing_poses(CONTAINER, stage)

        self.assertIn("up1-p3", [pose.dataset_pose for pose in poses])
