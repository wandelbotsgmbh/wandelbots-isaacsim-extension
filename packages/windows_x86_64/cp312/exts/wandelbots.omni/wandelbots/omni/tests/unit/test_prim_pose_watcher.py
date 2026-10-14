"""Unit tests for PrimPoseWatcher once a watched prim leaves the stage."""

import omni.kit.test
import omni.usd
from pxr import UsdGeom

from wandelbots.omni.utils.prims import PrimPoseWatcher

POSE = "/World/Pose"
ROBOT = "/World/Robot"


class TestPrimPoseWatcherValidity(omni.kit.test.AsyncTestCase):
    """Callers must be able to tell a dead watcher apart before reading its pose.

    A ghost object is deleted and a new one created at the same path; the
    watcher of the old one still holds the old prim handle, and current_pose
    raises on it.
    """

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, "/World")
        self.pose_prim = UsdGeom.Xform.Define(self.stage, POSE).GetPrim()
        self.robot_prim = UsdGeom.Xform.Define(self.stage, ROBOT).GetPrim()
        self.watcher = PrimPoseWatcher(
            prim=self.pose_prim,
            pose_changed_fn=lambda pose: None,
            relative_prim=self.robot_prim,
        )

    async def tearDown(self):
        self.watcher = None
        await omni.usd.get_context().new_stage_async()

    async def test_live_prims_are_valid(self):
        self.assertTrue(self.watcher.is_valid)
        self.assertEqual(len(self.watcher.current_pose.pose), 6)

    async def test_deleted_prim_is_invalid(self):
        self.stage.RemovePrim(POSE)

        self.assertFalse(self.watcher.is_valid)
        with self.assertRaises(RuntimeError):
            self.watcher.current_pose

    async def test_deleted_relative_prim_is_invalid(self):
        self.stage.RemovePrim(ROBOT)

        self.assertFalse(self.watcher.is_valid)
        with self.assertRaises(RuntimeError):
            self.watcher.current_pose

    async def test_prim_recreated_at_same_path_stays_invalid(self):
        self.stage.RemovePrim(POSE)
        UsdGeom.Xform.Define(self.stage, POSE)

        self.assertFalse(self.watcher.is_valid)
