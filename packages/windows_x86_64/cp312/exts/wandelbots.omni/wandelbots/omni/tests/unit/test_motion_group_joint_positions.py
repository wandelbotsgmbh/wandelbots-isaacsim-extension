"""Unit tests for get_motion_group_current_joint_positions."""

from unittest import mock

import omni.kit.test
from pxr import Usd, UsdGeom

import wandelbots.omni.manipulators.utils as manipulator_utils
from wandelbots.omni.manipulators.utils import (
    get_motion_group_current_joint_positions,
)


class TestCurrentJointPositionsWithoutPhysics(omni.kit.test.AsyncTestCase):
    """A stopped timeline leaves the articulation without a physics handle.

    Reading joint positions then only logs "Articulation needs to be
    initialized", once per ghost selection.
    """

    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestCurrentJointPositions")
        self.motion_group_prim = UsdGeom.Xform.Define(
            self.stage, "/World/Robot"
        ).GetPrim()
        self.articulation = mock.Mock()
        self.articulation.is_valid.return_value = True
        cache = mock.Mock()
        cache.get_articulation_for_motion_group.return_value = mock.Mock(
            articulation=self.articulation
        )
        self._cache_patch = mock.patch.object(
            manipulator_utils, "get_articulation_cache", return_value=cache
        )
        self._cache_patch.start()

    async def tearDown(self):
        self._cache_patch.stop()

    async def test_invalid_physics_handle_is_not_read(self):
        self.articulation._articulation_view.is_physics_handle_valid.return_value = (
            False
        )

        self.assertIsNone(
            get_motion_group_current_joint_positions(self.motion_group_prim)
        )
        self.articulation.get_joint_positions.assert_not_called()
