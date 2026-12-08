"""The motion group description call needs a controller, and the failure was silent.

The call went out without ``controller``, and a broad ``except Exception`` turned the
resulting pydantic error into a warning, so every published pose lost its robot
configuration without anyone seeing why.

The controller is carried from the prim configuration rather than split off the motion
group identifier: the two are independent strings, and the usual ``index@controller``
shape is a convention, not a guarantee.
"""

import omni.kit.test

from wandelbots.omni.core.teaching_datasets.pose_export import PoseSource
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    motion_group_controllers,
)


def _source(name: str, motion_group=None, controller=None) -> PoseSource:
    return PoseSource(
        prim_path=f"/World/{name}",
        name=name,
        world_pose=WSPose(pose=[0.0] * 6),
        motion_group=motion_group,
        controller=controller,
    )


class TestMotionGroupControllers(omni.kit.test.AsyncTestCase):
    async def test_each_motion_group_keeps_its_own_controller(self):
        sources = [
            _source("a", "0@ur10e", "ur10e"),
            _source("b", "0@yaskawa-gp215", "yaskawa-gp215"),
        ]

        self.assertEqual(
            motion_group_controllers(sources),
            {"0@ur10e": "ur10e", "0@yaskawa-gp215": "yaskawa-gp215"},
        )

    async def test_a_controller_that_is_not_the_identifier_suffix_survives(self):
        """The pair is read off the stage, so no shape is assumed of either string."""
        sources = [_source("a", "welding-cell-mg", "line-3-controller")]

        self.assertEqual(
            motion_group_controllers(sources), {"welding-cell-mg": "line-3-controller"}
        )

    async def test_world_poses_without_a_motion_group_are_left_out(self):
        self.assertEqual(motion_group_controllers([_source("a")]), {})
