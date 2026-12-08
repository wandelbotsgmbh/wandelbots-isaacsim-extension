"""Telling a row of the command list apart from a waypoint of the trajectory.

The list holds both: taught poses, and the commands that run between them. A planned
trajectory only knows the poses -- it numbers its locations by motion command -- so
anything that plans, computes IK, highlights the pose being executed or slices the
trajectory has to count waypoints, never rows. Counting rows planned a move to the
origin for every command in the list.
"""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import PoseModel


def _mixed_model() -> tuple[PoseModel, list]:
    """Three waypoints with a command between each pair: a b c -> a X b Y c."""
    model = PoseModel()
    first = model.add_pose(
        prim_path="/World/a", name="a", pose=WSPose(pose=[100, 0, 0, 0, 0, 0])
    )
    model.add_command("set_io", {"io": "gripper_close", "value": True})
    second = model.add_pose(
        prim_path="/World/b", name="b", pose=WSPose(pose=[200, 0, 0, 0, 0, 0])
    )
    model.add_command("wait_for_time", {"duration_ms": 500})
    third = model.add_pose(
        prim_path="/World/c", name="c", pose=WSPose(pose=[300, 0, 0, 0, 0, 0])
    )
    return model, [first, second, third]


class TestMotionRows(omni.kit.test.AsyncTestCase):
    async def test_rows_hold_commands_and_waypoints_alike(self):
        model, _ = _mixed_model()
        self.assertEqual(len(model.items), 5)

    async def test_only_waypoints_are_motions(self):
        model, poses = _mixed_model()
        self.assertEqual(model.motions, poses)

    async def test_a_command_has_no_pose_of_its_own(self):
        # This is why planning one is not merely wrong but dangerous: an overlay
        # carries the identity pose, so a plan built from rows moves to the origin.
        model = PoseModel()
        command = model.add_command("marker", {"name": "handshake"})
        self.assertEqual(list(command.pose.pose[:3]), [0.0, 0.0, 0.0])
        self.assertFalse(command.is_motion)

    async def test_an_empty_list_has_no_motions(self):
        self.assertEqual(PoseModel().motions, [])


class TestMotionIndex(omni.kit.test.AsyncTestCase):
    async def test_a_waypoint_knows_its_place_among_waypoints(self):
        model, poses = _mixed_model()
        self.assertEqual([model.motion_index(p) for p in poses], [0, 1, 2])

    async def test_the_row_index_is_not_the_motion_index(self):
        model, poses = _mixed_model()
        self.assertEqual(model.get_item_index(poses[1]), 2)
        self.assertEqual(model.motion_index(poses[1]), 1)

    async def test_a_command_has_no_motion_index(self):
        model, _ = _mixed_model()
        command = model.items[1]
        self.assertEqual(model.motion_index(command), -1)


class TestMotionRowIndex(omni.kit.test.AsyncTestCase):
    async def test_each_waypoint_maps_back_to_its_row(self):
        model, _ = _mixed_model()
        self.assertEqual([model.motion_row_index(i) for i in range(3)], [0, 2, 4])

    async def test_a_location_past_the_last_waypoint_maps_nowhere(self):
        # The player can report a location one past the end as it finishes.
        model, _ = _mixed_model()
        self.assertEqual(model.motion_row_index(3), -1)

    async def test_a_negative_index_maps_nowhere(self):
        model, _ = _mixed_model()
        self.assertEqual(model.motion_row_index(-1), -1)

    async def test_the_round_trip_holds_for_every_waypoint(self):
        model, poses = _mixed_model()
        for pose in poses:
            row = model.motion_row_index(model.motion_index(pose))
            self.assertIs(model.items[row], pose)
