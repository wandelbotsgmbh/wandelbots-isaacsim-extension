"""Placing a skill's commands back between the moves they were authored between.

The planner keeps one ordered list of moves and commands. A routine has to put each
command back after the move it followed, and a skill may well visit the same pose
twice -- go home, grip, go home again -- so the move has to be identified by where it
is in the skill, not by which prim it points at.
"""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.core.teaching_datasets.routine_builder import (
    BEFORE_FIRST_MOTION,
    overlays_after_motion,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    MarkerCommandConfig,
    PoseConfig,
    SetIOCommandConfig,
    WaitForTimeCommandConfig,
)


class TestOverlayPlacement(omni.kit.test.AsyncTestCase):
    async def test_a_command_is_keyed_by_the_move_it_follows(self):
        overlays = overlays_after_motion(
            [
                PoseConfig(prim_path="/World/a"),
                SetIOCommandConfig(io="gripper_close", value=True),
                PoseConfig(prim_path="/World/b"),
            ]
        )
        self.assertEqual([e.io for e in overlays[0]], ["gripper_close"])

    async def test_a_repeated_pose_keeps_its_commands_apart(self):
        # The skill goes home, grips, picks, and goes home again. Keying by prim path
        # merged both visits to home, so the grip fired on the way back as well.
        overlays = overlays_after_motion(
            [
                PoseConfig(prim_path="/World/home"),
                SetIOCommandConfig(io="gripper_close", value=True),
                PoseConfig(prim_path="/World/pick"),
                MarkerCommandConfig(name="picked"),
                PoseConfig(prim_path="/World/home"),
            ]
        )
        self.assertEqual([e.io for e in overlays[0]], ["gripper_close"])
        self.assertEqual([e.name for e in overlays[1]], ["picked"])
        self.assertEqual(overlays.get(2, []), [])

    async def test_commands_before_any_move_have_their_own_key(self):
        overlays = overlays_after_motion(
            [
                SetIOCommandConfig(io="enable", value=True),
                PoseConfig(prim_path="/World/a"),
                PoseConfig(prim_path="/World/b"),
            ]
        )
        self.assertEqual([e.io for e in overlays[BEFORE_FIRST_MOTION]], ["enable"])

    async def test_several_commands_after_one_move_keep_their_order(self):
        overlays = overlays_after_motion(
            [
                PoseConfig(prim_path="/World/a"),
                SetIOCommandConfig(io="gripper_close", value=True),
                WaitForTimeCommandConfig(duration_ms=500),
                MarkerCommandConfig(name="gripped"),
                PoseConfig(prim_path="/World/b"),
            ]
        )
        self.assertEqual(
            [e.type for e in overlays[0]], ["set_io", "wait_for_time", "marker"]
        )

    async def test_a_skill_without_commands_places_nothing(self):
        overlays = overlays_after_motion(
            [PoseConfig(prim_path="/World/a"), PoseConfig(prim_path="/World/b")]
        )
        self.assertEqual(overlays, {BEFORE_FIRST_MOTION: []})
