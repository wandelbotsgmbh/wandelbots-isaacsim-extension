"""The export preview shows a stage routine as the parts the export publishes."""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    MarkerCommandConfig,
    PoseConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    LocalRoutine,
)
from wandelbots.omni.ui.tool.dataset_manager.pose_preview_tree import (
    build_local_routine_nodes,
    count_rows,
)


def _routine(*commands) -> LocalRoutine:
    config = CommandRoutinePlannerConfig(
        name="p2p", tcp_name="Flange", commands=list(commands)
    )
    return LocalRoutine("/World/Routines/p2p", config)


def _labels(node) -> list[str]:
    return [child.label for child in node.children]


class TestRoutinePartPreview(omni.kit.test.AsyncTestCase):
    async def test_a_routine_that_changes_its_tcp_shows_its_parts(self):
        routine = _routine(
            PoseConfig(prim_path="/World/home"),
            PoseConfig(prim_path="/World/approach"),
            MarkerCommandConfig(name="arrived"),
            PoseConfig(prim_path="/World/grip", tcp_name="gripper"),
            PoseConfig(prim_path="/World/lift", tcp_name="gripper"),
        )

        (node,) = build_local_routine_nodes([routine])

        self.assertEqual(["part", "part"], [child.kind for child in node.children])
        self.assertEqual(["p2p #1", "p2p #2"], _labels(node))
        first, second = node.children
        # The marker follows the motion before it, as in the export.
        self.assertEqual(["home", "approach", "marker"], _labels(first))
        self.assertEqual(["grip", "lift"], _labels(second))
        self.assertIn("TCP gripper", second.detail)
        self.assertEqual(2, count_rows([node], "routine"))

    async def test_a_payload_change_starts_a_part_too(self):
        routine = _routine(
            PoseConfig(prim_path="/World/home"),
            PoseConfig(prim_path="/World/approach"),
            PoseConfig(prim_path="/World/place", payload_name="box"),
        )

        (node,) = build_local_routine_nodes([routine])

        self.assertEqual(["p2p #1", "p2p #2"], _labels(node))
        self.assertIn("payload box", node.children[1].detail)

    async def test_a_routine_that_stays_whole_shows_its_lines(self):
        routine = _routine(
            PoseConfig(prim_path="/World/home"),
            PoseConfig(prim_path="/World/approach"),
        )

        (node,) = build_local_routine_nodes([routine])

        self.assertEqual(["home", "approach"], _labels(node))
        self.assertEqual(1, count_rows([node], "routine"))
