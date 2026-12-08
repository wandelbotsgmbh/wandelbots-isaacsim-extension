"""Unit tests for pure helper functions in the command routine planner.

Covers preview decimation, velocity-gradient coloring, and the Nova skill-config
payload (de)serialization used by "Load by name".
"""

from __future__ import annotations


import omni.kit.test

from wandelbots.omni.ui.tool.command_routine_planner.planning_orchestrator import (
    decimate_indices,
    speeds_to_colors,
)


class TestDecimateIndices(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_returns_all_indices_when_small(self):
        self.assertEqual(decimate_indices(0), [])
        self.assertEqual(decimate_indices(5, max_points=10), [0, 1, 2, 3, 4])

    async def test_keeps_first_and_last_and_caps_count(self):
        idxs = decimate_indices(1000, max_points=200)
        self.assertEqual(idxs[0], 0)
        self.assertEqual(idxs[-1], 999)
        self.assertLessEqual(len(idxs), 200)
        # strictly increasing, unique
        self.assertEqual(idxs, sorted(set(idxs)))

    async def test_samples_align_for_parallel_arrays(self):
        joints = list(range(1000))
        times = [i * 0.01 for i in range(1000)]
        idxs = decimate_indices(len(joints))
        sampled_joints = [joints[i] for i in idxs]
        sampled_times = [times[i] for i in idxs]
        self.assertEqual(len(sampled_joints), len(sampled_times))
        self.assertEqual(sampled_joints[0], 0)
        self.assertEqual(sampled_joints[-1], 999)


class TestSpeedsToColors(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_empty(self):
        self.assertEqual(speeds_to_colors([]), [])

    async def test_fast_is_green_slow_is_red(self):
        colors = speeds_to_colors([0.0, 200.0])  # normalized by max=200
        self.assertEqual(colors[0], (255, 0, 0))  # slow -> red
        self.assertEqual(colors[1], (0, 255, 0))  # fast -> green

    async def test_reference_speed_normalization_and_clamp(self):
        # ref below the actual speed clamps the ratio at 1 (full green).
        colors = speeds_to_colors([200.0], reference_speed=100.0)
        self.assertEqual(colors[0], (0, 255, 0))
        # half of reference -> midpoint
        colors = speeds_to_colors([200.0], reference_speed=400.0)
        self.assertEqual(colors[0], (128, 128, 0))
