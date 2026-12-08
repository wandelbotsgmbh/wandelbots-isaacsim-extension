"""The trajectory builder rewrites its prims in place.

Removing and defining prims again while a GPU-dynamics PhysX scene is alive
faults the CUDA context, so a redraw must reuse the curve and marker prims.
"""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.test
import omni.usd
from pxr import Sdf, Usd, UsdGeom

from wandelbots.omni.visualization.models import (
    SpherePrim,
    TrajectoryData,
    TrajectoryMarker,
    TrajectoryOptions,
)
from wandelbots.omni.visualization.trajectory import TrajectoryBuilder

PARENT = "/World"
NAME = "curve_test"
TRAJECTORY = f"{PARENT}/trajectories/{NAME}"
CURVE = f"{TRAJECTORY}/curve"
MARKERS = f"{TRAJECTORY}/markers"
SPHERE = SpherePrim(type="sphere", radius=15.0, color=(255, 191, 0))


def _poses(count: int) -> list[list[float]]:
    return [[100.0 * index, 0.0, 300.0, 0.0, 0.0, 0.0] for index in range(count)]


def _data(count: int, color=(255, 0, 0), width=10.0) -> TrajectoryData:
    return TrajectoryData(
        name=NAME,
        parent_prim_path=PARENT,
        poses=_poses(count),
        options=TrajectoryOptions(color=color, width=width),
    )


def _visibility(stage: Usd.Stage, path: str) -> str:
    return UsdGeom.Imageable(stage.GetPrimAtPath(path)).ComputeVisibility()


def _tag(stage: Usd.Stage, path: str) -> None:
    """A session-layer attribute that a session-layer RemovePrim would take along."""
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        stage.GetPrimAtPath(path).CreateAttribute(
            "test:kept", Sdf.ValueTypeNames.Bool
        ).Set(True)


def _tagged(stage: Usd.Stage, path: str) -> bool:
    attribute = stage.GetPrimAtPath(path).GetAttribute("test:kept")
    return bool(attribute) and bool(attribute.Get())


class TestTrajectoryBuilder(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, PARENT)
        self.builder = TrajectoryBuilder()

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def test_redraw_rewrites_the_curve_prim_in_place(self):
        gradient = [(255, 0, 0), (0, 255, 0), (0, 0, 255)]
        await self.builder.create_trajectory_async(_data(4, color=gradient))
        _tag(self.stage, CURVE)

        await self.builder.create_trajectory_async(_data(3, color=(0, 0, 255)))

        self.assertTrue(_tagged(self.stage, CURVE))
        curve = UsdGeom.BasisCurves(self.stage.GetPrimAtPath(CURVE))
        self.assertEqual(len(curve.GetPointsAttr().Get()), 3)
        color = UsdGeom.PrimvarsAPI(curve.GetPrim()).GetPrimvar("displayColor")
        self.assertEqual(color.GetInterpolation(), UsdGeom.Tokens.constant)
        self.assertEqual(len(color.Get()), 1)
        trajectory = self.builder.get_trajectory(NAME)
        self.assertEqual(trajectory.options.color, (0, 0, 255))
        self.assertEqual(len(trajectory.poses), 3)

    async def test_gradient_after_single_color_switches_the_stored_type(self):
        self.builder.draw_trajectory(_data(3, color=(0, 0, 255)))

        self.builder.draw_trajectory(
            _data(3, color=[(255, 0, 0), (0, 255, 0)], width=[5.0, 20.0])
        )

        trajectory = self.builder.get_trajectory(NAME)
        self.assertEqual(trajectory.options.color, [(255, 0, 0), (0, 255, 0)])
        self.assertEqual(list(trajectory.options.width), [5.0, 20.0])
        color = UsdGeom.PrimvarsAPI(self.stage.GetPrimAtPath(CURVE)).GetPrimvar(
            "displayColor"
        )
        self.assertEqual(color.GetInterpolation(), UsdGeom.Tokens.vertex)
        self.assertEqual(len(color.Get()), 3)

    async def test_markers_are_reused_and_hidden(self):
        await self.builder.create_trajectory_async(_data(3))
        self.builder.create_marker(NAME, TrajectoryMarker(prim=SPHERE, poses=_poses(3)))
        _tag(self.stage, f"{MARKERS}/marker_0")

        self.builder.create_marker(NAME, TrajectoryMarker(prim=SPHERE, poses=_poses(1)))

        self.assertTrue(_tagged(self.stage, f"{MARKERS}/marker_0"))
        self.assertEqual(
            _visibility(self.stage, f"{MARKERS}/marker_0"), UsdGeom.Tokens.inherited
        )
        self.assertEqual(
            _visibility(self.stage, f"{MARKERS}/marker_2"), UsdGeom.Tokens.invisible
        )

        self.builder.hide_markers(NAME)
        self.assertEqual(
            _visibility(self.stage, f"{MARKERS}/marker_0"), UsdGeom.Tokens.invisible
        )

        self.builder.create_marker(NAME, TrajectoryMarker(prim=SPHERE, poses=_poses(2)))
        self.assertEqual(
            _visibility(self.stage, f"{MARKERS}/marker_1"), UsdGeom.Tokens.inherited
        )
        self.assertEqual(
            _visibility(self.stage, f"{MARKERS}/marker_2"), UsdGeom.Tokens.invisible
        )

    async def test_hide_markers_without_markers_creates_nothing(self):
        await self.builder.create_trajectory_async(_data(3))

        self.builder.hide_markers(NAME)
        self.builder.create_marker(NAME, TrajectoryMarker(prim=SPHERE, poses=[]))

        self.assertFalse(self.stage.GetPrimAtPath(MARKERS))

    async def test_hidden_trajectory_comes_back_visible_when_redrawn(self):
        await self.builder.create_trajectory_async(_data(3))

        self.builder.set_trajectory_visible(NAME, False)
        self.assertEqual(_visibility(self.stage, CURVE), UsdGeom.Tokens.invisible)

        self.builder.draw_trajectory(_data(3))
        self.assertEqual(_visibility(self.stage, CURVE), UsdGeom.Tokens.inherited)

    async def test_a_drawn_trajectory_is_found_without_walking_the_stage(self):
        await self.builder.create_trajectory_async(_data(3))

        with patch.object(
            TrajectoryBuilder, "list_trajectories", side_effect=AssertionError
        ):
            found = TrajectoryBuilder().get_trajectory(NAME)

        self.assertEqual(TRAJECTORY, found.path)

    async def test_the_path_of_a_drawn_trajectory_is_known_without_a_walk(self):
        await self.builder.create_trajectory_async(_data(3))

        with patch.object(
            TrajectoryBuilder, "list_trajectories", side_effect=AssertionError
        ):
            path = TrajectoryBuilder().trajectory_path(NAME)

        self.assertEqual(TRAJECTORY, path)

    async def test_the_path_of_a_trajectory_that_was_never_drawn_is_refused(self):
        with self.assertRaises(KeyError):
            self.builder.trajectory_path("never_drawn")

    async def test_a_trajectory_removed_from_the_stage_is_found_where_it_is_now(self):
        UsdGeom.Xform.Define(self.stage, "/Other")
        elsewhere = _data(3).model_copy(update={"parent_prim_path": "/Other"})
        await self.builder.create_trajectory_async(elsewhere)
        await self.builder.create_trajectory_async(_data(3))
        # The builder remembers the last drawn path, which is gone from the stage now.
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.stage.RemovePrim(TRAJECTORY)

        with patch.object(
            TrajectoryBuilder,
            "list_trajectories",
            autospec=True,
            side_effect=TrajectoryBuilder.list_trajectories,
        ) as walk:
            found = self.builder.get_trajectory(NAME)

        self.assertEqual("/Other/trajectories/" + NAME, found.path)
        walk.assert_called_once()

    async def test_a_removed_trajectory_is_gone_for_every_builder(self):
        await self.builder.create_trajectory_async(_data(3))
        self.builder.remove_trajectory(NAME)

        valid, _ = TrajectoryBuilder().is_trajectory_valid(NAME)

        self.assertFalse(valid)

    async def test_create_trajectory_refuses_a_duplicate(self):
        self.builder.create_trajectory(_data(3))
        with self.assertRaises(ValueError):
            self.builder.create_trajectory(_data(3))

    def _container_transform(self):
        return UsdGeom.Xformable(
            self.stage.GetPrimAtPath(TRAJECTORY)
        ).GetLocalTransformation()

    async def test_moving_a_drawn_trajectory_places_it_as_drawing_it_there_does(self):
        pose = [250.0, -100.0, 50.0, 0.0, 0.0, 0.5]
        self.builder.draw_trajectory(
            _data(3).model_copy(update={"container_pose": pose})
        )
        drawn_there = self._container_transform()
        origin = [0.0] * 6
        self.builder.draw_trajectory(
            _data(3).model_copy(update={"container_pose": origin})
        )
        self.assertNotEqual(drawn_there, self._container_transform())
        _tag(self.stage, CURVE)

        moved = self.builder.set_container_pose(PARENT, NAME, pose)

        self.assertTrue(moved)
        now = self._container_transform()
        for row in range(4):
            for column in range(4):
                self.assertAlmostEqual(drawn_there[row][column], now[row][column])
        # Moved, not drawn again: the curve prim is the same one.
        self.assertTrue(_tagged(self.stage, CURVE))

    async def test_a_trajectory_that_is_not_drawn_is_not_moved(self):
        self.assertFalse(
            self.builder.set_container_pose(
                PARENT, NAME, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            )
        )
