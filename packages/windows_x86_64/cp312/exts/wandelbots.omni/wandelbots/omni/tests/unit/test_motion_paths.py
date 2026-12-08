"""Tests for the NOVA path variants built from a pose's path options."""

from __future__ import annotations

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.motion_paths import (
    MotionTarget,
    PathBuildError,
    build_motion_command,
    build_motion_path,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    DirectionConstraintConfig,
    PathOptions,
)

from .test_fixtures import make_kinematic_configuration


def _pose(x: float) -> wb_v2_models.Pose:
    return wb_v2_models.Pose(position=[x, 0.0, 300.0], orientation=[0.0, 3.14, 0.0])


_TARGET = _pose(600.0)
_POSES = {
    "/World/via": _pose(500.0),
    "/World/c1": _pose(400.0),
    "/World/c2": _pose(450.0),
}
_JOINTS = [0.0, -1.57, 1.57, 0.0, 1.57, 0.0]


def _resolve(prim_path: str) -> wb_v2_models.Pose | None:
    return _POSES.get(prim_path)


def _target(motion_type: str, **fields) -> MotionTarget:
    fields.setdefault("path_options", PathOptions())
    return MotionTarget(pose=_TARGET, motion_type=motion_type, **fields)


def _path(target: MotionTarget):
    return build_motion_path(target, _resolve).actual_instance


class TestBuildMotionPath(omni.kit.test.AsyncTestCase):
    async def test_cartesian_ptp_pins_the_branch_only_when_asked(self):
        configuration = make_kinematic_configuration()
        loose = _path(
            _target("PathCartesianPTP", kinematic_configuration=configuration)
        )
        pinned = _path(
            _target(
                "PathCartesianPTP",
                kinematic_configuration=configuration,
                path_options=PathOptions(pin_kinematic_branch=True),
            )
        )

        self.assertIsInstance(loose, wb_v2_models.PathCartesianPTP)
        self.assertEqual(loose.target_pose, _TARGET)
        self.assertIsNone(loose.kinematic_configuration)
        self.assertEqual(pinned.kinematic_configuration, configuration)

    async def test_line_path(self):
        self.assertIsInstance(_path(_target("PathLine")), wb_v2_models.PathLine)

    async def test_an_unknown_type_cannot_be_built(self):
        with self.assertRaises(PathBuildError):
            _path(_target("SomethingNew"))

    async def test_joint_ptp_takes_its_joint_configuration(self):
        path = _path(_target("PathJointPTP", joint_position=_JOINTS))

        self.assertIsInstance(path, wb_v2_models.PathJointPTP)
        self.assertEqual(path.target_joint_position, _JOINTS)

    async def test_joint_ptp_without_a_solution_cannot_be_built(self):
        with self.assertRaises(PathBuildError):
            _path(_target("PathJointPTP"))

    async def test_circle_takes_the_via_pose_from_its_prim(self):
        path = _path(
            _target(
                "PathCircle", path_options=PathOptions(via_pose_prim_path="/World/via")
            )
        )

        self.assertIsInstance(path, wb_v2_models.PathCircle)
        self.assertEqual(path.via_pose, _POSES["/World/via"])
        self.assertEqual(path.target_pose, _TARGET)

    async def test_circle_without_a_via_pose_cannot_be_built(self):
        with self.assertRaises(PathBuildError):
            _path(_target("PathCircle"))
        with self.assertRaises(PathBuildError):
            _path(
                _target(
                    "PathCircle", path_options=PathOptions(via_pose_prim_path="/gone")
                )
            )

    async def test_spline_ends_at_the_target_with_parameter_one(self):
        options = PathOptions(
            control_pose_prim_paths=["/World/c1", "/World/c2"],
            control_path_parameters=[0.25, 0.6],
        )
        path = _path(_target("PathCubicSpline", path_options=options))

        self.assertIsInstance(path, wb_v2_models.PathCubicSpline)
        self.assertEqual(
            [(p.pose, p.path_parameter) for p in path.parameters],
            [(_POSES["/World/c1"], 0.25), (_POSES["/World/c2"], 0.6), (_TARGET, 1.0)],
        )

    async def test_spline_spreads_missing_parameters_evenly(self):
        options = PathOptions(control_pose_prim_paths=["/World/c1", "/World/c2"])
        path = _path(_target("PathCubicSpline", path_options=options))

        parameters = [p.path_parameter for p in path.parameters]
        self.assertAlmostEqual(parameters[0], 1 / 3)
        self.assertAlmostEqual(parameters[1], 2 / 3)
        self.assertAlmostEqual(parameters[2], 1.0)

    async def test_spline_spreads_all_parameters_when_only_some_are_stored(self):
        options = PathOptions(
            control_pose_prim_paths=["/World/c1", "/World/c2"],
            control_path_parameters=[0.9],
        )
        path = _path(_target("PathCubicSpline", path_options=options))

        parameters = [p.path_parameter for p in path.parameters]
        self.assertAlmostEqual(parameters[0], 1 / 3)
        self.assertAlmostEqual(parameters[1], 2 / 3)

    async def test_spline_needs_every_control_pose(self):
        with self.assertRaises(PathBuildError):
            _path(_target("PathCubicSpline"))
        with self.assertRaises(PathBuildError):
            _path(
                _target(
                    "PathCubicSpline",
                    path_options=PathOptions(control_pose_prim_paths=["/gone"]),
                )
            )

    async def test_constrained_cartesian_ptp_carries_rotation_and_constraint(self):
        options = PathOptions(
            direction_constraint=DirectionConstraintConfig(
                world=[0.0, 0.0, 1.0], tcp=[0.0, 0.0, -1.0], tolerance_deg=7.5
            ),
            constrained_orientation_deg=30.0,
        )
        path = _path(
            _target("PathDirectionConstrainedCartesianPTP", path_options=options)
        )

        self.assertIsInstance(path, wb_v2_models.PathDirectionConstrainedCartesianPTP)
        self.assertEqual(path.target_pose.position, _TARGET.position)
        self.assertEqual(path.target_pose.orientation, 30.0)
        self.assertEqual(path.constraint.world, [0.0, 0.0, 1.0])
        self.assertEqual(path.constraint.tcp, [0.0, 0.0, -1.0])
        self.assertEqual(path.constraint.tolerance, 7.5)
        self.assertEqual(path.constraint.constraint_name, "DirectionConstraint")

    async def test_constrained_paths_default_to_keeping_the_tool_down(self):
        path = _path(_target("PathDirectionConstrainedCartesianPTP"))

        self.assertEqual(path.constraint.world, [0.0, 0.0, 1.0])
        self.assertEqual(path.constraint.tcp, [0.0, 0.0, -1.0])
        self.assertEqual(path.target_pose.orientation, 0.0)

    async def test_constrained_joint_ptp_needs_a_solution(self):
        path = _path(
            _target("PathDirectionConstrainedJointPTP", joint_position=_JOINTS)
        )
        self.assertIsInstance(path, wb_v2_models.PathDirectionConstrainedJointPTP)
        self.assertEqual(path.target_joint_position, _JOINTS)

        with self.assertRaises(PathBuildError):
            _path(_target("PathDirectionConstrainedJointPTP"))

    async def test_command_carries_blending_and_limits(self):
        blending = wb_v2_models.MotionCommandBlending(
            wb_v2_models.BlendingAuto(
                min_velocity_in_percent=40, blending_name="BlendingAuto"
            )
        )
        limits = wb_v2_models.LimitsOverride(tcp_velocity_limit=100.0)

        command = build_motion_command(
            _target("PathLine", blending=blending, limits_override=limits), _resolve
        )

        self.assertIsInstance(command.path.actual_instance, wb_v2_models.PathLine)
        self.assertEqual(command.blending, blending)
        self.assertEqual(command.limits_override, limits)
