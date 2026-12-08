"""Joint limits: the range maths, reading them from NOVA, and drawing them."""

import asyncio
import math

import numpy as np
from unittest.mock import patch

import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade

from wandelbots.omni.core.joint_limits.limits import (
    JointLimit,
    LimitState,
    joint_limits_from_description,
)
import wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service as service_module
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service import (
    JointLimitService,
)
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limits_section import (
    JointLimitsSection,
)
from wandelbots.omni.visualization.joint_limits import (
    author_joint_limits,
    joint_limits_owner,
    joint_limits_path,
    joint_limits_visible,
    read_joint_angle,
    read_joint_position,
    set_joint_limits_visible,
    update_joint_limits,
)

ROBOT = "/World/robot"


def _description(*ranges):
    joints = [
        wb_v2_models.JointLimits(
            position=wb_v2_models.LimitRange(lower_limit=low, upper_limit=high)
        )
        for low, high in ranges
    ]
    return wb_v2_models.MotionGroupDescription(
        motion_group_model="test",
        operation_limits=wb_v2_models.OperationLimits(
            auto_limits=wb_v2_models.LimitSet(joints=joints)
        ),
    )


class TestJointLimitLogic(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.limit = JointLimit(name="joint_1", lower=-1.0, upper=1.0)

    async def test_fraction_runs_from_lower_to_upper_limit(self):
        self.assertAlmostEqual(0.0, self.limit.fraction(-1.0))
        self.assertAlmostEqual(0.5, self.limit.fraction(0.0))
        self.assertAlmostEqual(1.0, self.limit.fraction(1.0))
        self.assertAlmostEqual(1.25, self.limit.fraction(1.5))

    async def test_state_within_near_and_outside(self):
        self.assertEqual(LimitState.WITHIN, self.limit.state(0.0))
        self.assertEqual(LimitState.NEAR, self.limit.state(0.95))
        self.assertEqual(LimitState.NEAR, self.limit.state(-0.95))
        self.assertEqual(LimitState.OUTSIDE, self.limit.state(1.2))
        self.assertEqual(LimitState.OUTSIDE, self.limit.state(-1.2))

    async def test_a_joint_resting_on_a_limit_is_near_not_outside(self):
        self.assertEqual(LimitState.NEAR, self.limit.state(1.0))
        self.assertEqual(LimitState.NEAR, self.limit.state(1.0 + 1e-5))

    async def test_state_without_a_position_is_unknown(self):
        self.assertEqual(LimitState.UNKNOWN, self.limit.state(None))

    async def test_limits_take_the_names_of_the_joints_in_order(self):
        limits = joint_limits_from_description(
            _description((-1.0, 1.0), (-2.0, 0.5)), ["joint_1", "joint_2"]
        )
        self.assertEqual(
            [JointLimit("joint_1", -1.0, 1.0), JointLimit("joint_2", -2.0, 0.5)],
            limits,
        )

    async def test_a_different_joint_count_gives_no_limits(self):
        description = _description((-1.0, 1.0), (-2.0, 0.5))
        self.assertIsNone(joint_limits_from_description(description, ["joint_1"]))

    async def test_a_joint_without_a_range_gives_no_limits(self):
        description = _description((-1.0, 1.0))
        description.operation_limits.auto_limits.joints[0].position = None
        self.assertIsNone(joint_limits_from_description(description, ["joint_1"]))


class TestJointLimitsInStage(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestJointLimitsInStage")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        link_1 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_1")
        link_1.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.5))
        self.link_1_rotation = link_1.AddRotateYOp()
        self.link_1_rotation.Set(0.0)
        self.joint = self._revolute(
            f"{ROBOT}/joint_1",
            "Y",
            body0=f"{ROBOT}/link_0",
            body1=f"{ROBOT}/link_1",
            position0=Gf.Vec3f(0.0, 0.0, 0.5),
        )
        self.limits = [JointLimit("joint_1", math.radians(-90.0), math.radians(60.0))]

    def _revolute(self, path, axis, body0, body1, position0, rotation0=None):
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, path)
        joint.CreateAxisAttr(axis)
        joint.CreateBody0Rel().SetTargets([body0])
        joint.CreateBody1Rel().SetTargets([body1])
        joint.CreateLocalPos0Attr(position0)
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
        if rotation0 is not None:
            joint.CreateLocalRot0Attr(rotation0)
            joint.CreateLocalRot1Attr(rotation0)
        return joint

    def _author(self):
        return author_joint_limits(self.stage, ROBOT, [f"{ROBOT}/joint_1"], self.limits)

    def _world(self, path):
        return UsdGeom.Xformable(
            self.stage.GetPrimAtPath(path)
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    async def test_the_angle_is_read_from_where_the_bodies_sit(self):
        self.link_1_rotation.Set(30.0)
        angle = read_joint_angle(self.stage, f"{ROBOT}/joint_1")
        self.assertAlmostEqual(math.radians(30.0), angle, places=5)
        self.link_1_rotation.Set(-45.0)
        angle = read_joint_angle(self.stage, f"{ROBOT}/joint_1")
        self.assertAlmostEqual(math.radians(-45.0), angle, places=5)

    async def test_the_angle_follows_a_joint_frame_that_is_turned_on_the_body(self):
        # An axis X joint whose frame is turned a quarter turn about z, so the
        # axis lies along the world y axis.
        quarter_turn = Gf.Quatf(math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        self._revolute(
            f"{ROBOT}/joint_turned",
            "X",
            body0=f"{ROBOT}/link_0",
            body1=f"{ROBOT}/link_1",
            position0=Gf.Vec3f(0.0, 0.0, 0.5),
            rotation0=quarter_turn,
        )
        self.link_1_rotation.Set(40.0)
        angle = read_joint_angle(self.stage, f"{ROBOT}/joint_turned")
        self.assertAlmostEqual(math.radians(40.0), angle, places=5)

    async def test_no_angle_for_a_joint_that_is_not_revolute(self):
        UsdPhysics.FixedJoint.Define(self.stage, f"{ROBOT}/joint_fixed")
        self.assertIsNone(read_joint_angle(self.stage, f"{ROBOT}/joint_fixed"))

    async def test_drawing_adds_one_ring_pair_per_rotary_joint(self):
        UsdPhysics.FixedJoint.Define(self.stage, f"{ROBOT}/joint_fixed")
        group = author_joint_limits(
            self.stage,
            ROBOT,
            [f"{ROBOT}/joint_fixed", f"{ROBOT}/joint_1"],
            [JointLimit("fixed", 0.0, 0.0), self.limits[0]],
        )
        self.assertEqual(joint_limits_path(ROBOT), group)
        children = [
            child.GetName()
            for child in self.stage.GetPrimAtPath(group).GetChildren()
            if child.GetName().startswith("Joint_")
        ]
        self.assertEqual(["Joint_1"], children)

    def _ring_angles(self, name):
        mesh = UsdGeom.Mesh(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/{name}")
        )
        return [math.atan2(point[1], point[0]) for point in mesh.GetPointsAttr().Get()]

    async def test_the_allowed_ring_spans_the_allowed_range(self):
        self._author()
        angles = self._ring_angles("Allowed")
        self.assertAlmostEqual(self.limits[0].lower, min(angles), places=5)
        self.assertAlmostEqual(self.limits[0].upper, max(angles), places=5)

    async def test_only_the_allowed_range_is_drawn(self):
        self._author()
        group = self.stage.GetPrimAtPath(joint_limits_path(ROBOT))
        self.assertFalse(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Blocked")
        )
        self.assertFalse(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Looks/Blocked")
        )
        drawn = {
            prim.GetName() for prim in Usd.PrimRange(group) if prim.IsA(UsdGeom.Gprim)
        }
        self.assertEqual({"Allowed", "Bar", "Boundary"}, drawn)

    async def test_the_ring_is_a_narrow_band(self):
        self._author()
        radii = _radii(self.stage, "Allowed")
        self.assertAlmostEqual(0.28, min(radii), places=4)
        self.assertAlmostEqual(0.34, max(radii), places=4)

    async def test_the_needle_reaches_a_little_past_the_ring(self):
        self._author()
        needle = _radii(self.stage, "Needle/Bar")
        self.assertGreater(max(needle), 0.34)
        self.assertLess(max(needle), 0.40)

    async def test_a_joint_that_may_turn_almost_all_the_way_draws_all_but_its_gap(self):
        author_joint_limits(
            self.stage,
            ROBOT,
            [f"{ROBOT}/joint_1"],
            [JointLimit("joint_1", math.radians(-179.0), math.radians(179.0))],
        )
        self.assertAlmostEqual(
            math.radians(358.0), _arc_span(self.stage, "Allowed"), places=3
        )

    async def test_a_joint_that_may_turn_all_the_way_gets_the_whole_circle(self):
        author_joint_limits(
            self.stage,
            ROBOT,
            [f"{ROBOT}/joint_1"],
            [JointLimit("joint_1", -math.pi, math.pi)],
        )
        self.assertAlmostEqual(
            2.0 * math.pi, _arc_span(self.stage, "Allowed"), places=3
        )

    async def test_the_rings_sit_on_the_joint_with_their_z_axis_on_the_joint_axis(self):
        self._author()
        world = self._world(f"{joint_limits_path(ROBOT)}/Joint_0")
        self.assertTrue(
            Gf.IsClose(Gf.Vec3d(0.0, 0.0, 0.5), world.ExtractTranslation(), 1e-6)
        )
        z_axis = world.TransformDir(Gf.Vec3d(0.0, 0.0, 1.0))
        self.assertTrue(Gf.IsClose(Gf.Vec3d(0.0, 1.0, 0.0), z_axis, 1e-6))

    async def test_the_rings_sit_on_the_joint_when_the_robot_is_moved(self):
        UsdGeom.Xformable(self.stage.GetPrimAtPath(ROBOT)).AddTranslateOp().Set(
            Gf.Vec3d(2.0, 0.0, 0.0)
        )
        self._author()
        world = self._world(f"{joint_limits_path(ROBOT)}/Joint_0")
        self.assertTrue(
            Gf.IsClose(Gf.Vec3d(2.0, 0.0, 0.5), world.ExtractTranslation(), 1e-6)
        )

    async def test_an_update_follows_the_joint_when_the_robot_moves(self):
        self._author()
        base = UsdGeom.Xformable(self.stage.GetPrimAtPath(f"{ROBOT}/link_0"))
        base.AddTranslateOp().Set(Gf.Vec3d(1.0, 0.0, 0.0))
        update_joint_limits(self.stage, ROBOT)
        world = self._world(f"{joint_limits_path(ROBOT)}/Joint_0")
        self.assertTrue(
            Gf.IsClose(Gf.Vec3d(1.0, 0.0, 0.5), world.ExtractTranslation(), 1e-6)
        )

    async def test_the_needle_shows_the_angle_of_the_joint(self):
        # With the asset's own range inside half a turn, the bodies tell the
        # position without doubt.
        self.joint.CreateLowerLimitAttr(-170.0)
        self.joint.CreateUpperLimitAttr(170.0)
        self._author()
        self.link_1_rotation.Set(25.0)
        angles = update_joint_limits(self.stage, ROBOT)
        self.assertAlmostEqual(math.radians(25.0), angles[0], places=5)
        needle = UsdGeom.Xformable(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Needle")
        )
        self.assertAlmostEqual(25.0, needle.GetOrderedXformOps()[0].Get(), places=3)

    async def test_given_angles_win_over_the_stage(self):
        self._author()
        angles = update_joint_limits(self.stage, ROBOT, [math.radians(-10.0)])
        self.assertAlmostEqual(math.radians(-10.0), angles[0], places=6)

    async def test_hiding_and_showing_the_joint_limits(self):
        self.assertIsNone(joint_limits_visible(self.stage, ROBOT))
        self._author()
        self.assertTrue(joint_limits_visible(self.stage, ROBOT))
        self.assertTrue(set_joint_limits_visible(self.stage, ROBOT, False))
        self.assertFalse(joint_limits_visible(self.stage, ROBOT))

    async def test_drawing_again_keeps_the_group_hidden_and_does_not_double_it(self):
        self._author()
        set_joint_limits_visible(self.stage, ROBOT, False)
        self._author()
        self.assertFalse(joint_limits_visible(self.stage, ROBOT))
        group = self.stage.GetPrimAtPath(joint_limits_path(ROBOT))
        joints = [c for c in group.GetChildren() if c.GetName().startswith("Joint_")]
        self.assertEqual(1, len(joints))

    async def test_a_prim_that_is_not_ours_is_left_alone(self):
        UsdGeom.Xform.Define(self.stage, joint_limits_path(ROBOT))
        UsdGeom.Xform.Define(self.stage, f"{joint_limits_path(ROBOT)}/CustomerData")
        self.assertIsNone(self._author())
        self.assertTrue(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/CustomerData")
        )
        self.assertIsNone(joint_limits_visible(self.stage, ROBOT))
        self.assertFalse(set_joint_limits_visible(self.stage, ROBOT, True))


class TestJointLimitsInInspector(omni.kit.test.AsyncTestCase):
    """The service reads and draws the limits, the section lists them."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_1")
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{ROBOT}/joint_1")
        joint.CreateAxisAttr("Z")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        # An asset range inside half a turn leaves no doubt about the position.
        joint.CreateLowerLimitAttr(-170.0)
        joint.CreateUpperLimitAttr(170.0)
        MotionGroupConfiguration(
            name="0@controller",
            prim_path=ROBOT,
            enabled=True,
            motion_stream_configuration=MotionStreamConfiguration(
                host="nova.example.com",
                secure_connection=False,
                cell="cell",
                controller="controller",
                motion_group="0@controller",
            ),
        ).apply_to_prim(self.stage)
        self.config = get_motion_group_configuration_from_prim(
            self.stage.GetPrimAtPath(ROBOT)
        )
        self.fetched = 0

        async def fetch(_configuration, joint_names):
            self.fetched += 1
            return [JointLimit(name, -1.0, 1.0) for name in joint_names]

        self._patches = [
            patch.object(service_module, "fetch_joint_limits", fetch),
            patch.object(
                service_module,
                "motion_group_joint_paths",
                lambda _prim: [f"{ROBOT}/joint_1"],
            ),
        ]
        for started in self._patches:
            started.start()
        self.service = JointLimitService()
        self.addCleanup(self.service.stop_following)
        # A frame builds its rows when it is drawn, so the section needs a
        # window that is shown.
        self.window = ui.Window("Test Joint Limits", width=500, height=500)
        with self.window.frame:
            self.section = JointLimitsSection(self.service)

    async def tearDown(self):
        self.section.destroy()
        self.window.destroy()
        for started in self._patches:
            started.stop()
        await omni.usd.get_context().new_stage_async()

    async def _settle(self):
        for _ in range(10):
            await omni.kit.app.get_app().next_update_async()

    def _other_controller(self):
        other = self.config.model_copy(deep=True)
        other.motion_stream_configuration.controller = "other"
        return other

    async def test_the_limits_are_read_once_per_robot(self):
        await self.service.load(self.config)
        await self.service.load(self.config)
        limit_set = self.service.limit_set(self.config)
        self.assertEqual(1, self.fetched)
        self.assertEqual((f"{ROBOT}/joint_1",), limit_set.joint_paths)
        self.assertEqual("joint_1", limit_set.limits[0].name)

    async def test_another_controller_on_the_same_prim_is_read_again(self):
        await self.service.load(self.config)
        await self.service.load(self._other_controller())
        self.assertEqual(2, self.fetched)

    async def test_a_stage_that_closes_during_a_tick_ends_the_following(self):
        await self.service.show(self.config, True)
        self.assertTrue(self.service.following(ROBOT))

        def expired(*_args):
            raise Tf.CppException("Used expired prim")

        with patch.object(service_module, "joint_limits_visible", expired):
            for _ in range(10):
                await omni.kit.app.get_app().next_update_async()

        self.assertFalse(self.service.following(ROBOT))

    async def test_showing_draws_the_limits_and_hiding_hides_them(self):
        self.assertTrue(await self.service.show(self.config, True))
        self.assertTrue(joint_limits_visible(self.stage, ROBOT))
        self.assertTrue(await self.service.show(self.config, False))
        self.assertFalse(joint_limits_visible(self.stage, ROBOT))

    async def test_nothing_is_drawn_when_nova_states_no_limits(self):
        async def no_limits(_configuration, _names):
            return None

        with patch.object(service_module, "fetch_joint_limits", no_limits):
            self.assertFalse(await self.service.show(self.config, True))
        self.assertIsNone(joint_limits_visible(self.stage, ROBOT))

    async def test_limits_drawn_for_another_controller_are_drawn_again(self):
        await self.service.show(self.config, True)
        other = self._other_controller()
        other.apply_to_prim(self.stage)
        await self.service.show(other, True)
        self.assertEqual(
            "/".join(self.service.identity(other)),
            joint_limits_owner(self.stage, ROBOT),
        )

    async def test_the_section_lists_one_row_per_joint(self):
        self.section.set_motion_group(self.config)
        await self._settle()
        self.assertEqual(["0.0"], self.section.joint_values)


def _connected(stage, controller):
    config = MotionGroupConfiguration(
        name=f"0@{controller}",
        prim_path=ROBOT,
        enabled=True,
        motion_stream_configuration=MotionStreamConfiguration(
            host="nova.example.com",
            secure_connection=False,
            cell="cell",
            controller=controller,
            motion_group=f"0@{controller}",
        ),
    )
    config.apply_to_prim(stage)
    return config


def _radii(stage, name):
    mesh = UsdGeom.Mesh(
        stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/{name}")
    )
    return [math.hypot(point[0], point[1]) for point in mesh.GetPointsAttr().Get()]


def _arc_span(stage, name):
    """The angle a ring covers, following its outer edge round."""
    mesh = UsdGeom.Mesh(
        stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/{name}")
    )
    points = list(mesh.GetPointsAttr().Get())[1::2]
    angles = np.unwrap([math.atan2(point[1], point[0]) for point in points])
    return float(abs(angles[-1] - angles[0]))


def _ring_extent(stage, name="Allowed"):
    mesh = UsdGeom.Mesh(
        stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/{name}")
    )
    angles = [math.atan2(point[1], point[0]) for point in mesh.GetPointsAttr().Get()]
    return min(angles), max(angles)


class TestJointLimitServiceLifecycle(omni.kit.test.AsyncTestCase):
    """What the service draws follows the connection and the limits NOVA has."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        for name in ("link_0", "link_1"):
            UsdGeom.Xform.Define(self.stage, f"{ROBOT}/{name}")
        UsdPhysics.FixedJoint.Define(self.stage, f"{ROBOT}/root_joint")
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{ROBOT}/joint_1")
        joint.CreateAxisAttr("Z")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        self.config_a = _connected(self.stage, "a")
        self.requested_names = []
        self.limits_for = {"a": (-2.0, 2.0), "b": (-0.5, 0.5)}
        self.answer_with_limits = True

        async def fetch(configuration, joint_names):
            self.requested_names.append(list(joint_names))
            if not self.answer_with_limits:
                return None
            low, high = self.limits_for[configuration.controller]
            return [JointLimit(name, low, high) for name in joint_names]

        self._patches = [
            patch.object(service_module, "fetch_joint_limits", fetch),
            patch.object(
                service_module,
                "motion_group_joint_paths",
                lambda _prim: [f"{ROBOT}/root_joint", f"{ROBOT}/joint_1"],
            ),
        ]
        for started in self._patches:
            started.start()
        self.service = JointLimitService()
        self.addCleanup(self.service.stop_following)

    async def tearDown(self):
        for started in self._patches:
            started.stop()
        await omni.usd.get_context().new_stage_async()

    async def test_limits_are_paired_with_the_movable_joints_only(self):
        limit_set = await self.service.load(self.config_a)
        self.assertEqual([["joint_1"]], self.requested_names)
        self.assertEqual((f"{ROBOT}/joint_1",), limit_set.joint_paths)

    async def test_rings_drawn_for_another_connection_are_not_taken_for_this_one(self):
        await self.service.show(self.config_a, True)
        config_b = _connected(self.stage, "b")
        await self.service.load(config_b)
        self.assertFalse(self.service.is_shown(config_b))

        self.service.resume(config_b)

        self.assertTrue(self.service.is_shown(config_b))
        low, high = _ring_extent(self.stage)
        self.assertAlmostEqual(0.5, high, places=5)
        self.assertAlmostEqual(-0.5, low, places=5)
        self.assertFalse(self.service.is_shown(self.config_a))

    async def test_a_refresh_without_usable_limits_hides_the_old_rings(self):
        await self.service.show(self.config_a, True)
        self.assertTrue(self.service.is_following(self.config_a))
        self.answer_with_limits = False

        await self.service.redraw(self.config_a)

        self.assertFalse(joint_limits_visible(self.stage, ROBOT))
        self.assertFalse(self.service.is_following(self.config_a))
        self.assertFalse(self.service.is_shown(self.config_a))


def _joint_stage(name):
    stage = Usd.Stage.CreateInMemory(name)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, ROBOT)
    UsdGeom.Xform.Define(stage, f"{ROBOT}/link_0")
    link_1 = UsdGeom.Xform.Define(stage, f"{ROBOT}/link_1")
    link_1.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.5))
    turn = link_1.AddRotateYOp()
    turn.Set(0.0)
    for index in (1, 2):
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/joint_{index}")
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.5))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
    return stage, turn


class TestJointLimitsRedrawn(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage, _turn = _joint_stage("TestJointLimitsRedrawn")
        self.paths = [f"{ROBOT}/joint_1", f"{ROBOT}/joint_2"]

    def _draw(self, limits):
        return author_joint_limits(self.stage, ROBOT, self.paths[: len(limits)], limits)

    async def test_rings_from_a_sublayer_are_replaced_without_errors(self):
        sublayer = Sdf.Layer.CreateAnonymous("rings.usda")
        self.stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        wide = [JointLimit("joint_1", -2.0, 2.0), JointLimit("joint_2", -1.0, 1.0)]
        with Usd.EditContext(self.stage, Usd.EditTarget(sublayer)):
            self._draw(wide)

        self.assertIsNotNone(self._draw([JointLimit("joint_1", -0.5, 0.5)]))

        low, high = _ring_extent(self.stage)
        self.assertAlmostEqual(0.5, high, places=5)
        self.assertTrue(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0").IsActive()
        )
        self.assertFalse(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_1").IsActive()
        )

    async def test_every_ring_and_the_needle_cast_no_shadow(self):
        self._draw([JointLimit("joint_1", -1.0, 1.0)])
        group = self.stage.GetPrimAtPath(joint_limits_path(ROBOT))
        drawn = [prim for prim in Usd.PrimRange(group) if prim.IsA(UsdGeom.Gprim)]
        names = {prim.GetName() for prim in drawn}
        self.assertEqual({"Allowed", "Bar", "Boundary"}, names)
        for prim in drawn:
            prim.GetAttribute("primvars:doNotCastShadows").Set(False)
        self._draw([JointLimit("joint_1", -1.0, 1.0)])
        for prim in drawn:
            attribute = prim.GetAttribute("primvars:doNotCastShadows")
            self.assertTrue(attribute and attribute.Get(), prim.GetPath())


class TestJointLimitsFromAnEarlierVersion(omni.kit.test.AsyncTestCase):
    """A group saved when the ring still had a blocked part: drawing it again
    must not leave that part in the viewport."""

    async def setUp(self):
        self.stage, _turn = _joint_stage("TestJointLimitsFromAnEarlierVersion")
        self.paths = [f"{ROBOT}/joint_1"]
        self.limits = [JointLimit("joint_1", -1.0, 1.0)]
        self.joint = f"{joint_limits_path(ROBOT)}/Joint_0"

    def _draw(self):
        return author_joint_limits(self.stage, ROBOT, self.paths, self.limits)

    def _write_retired_parts(self):
        UsdGeom.Mesh.Define(self.stage, f"{self.joint}/Blocked")
        UsdGeom.Xform.Define(self.stage, f"{self.joint}/Leftover")
        UsdShade.Material.Define(
            self.stage, f"{joint_limits_path(ROBOT)}/Looks/Blocked"
        )

    def _active(self, path):
        prim = self.stage.GetPrimAtPath(path)
        return bool(prim) and prim.IsActive()

    def _active_names(self):
        group = self.stage.GetPrimAtPath(joint_limits_path(ROBOT))
        return {prim.GetName() for prim in Usd.PrimRange(group)}

    async def test_a_blocked_ring_drawn_by_an_earlier_version_is_switched_off(self):
        self._draw()
        self._write_retired_parts()

        self._draw()

        self.assertFalse(self._active(f"{self.joint}/Blocked"))
        self.assertNotIn("Blocked", self._active_names())

    async def test_whatever_else_the_new_version_does_not_draw_is_switched_off(self):
        self._draw()
        self._write_retired_parts()

        self._draw()

        self.assertFalse(self._active(f"{self.joint}/Leftover"))

    async def test_the_retired_blocked_look_is_switched_off(self):
        self._draw()
        self._write_retired_parts()

        self._draw()

        self.assertFalse(self._active(f"{joint_limits_path(ROBOT)}/Looks/Blocked"))

    async def test_what_the_new_version_draws_stays_on(self):
        self._draw()
        self._write_retired_parts()

        self._draw()

        self.assertTrue(self._active(f"{self.joint}/Allowed"))
        self.assertTrue(self._active(f"{self.joint}/Boundary"))
        self.assertTrue(self._active(f"{self.joint}/Needle/Bar"))
        self.assertTrue(self._active(f"{joint_limits_path(ROBOT)}/Looks/Allowed"))

    async def test_a_retired_part_is_hidden_before_it_is_switched_off(self):
        self._draw()
        self._write_retired_parts()

        self._draw()

        blocked = self.stage.GetPrimAtPath(f"{self.joint}/Blocked")
        self.assertEqual(
            UsdGeom.Tokens.invisible,
            UsdGeom.Imageable(blocked).GetVisibilityAttr().Get(),
        )

    async def test_a_blocked_ring_from_a_sublayer_is_switched_off_too(self):
        sublayer = Sdf.Layer.CreateAnonymous("earlier.usda")
        self.stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(self.stage, Usd.EditTarget(sublayer)):
            self._draw()
            self._write_retired_parts()
        self.assertTrue(self._active(f"{self.joint}/Blocked"))

        self._draw()

        self.assertFalse(self._active(f"{self.joint}/Blocked"))
        self.assertFalse(self._active(f"{joint_limits_path(ROBOT)}/Looks/Blocked"))
        self.assertNotIn("Blocked", self._active_names())
        self.assertTrue(self._active(f"{self.joint}/Allowed"))

    async def test_a_ring_from_a_reference_is_switched_off_too(self):
        legacy = Sdf.Layer.CreateAnonymous("legacy.usda")
        legacy.ImportFromString(
            "#usda 1.0\n"
            'def Xform "Rings"\n{\n'
            '    def Xform "Joint_0"\n    {\n'
            '        def Mesh "Blocked"\n        {\n        }\n'
            "    }\n}\n"
        )
        self._draw()
        self.stage.GetPrimAtPath(self.joint).GetReferences().AddReference(
            legacy.identifier, "/Rings/Joint_0"
        )
        self.assertTrue(self._active(f"{self.joint}/Blocked"))

        self._draw()

        self.assertFalse(self._active(f"{self.joint}/Blocked"))


class TestJointPositionWinding(omni.kit.test.AsyncTestCase):
    """Where a joint stands, when the bodies only tell its angle modulo a turn.

    A winding counts as known only when something establishes it: the measured
    joint state while the simulation runs, or the asset's own limits when they
    admit one winding. An earlier reading never does.
    """

    async def setUp(self):
        self.stage, self.turn = _joint_stage("TestJointPositionWinding")
        self.path = f"{ROBOT}/joint_1"

    def _asset_limits(self, lower, upper):
        joint = UsdPhysics.RevoluteJoint(self.stage.GetPrimAtPath(self.path))
        joint.CreateLowerLimitAttr(lower)
        joint.CreateUpperLimitAttr(upper)

    def _joint_state(self, degrees):
        self.stage.GetPrimAtPath(self.path).CreateAttribute(
            "state:angular:physics:position", Sdf.ValueTypeNames.Float
        ).Set(degrees)

    def _position(self, limit=None, **options):
        return read_joint_position(self.stage, self.path, limit, **options)

    async def test_the_asset_limits_that_admit_one_winding_give_the_position(self):
        self._asset_limits(180.0, 360.0)
        self.turn.Set(270.0)
        limit = JointLimit("joint_1", math.radians(180.0), math.radians(360.0))
        self.assertAlmostEqual(math.radians(270.0), self._position(limit), places=5)

    async def test_a_joint_state_is_used_while_the_simulation_runs(self):
        self.turn.Set(270.0)
        self._joint_state(270.0)
        position = self._position(trust_joint_state=True)
        self.assertAlmostEqual(math.radians(270.0), position, places=5)

    async def test_a_joint_state_is_not_used_while_the_simulation_is_stopped(self):
        self.turn.Set(-90.0)
        self._joint_state(270.0)
        self.assertIsNone(self._position())

    async def test_a_joint_state_that_disagrees_with_the_bodies_is_stale(self):
        self._asset_limits(-170.0, 170.0)
        self.turn.Set(10.0)
        self._joint_state(130.0)
        position = self._position(trust_joint_state=True)
        self.assertAlmostEqual(math.radians(10.0), position, places=5)

    async def test_a_body_at_minus_90_is_not_taken_for_one_at_270_in_a_range_without_the_other(
        self,
    ):
        self.turn.Set(-90.0)
        limit = JointLimit("joint_1", math.radians(-180.0), math.radians(180.0))
        self.assertIsNone(self._position(limit))

    async def test_asset_limits_within_half_a_turn_make_the_reading_certain(self):
        self._asset_limits(-170.0, 170.0)
        self.turn.Set(100.0)
        limit = JointLimit("joint_1", math.radians(-185.0), math.radians(185.0))
        self.assertAlmostEqual(math.radians(100.0), self._position(limit), places=5)

    async def test_a_reading_that_two_windings_fit_is_unknown(self):
        self.turn.Set(178.0)
        limit = JointLimit("joint_1", math.radians(-184.9), math.radians(184.9))
        self.assertIsNone(self._position(limit))

    async def test_an_asset_range_wide_enough_for_two_windings_leaves_the_position_unknown(
        self,
    ):
        self._asset_limits(-350.0, 350.0)
        self.turn.Set(-90.0)
        self.assertIsNone(self._position())

    async def test_a_reading_has_no_parameter_for_an_earlier_position(self):
        # A position read before says nothing about an unobserved move, so no
        # reading may be unwrapped against one.
        with self.assertRaises(TypeError):
            self._position(previous=math.radians(265.0))

    async def test_a_joint_at_270_is_unknown_when_nothing_fixes_its_turn(self):
        self.turn.Set(270.0)
        self.assertIsNone(self._position())

    async def test_a_reading_that_no_winding_fits_is_outside(self):
        self._asset_limits(-170.0, 170.0)
        self.turn.Set(100.0)
        limit = JointLimit("joint_1", math.radians(-90.0), math.radians(60.0))
        position = self._position(limit)
        self.assertAlmostEqual(math.radians(100.0), position, places=5)
        self.assertEqual(LimitState.OUTSIDE, limit.state(position))


class TestNeedleWithoutAPosition(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage, self.turn = _joint_stage("TestNeedleWithoutAPosition")
        limit = JointLimit("joint_1", math.radians(-185.0), math.radians(185.0))
        author_joint_limits(self.stage, ROBOT, [f"{ROBOT}/joint_1"], [limit])

    def _needle_shown(self):
        needle = self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Needle")
        return (
            UsdGeom.Imageable(needle).GetVisibilityAttr().Get()
            != UsdGeom.Tokens.invisible
        )

    async def test_the_needle_goes_when_the_position_cannot_be_told(self):
        update_joint_limits(self.stage, ROBOT, [math.radians(25.0)])
        self.assertTrue(self._needle_shown())

        self.turn.Set(178.0)
        angles = update_joint_limits(self.stage, ROBOT)

        self.assertEqual([None], angles)
        self.assertFalse(self._needle_shown())

    async def test_the_needle_comes_back_with_a_position(self):
        self.turn.Set(178.0)
        update_joint_limits(self.stage, ROBOT)
        self.assertFalse(self._needle_shown())

        update_joint_limits(self.stage, ROBOT, [math.radians(25.0)])

        self.assertTrue(self._needle_shown())
        needle = UsdGeom.Xformable(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Needle")
        )
        self.assertAlmostEqual(25.0, needle.GetOrderedXformOps()[0].Get(), places=3)


class TestJointLimitServiceLateAnswers(omni.kit.test.AsyncTestCase):
    """An answer that arrives after the robot was connected elsewhere, or the
    stage replaced, must not draw anything."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        for name in ("link_0", "link_1"):
            UsdGeom.Xform.Define(self.stage, f"{ROBOT}/{name}")
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{ROBOT}/joint_1")
        joint.CreateAxisAttr("Z")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        self.config_a = _connected(self.stage, "a")
        self.gates = {"a": asyncio.Event(), "b": asyncio.Event()}
        self.limits_for = {"a": (-2.0, 2.0), "b": (-0.5, 0.5)}

        async def fetch(configuration, joint_names):
            await self.gates[configuration.controller].wait()
            low, high = self.limits_for[configuration.controller]
            return [JointLimit(name, low, high) for name in joint_names]

        self._patches = [
            patch.object(service_module, "fetch_joint_limits", fetch),
            patch.object(
                service_module,
                "motion_group_joint_paths",
                lambda _prim: [f"{ROBOT}/joint_1"],
            ),
        ]
        for started in self._patches:
            started.start()
        self.service = JointLimitService()
        self.addCleanup(self.service.stop_following)

    async def tearDown(self):
        for gate in self.gates.values():
            gate.set()
        for started in self._patches:
            started.stop()
        await omni.usd.get_context().new_stage_async()

    async def test_a_late_show_does_not_overwrite_the_rings_of_a_newer_connection(self):
        late = asyncio.ensure_future(self.service.show(self.config_a, True))
        await asyncio.sleep(0)
        config_b = _connected(self.stage, "b")
        self.gates["b"].set()
        await self.service.show(config_b, True)

        self.gates["a"].set()

        self.assertFalse(await late)
        self.assertEqual(
            self.service.owner(config_b), joint_limits_owner(self.stage, ROBOT)
        )
        low, high = _ring_extent(self.stage)
        self.assertAlmostEqual(0.5, high, places=5)

    async def test_a_late_redraw_does_not_overwrite_the_rings_of_a_newer_connection(
        self,
    ):
        self.gates["a"].set()
        await self.service.show(self.config_a, True)
        self.gates["a"].clear()
        late = asyncio.ensure_future(self.service.redraw(self.config_a))
        await asyncio.sleep(0)
        config_b = _connected(self.stage, "b")
        self.gates["b"].set()
        await self.service.show(config_b, True)

        self.gates["a"].set()
        await late

        self.assertEqual(
            self.service.owner(config_b), joint_limits_owner(self.stage, ROBOT)
        )
        low, high = _ring_extent(self.stage)
        self.assertAlmostEqual(0.5, high, places=5)

    async def test_a_late_show_does_not_draw_into_a_replaced_stage(self):
        late = asyncio.ensure_future(self.service.show(self.config_a, True))
        await asyncio.sleep(0)
        await omni.usd.get_context().new_stage_async()
        new_stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(new_stage, ROBOT)
        _connected(new_stage, "a")

        self.gates["a"].set()

        self.assertFalse(await late)
        self.assertIsNone(joint_limits_owner(new_stage, ROBOT))

    async def test_rings_that_another_owner_drew_are_not_moved_with_the_old_limits(
        self,
    ):
        self.gates["a"].set()
        await self.service.show(self.config_a, True)
        self.assertTrue(self.service.following(ROBOT))
        author_joint_limits(
            self.stage,
            ROBOT,
            [f"{ROBOT}/joint_1"],
            [JointLimit("joint_1", math.pi, 2.0 * math.pi)],
            owner="someone else",
        )

        for _ in range(10):
            await omni.kit.app.get_app().next_update_async()
        await asyncio.sleep(0.2)

        self.assertFalse(self.service.following(ROBOT))
