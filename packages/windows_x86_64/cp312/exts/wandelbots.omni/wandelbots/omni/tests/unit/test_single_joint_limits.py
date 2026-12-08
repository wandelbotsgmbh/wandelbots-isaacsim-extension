"""Showing and hiding single joint limits, and naming the joints in the viewport."""

import asyncio
import gc
import math
import types
from unittest.mock import patch

import carb.settings
import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics

import wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service as service_module
from wandelbots.omni.core.joint_limits.limits import JointLimit, LimitState
from wandelbots.omni.instances.events import subscribe_to_joint_limits_changed
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.tests.inspector_io import hermetic_inspector_io
from wandelbots.omni.ui.overlay.joint_labels import JointLabelsOverlay
from wandelbots.omni.ui.tool.motion_group_inspector import MotionGroupInspectorWindow
from wandelbots.omni.ui.tool.tabbed_tool_window import ToolWindowSubscription
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service import (
    JointLimitService,
    get_joint_limit_service,
    release_joint_limit_service,
)
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limits_section import (
    JointLimitsSection,
)
from wandelbots.omni.visualization.joint_limits import (
    JOINT_LABELS_SETTING,
    JointLabelPlacement,
    author_joint_limits,
    joint_label_color,
    joint_label_placements,
    joint_limit_visible,
    joint_limits_path,
    set_joint_limit_visible,
    set_joint_limits_visible,
    update_joint_limits,
)
from wandelbots.omni.visualization.overlay_colors import (
    JOINT_NEAR,
    JOINT_PAST,
    overlay_color_rgb,
)

ROBOT = "/World/robot"
JOINT_PATHS = [f"{ROBOT}/joint_1", f"{ROBOT}/joint_2"]
LIMITS = [
    JointLimit("joint_1", math.radians(-90.0), math.radians(60.0)),
    JointLimit("joint_2", math.radians(-30.0), math.radians(30.0)),
]


def _two_joint_robot(stage):
    """A robot with two revolute joints about Y, one above the other."""
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, ROBOT)
    UsdGeom.Xform.Define(stage, f"{ROBOT}/link_0")
    for number, height in ((1, 0.5), (2, 1.0)):
        link = UsdGeom.Xform.Define(stage, f"{ROBOT}/link_{number}")
        link.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, height))
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/joint_{number}")
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_{number - 1}"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_{number}"])
        joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.5))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))


def _move_link(stage, number, x):
    """Slide a link sideways, which moves the frame of the joints it carries
    but not the rings, which hang from the motion group."""
    link = stage.GetPrimAtPath(f"{ROBOT}/link_{number}")
    UsdGeom.XformCommonAPI(link).SetTranslate(Gf.Vec3d(x, 0.0, 0.5 * number))


def _connect(stage, controller="controller"):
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
    return get_motion_group_configuration_from_prim(stage.GetPrimAtPath(ROBOT))


def _world(stage, path):
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    )


class TestSingleJointVisibility(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestSingleJointVisibility")
        _two_joint_robot(self.stage)

    def _author(self):
        return author_joint_limits(self.stage, ROBOT, JOINT_PATHS, LIMITS)

    async def test_a_joint_that_is_not_drawn_has_no_visibility(self):
        self.assertIsNone(joint_limit_visible(self.stage, ROBOT, 0))
        self._author()
        self.assertIsNone(joint_limit_visible(self.stage, ROBOT, 5))
        self.assertFalse(set_joint_limit_visible(self.stage, ROBOT, 5, False))

    async def test_every_joint_is_shown_when_drawn(self):
        self._author()
        self.assertTrue(joint_limit_visible(self.stage, ROBOT, 0))
        self.assertTrue(joint_limit_visible(self.stage, ROBOT, 1))

    async def test_hiding_one_joint_leaves_the_other_and_the_group(self):
        self._author()
        self.assertTrue(set_joint_limit_visible(self.stage, ROBOT, 0, False))
        self.assertFalse(joint_limit_visible(self.stage, ROBOT, 0))
        self.assertTrue(joint_limit_visible(self.stage, ROBOT, 1))
        group = self.stage.GetPrimAtPath(joint_limits_path(ROBOT))
        self.assertEqual(
            UsdGeom.Tokens.inherited, UsdGeom.Imageable(group).GetVisibilityAttr().Get()
        )

    async def test_showing_a_joint_does_not_bring_back_a_hidden_group(self):
        self._author()
        set_joint_limits_visible(self.stage, ROBOT, False)
        set_joint_limit_visible(self.stage, ROBOT, 0, False)
        set_joint_limit_visible(self.stage, ROBOT, 0, True)
        group = self.stage.GetPrimAtPath(joint_limits_path(ROBOT))
        self.assertEqual(
            UsdGeom.Tokens.invisible,
            UsdGeom.Imageable(group).GetVisibilityAttr().Get(),
        )
        self.assertTrue(joint_limit_visible(self.stage, ROBOT, 0))

    async def test_a_hidden_joint_stays_hidden_through_a_redraw(self):
        self._author()
        set_joint_limit_visible(self.stage, ROBOT, 1, False)
        self._author()
        self.assertFalse(joint_limit_visible(self.stage, ROBOT, 1))
        self.assertTrue(joint_limit_visible(self.stage, ROBOT, 0))

    def _ring_position(self, index):
        return _world(
            self.stage, f"{joint_limits_path(ROBOT)}/Joint_{index}"
        ).ExtractTranslation()

    async def test_a_hidden_joint_is_not_moved_with_its_link(self):
        self._author()
        set_joint_limit_visible(self.stage, ROBOT, 0, False)
        _move_link(self.stage, 0, 2.0)
        _move_link(self.stage, 1, 2.0)
        update_joint_limits(self.stage, ROBOT)
        self.assertAlmostEqual(0.0, self._ring_position(0)[0], places=5)
        self.assertAlmostEqual(2.0, self._ring_position(1)[0], places=5)

    async def test_a_joint_shown_again_is_moved_with_the_next_update(self):
        self._author()
        set_joint_limit_visible(self.stage, ROBOT, 0, False)
        _move_link(self.stage, 0, 2.0)
        update_joint_limits(self.stage, ROBOT)
        set_joint_limit_visible(self.stage, ROBOT, 0, True)
        update_joint_limits(self.stage, ROBOT)
        self.assertAlmostEqual(2.0, self._ring_position(0)[0], places=5)


class TestJointLabelPlacements(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestJointLabelPlacements")
        _two_joint_robot(self.stage)
        author_joint_limits(self.stage, ROBOT, JOINT_PATHS, LIMITS)

    def _placements(self, angles=None):
        return joint_label_placements(self.stage, ROBOT, angles or [0.0, 0.0])

    async def test_each_shown_joint_gets_its_name(self):
        self.assertEqual(
            ["joint_1", "joint_2"], [placement.name for placement in self._placements()]
        )

    async def test_the_label_sits_beside_the_ring_in_the_middle_of_the_range(self):
        placement = self._placements()[0]
        ring = _world(self.stage, f"{joint_limits_path(ROBOT)}/Joint_0")
        offset = Gf.Vec3d(*placement.position) - ring.ExtractTranslation()
        self.assertAlmostEqual(0.38, offset.GetLength(), places=3)
        # The middle of -90..60 degrees is -15 degrees, in the ring's own frame
        # whose z axis lies on the joint axis.
        local = ring.GetInverse().Transform(Gf.Vec3d(*placement.position))
        self.assertAlmostEqual(math.radians(-15.0), math.atan2(local[1], local[0]), 5)
        self.assertAlmostEqual(0.0, local[2], places=5)

    async def test_the_label_follows_the_joint(self):
        before = self._placements()[1].position
        _move_link(self.stage, 1, 2.0)
        update_joint_limits(self.stage, ROBOT)
        after = self._placements()[1].position
        self.assertAlmostEqual(2.0, after[0] - before[0], places=5)

    async def test_the_state_comes_from_the_angle(self):
        angles = [math.radians(55.0), math.radians(45.0)]
        self.assertEqual(
            [LimitState.NEAR, LimitState.OUTSIDE],
            [placement.state for placement in self._placements(angles)],
        )

    async def test_a_joint_without_an_angle_is_unknown(self):
        self.assertEqual(
            [LimitState.UNKNOWN, LimitState.WITHIN],
            [p.state for p in self._placements([None, 0.0])],
        )

    async def test_a_hidden_joint_gets_no_label(self):
        set_joint_limit_visible(self.stage, ROBOT, 0, False)
        self.assertEqual(["joint_2"], [p.name for p in self._placements()])

    async def test_a_hidden_group_gets_no_labels(self):
        set_joint_limits_visible(self.stage, ROBOT, False)
        self.assertEqual([], self._placements())

    async def test_a_hidden_robot_gets_no_labels(self):
        UsdGeom.Imageable(self.stage.GetPrimAtPath(ROBOT)).MakeInvisible()
        self.assertEqual([], self._placements())

    async def test_nothing_is_placed_where_no_limits_are_drawn(self):
        self.assertEqual([], joint_label_placements(self.stage, "/World", [0.0]))

    async def test_the_label_takes_the_color_of_the_state(self):
        white = joint_label_color(LimitState.WITHIN)
        self.assertEqual(white, joint_label_color(LimitState.UNKNOWN))
        self.assertEqual(
            overlay_color_rgb(JOINT_NEAR), joint_label_color(LimitState.NEAR)
        )
        self.assertEqual(
            overlay_color_rgb(JOINT_PAST), joint_label_color(LimitState.OUTSIDE)
        )
        self.assertNotEqual(white, joint_label_color(LimitState.NEAR))


class _StubApi:
    def __init__(self):
        self.added = []
        self.removed = []

    def add_scene_view(self, scene_view):
        self.added.append(scene_view)

    def remove_scene_view(self, scene_view):
        self.removed.append(scene_view)


class _StubViewport:
    """Stands in for the viewport window: a frame to draw into and an API that
    takes the scene view."""

    def __init__(self, frame):
        self._frame = frame
        self.viewport_api = _StubApi()

    def get_frame(self, _name):
        return self._frame


def _placement(name="joint_1", x=0.0, state=LimitState.WITHIN):
    return JointLabelPlacement(name, (x, 0.0, 1.0), state)


class TestJointLabelsOverlay(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.window = ui.Window("Test Joint Labels", width=300, height=300)
        with self.window.frame:
            frame = ui.Frame()
        self.viewport = _StubViewport(frame)
        self.overlay = JointLabelsOverlay(lambda: self.viewport)
        self.addCleanup(self.overlay.destroy)

    async def tearDown(self):
        self.overlay.destroy()
        self.window.destroy()

    async def test_nothing_is_created_before_a_label_is_set(self):
        self.assertEqual([], self.viewport.viewport_api.added)
        self.assertEqual([], self.overlay.label_texts)

    async def test_labels_are_drawn_in_one_scene_view(self):
        self.overlay.set_labels(ROBOT, [_placement("joint_1"), _placement("joint_2")])
        self.overlay.set_labels("/World/other", [_placement("joint_1")])
        self.assertEqual(1, len(self.viewport.viewport_api.added))
        self.assertEqual(
            ["joint_1", "joint_1", "joint_2"], sorted(self.overlay.label_texts)
        )

    async def test_new_placements_replace_the_old_ones_of_that_robot(self):
        self.overlay.set_labels(ROBOT, [_placement("joint_1"), _placement("joint_2")])
        self.overlay.set_labels(ROBOT, [_placement("joint_2")])
        self.assertEqual(["joint_2"], self.overlay.label_texts)
        self.assertEqual(1, len(self.viewport.viewport_api.added))

    async def test_moving_a_label_does_not_rebuild_it(self):
        self.overlay.set_labels(ROBOT, [_placement(x=0.0)])
        first = self.overlay.label_items
        self.overlay.set_labels(ROBOT, [_placement(x=1.0, state=LimitState.NEAR)])
        self.assertEqual(first, self.overlay.label_items)

    async def test_clearing_one_robot_leaves_the_others(self):
        self.overlay.set_labels(ROBOT, [_placement("joint_1")])
        self.overlay.set_labels("/World/other", [_placement("joint_2")])
        self.overlay.clear(ROBOT)
        self.assertEqual(["joint_2"], self.overlay.label_texts)

    async def test_clearing_a_robot_without_labels_is_harmless(self):
        self.overlay.clear(ROBOT)
        self.assertEqual([], self.viewport.viewport_api.added)

    async def test_destroying_takes_the_scene_view_out_of_the_viewport(self):
        self.overlay.set_labels(ROBOT, [_placement()])
        added = self.viewport.viewport_api.added[0]
        self.overlay.destroy()
        self.assertEqual([added], self.viewport.viewport_api.removed)
        self.assertEqual([], self.overlay.label_texts)

    async def test_destroying_twice_removes_the_scene_view_once(self):
        self.overlay.set_labels(ROBOT, [_placement()])
        self.overlay.destroy()
        self.overlay.destroy()
        self.assertEqual(1, len(self.viewport.viewport_api.removed))

    async def test_labels_can_be_set_again_after_destroying(self):
        self.overlay.set_labels(ROBOT, [_placement()])
        self.overlay.destroy()
        self.overlay.set_labels(ROBOT, [_placement()])
        self.assertEqual(2, len(self.viewport.viewport_api.added))

    async def test_without_a_viewport_nothing_is_drawn_and_nothing_fails(self):
        overlay = JointLabelsOverlay(lambda: None)
        overlay.set_labels(ROBOT, [_placement()])
        self.assertEqual([], overlay.label_texts)
        overlay.clear(ROBOT)
        overlay.destroy()


class _RecordedLabels:
    """The labels the service asks for, without a viewport."""

    def __init__(self):
        self.placements = {}
        self.destroyed = False

    def set_labels(self, key, placements):
        self.placements[key] = list(placements)

    def clear(self, key):
        self.placements.pop(key, None)

    def destroy(self):
        self.destroyed = True
        self.placements.clear()

    def names(self, key=ROBOT):
        return [placement.name for placement in self.placements.get(key, [])]


class _InspectorCase(omni.kit.test.AsyncTestCase):
    """A connected robot with one revolute joint, and a service that reads its
    limits from a stand-in for NOVA."""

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
        joint.CreateLowerLimitAttr(-170.0)
        joint.CreateUpperLimitAttr(170.0)
        self.config = _connect(self.stage)

        async def fetch(_configuration, joint_names):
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
        settings = carb.settings.get_settings()
        previous = settings.get_as_bool(JOINT_LABELS_SETTING)
        self.addCleanup(settings.set_bool, JOINT_LABELS_SETTING, previous)
        settings.set_bool(JOINT_LABELS_SETTING, False)
        self.labels = _RecordedLabels()
        self.service = JointLimitService(labels=self.labels)
        self.addCleanup(self.service.stop_following)

    async def tearDown(self):
        for started in self._patches:
            started.stop()
        await omni.usd.get_context().new_stage_async()

    async def _settle(self, frames=10):
        # The service follows a few times a second by the clock, and frames of a
        # headless run are much quicker than that.
        await asyncio.sleep(0.2)
        for _ in range(frames):
            await omni.kit.app.get_app().next_update_async()


class TestSingleJointsInService(_InspectorCase):
    def _listen(self):
        heard = []
        self._subscription = subscribe_to_joint_limits_changed(heard.append)
        self.addCleanup(setattr, self, "_subscription", None)
        return heard

    async def test_a_joint_is_unknown_until_the_limits_are_drawn(self):
        self.assertIsNone(self.service.is_joint_shown(self.config, 0))
        self.assertFalse(self.service.set_joint_shown(self.config, 0, False))

    async def test_a_joint_is_hidden_and_shown_on_its_own(self):
        await self.service.show(self.config, True)
        self.assertTrue(self.service.is_joint_shown(self.config, 0))
        self.assertTrue(self.service.set_joint_shown(self.config, 0, False))
        self.assertFalse(self.service.is_joint_shown(self.config, 0))
        self.assertTrue(self.service.is_shown(self.config))
        self.assertTrue(self.service.set_joint_shown(self.config, 0, True))
        self.assertTrue(self.service.is_joint_shown(self.config, 0))

    async def test_rings_of_another_connection_are_not_ours_to_toggle(self):
        await self.service.show(self.config, True)
        other = self.config.model_copy(deep=True)
        other.motion_stream_configuration.controller = "other"
        self.assertIsNone(self.service.is_joint_shown(other, 0))
        self.assertFalse(self.service.set_joint_shown(other, 0, False))
        self.assertTrue(joint_limit_visible(self.stage, ROBOT, 0))

    async def test_a_hidden_joint_stays_hidden_through_a_redraw(self):
        await self.service.show(self.config, True)
        self.service.set_joint_shown(self.config, 0, False)
        await self.service.redraw(self.config)
        self.assertFalse(self.service.is_joint_shown(self.config, 0))

    async def test_hiding_the_group_and_showing_it_again_keeps_the_joint_hidden(self):
        await self.service.show(self.config, True)
        self.service.set_joint_shown(self.config, 0, False)
        await self.service.show(self.config, False)
        await self.service.show(self.config, True)
        self.assertFalse(self.service.is_joint_shown(self.config, 0))

    async def test_showing_a_joint_moves_it_to_the_robot_at_once(self):
        await self.service.show(self.config, True)
        self.service.set_joint_shown(self.config, 0, False)
        _move_link(self.stage, 0, 3.0)
        self.service.set_joint_shown(self.config, 0, True)
        ring = _world(self.stage, f"{joint_limits_path(ROBOT)}/Joint_0")
        self.assertAlmostEqual(3.0, ring.ExtractTranslation()[0], places=5)

    async def test_a_change_is_announced_for_the_robot(self):
        heard = self._listen()
        await self.service.show(self.config, True)
        self.service.set_joint_shown(self.config, 0, False)
        self.assertEqual([{"prim_path": ROBOT}] * 2, heard)

    async def test_no_change_is_announced_where_nothing_is_drawn(self):
        heard = self._listen()
        self.service.set_joint_shown(self.config, 0, False)
        self.assertEqual([], heard)


class TestJointLabelsInService(_InspectorCase):
    async def _follow(self):
        await self.service.show(self.config, True)
        await self._settle()

    async def test_no_labels_are_asked_for_while_the_setting_is_off(self):
        await self._follow()
        self.assertEqual([], self.labels.names())

    async def test_each_shown_joint_is_labeled_while_the_setting_is_on(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        self.assertEqual(["joint_1"], self.labels.names())

    async def test_turning_the_setting_off_takes_the_labels_away(self):
        settings = carb.settings.get_settings()
        settings.set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        settings.set_bool(JOINT_LABELS_SETTING, False)
        await self._settle()
        self.assertEqual([], self.labels.names())

    async def test_a_hidden_joint_loses_its_label(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        self.service.set_joint_shown(self.config, 0, False)
        await self._settle()
        self.assertEqual([], self.labels.names())

    async def test_hiding_the_limits_takes_the_labels_away(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        await self.service.show(self.config, False)
        await self._settle()
        self.assertEqual([], self.labels.names())

    async def test_a_closed_stage_takes_the_labels_away(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        await omni.usd.get_context().new_stage_async()
        await self._settle()
        self.assertEqual([], self.labels.names())

    async def test_the_labels_follow_the_robot(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        before = self.labels.placements[ROBOT][0].position
        _move_link(self.stage, 0, 3.0)
        await self._settle()
        after = self.labels.placements[ROBOT][0].position
        self.assertAlmostEqual(3.0, after[0] - before[0], places=4)

    async def test_stopping_the_service_takes_the_labels_away(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        await self._follow()
        self.service.stop_following()
        self.assertEqual([], self.labels.names())

    async def test_releasing_the_shared_service_destroys_it(self):
        shared = get_joint_limit_service()
        self.addCleanup(release_joint_limit_service)
        release_joint_limit_service()
        self.assertIsNot(shared, get_joint_limit_service())
        self.assertFalse(shared.following(ROBOT))

    async def test_destroying_the_service_destroys_its_overlay(self):
        self.service.destroy()
        self.assertTrue(self.labels.destroyed)
        self.assertFalse(self.service.following(ROBOT))


class TestSingleJointsInSection(_InspectorCase):
    async def setUp(self):
        await super().setUp()
        self.window = ui.Window("Test Single Joints", width=500, height=500)
        with self.window.frame:
            self.section = JointLimitsSection(self.service)
        self.section.set_motion_group(self.config)
        await self._settle()

    async def tearDown(self):
        self.section.destroy()
        self.window.destroy()
        await super().tearDown()

    async def test_each_joint_has_an_eye_that_is_off_until_the_limits_are_drawn(self):
        (eye,) = self.section.joint_eyes
        self.assertFalse(eye.enabled)

    async def test_the_eye_hides_and_shows_its_joint(self):
        await self.service.show(self.config, True)
        await self._settle()
        (eye,) = self.section.joint_eyes
        self.assertTrue(eye.enabled)
        self.assertTrue(eye.image_url.endswith("eye_open.svg"))
        eye.call_clicked_fn()
        self.assertFalse(self.service.is_joint_shown(self.config, 0))
        await self._settle()
        (eye,) = self.section.joint_eyes
        self.assertTrue(eye.image_url.endswith("eye_closed.svg"))
        eye.call_clicked_fn()
        self.assertTrue(self.service.is_joint_shown(self.config, 0))

    async def test_the_eye_follows_a_change_made_elsewhere(self):
        await self.service.show(self.config, True)
        await self._settle()
        self.service.set_joint_shown(self.config, 0, False)
        await self._settle()
        (eye,) = self.section.joint_eyes
        self.assertTrue(eye.image_url.endswith("eye_closed.svg"))

    async def test_hiding_all_limits_turns_the_eyes_off(self):
        await self.service.show(self.config, True)
        await self.service.show(self.config, False)
        await self._settle()
        (eye,) = self.section.joint_eyes
        self.assertFalse(eye.enabled)

    async def test_the_labels_switch_writes_the_setting(self):
        settings = carb.settings.get_settings()
        self.assertFalse(self.section.labels_switch.get_value_as_bool())
        self.section.labels_switch.set_value(True)
        self.assertTrue(settings.get_as_bool(JOINT_LABELS_SETTING))
        self.section.labels_switch.set_value(False)
        self.assertFalse(settings.get_as_bool(JOINT_LABELS_SETTING))

    async def test_the_labels_switch_shows_the_setting_when_the_card_is_built(self):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        self.section.refresh()
        await self._settle()
        self.assertTrue(self.section.labels_switch.get_value_as_bool())


class _FakeToolWindow:
    """Stands in for a tool window: something to hide, and an optional destroy."""

    def __init__(self, destroy=None):
        self.window = types.SimpleNamespace(visible=True)
        if destroy is not None:
            self.destroy = destroy


async def _limits_of_one_radian(_configuration, joint_names):
    return [JointLimit(name, -1.0, 1.0) for name in joint_names]


class TestInspectorTeardown(_InspectorCase):
    """What the extension does on shutdown: it drops the subscription the tool
    registration returned, and nothing else of the inspector is told.

    The subscription is made directly: registering the menu items needs the
    application menu, which a headless run does not have.
    """

    async def test_dropping_the_subscription_releases_the_service_and_its_labels(
        self,
    ):
        carb.settings.get_settings().set_bool(JOINT_LABELS_SETTING, True)
        with (
            hermetic_inspector_io(limits=_limits_of_one_radian),
            patch.object(service_module, "JointLabelsOverlay", lambda: self.labels),
        ):
            window = MotionGroupInspectorWindow(title="Test Teardown Inspector")
            self.addCleanup(window.window.destroy)
            subscription = ToolWindowSubscription(window)
            shared = get_joint_limit_service()
            self.addCleanup(release_joint_limit_service)
            self.assertTrue(await shared.show(self.config, True))
            await self._settle()
            self.assertEqual(["joint_1"], self.labels.names())

            del subscription
            gc.collect()

        self.assertTrue(self.labels.destroyed)
        self.assertFalse(shared.following(ROBOT))
        self.assertIsNot(shared, get_joint_limit_service())

    async def test_a_tool_window_without_a_destroy_is_only_hidden(self):
        window = _FakeToolWindow()
        subscription = ToolWindowSubscription(window)

        del subscription
        gc.collect()

        self.assertFalse(window.window.visible)

    async def test_a_tool_window_with_a_destroy_has_it_called_once(self):
        calls = []
        window = _FakeToolWindow(destroy=lambda: calls.append("destroyed"))
        subscription = ToolWindowSubscription(window)

        del subscription
        gc.collect()

        self.assertEqual(["destroyed"], calls)
        self.assertFalse(window.window.visible)
