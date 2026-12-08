"""The 3D scene shows what the robot does: a zone changes its look when the robot
enters or violates it, and a joint ring marks its limits and changes its look
near and past them."""

import math
from unittest.mock import patch

import carb.settings
import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

import wandelbots.omni.ui.instances.safety.safety_zone_service as safety_zone_service_module
from wandelbots.omni.tests.stage_utils import EditCounter
from wandelbots.omni.core.joint_limits.limits import JointLimit
from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.core.safety.zones import (
    SafetyZone,
    ZoneAlert,
    ZoneStatus,
    zone_alert,
)
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
)
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.instances.events import subscribe_to_safety_zones_changed
from wandelbots.omni.ui.instances.safety.safety_zone_service import (
    SafetyZoneService,
    connection_owner,
    get_safety_zone_service,
    release_safety_zone_service,
)
from wandelbots.omni.ui.tool.motion_group_inspector.safety_zones_section import (
    SafetyZonesSection,
)
from wandelbots.omni.visualization.zone_display import (
    ZONE_DISPLAY_SETTING,
    ZoneDisplay,
    save_zone_display,
)
from wandelbots.omni.ui.tool.motion_group_inspector.legend_section import LegendSection
from wandelbots.omni.visualization.joint_limits import (
    author_joint_limits,
    joint_limits_path,
    recolor_joint_limits,
    update_joint_limits,
)
from wandelbots.omni.visualization.materials import (
    linear_rgb,
    define_translucent_material,
    set_translucent_material_color,
)
from wandelbots.omni.visualization.overlay_colors import (
    ALERT_COLORS,
    JOINT_ALLOWED,
    JOINT_NEAR,
    JOINT_PAST,
    KEEP_IN,
    KEEP_OUT,
    MONITOR,
    OVERLAY_COLORS,
    ZONE_ENTERED,
    ZONE_VIOLATED,
    overlay_color_rgb,
    save_overlay_color,
)
from wandelbots.omni.visualization.safety_zones import (
    author_safety_zones,
    recolor_safety_zones,
    safety_zones_path,
    set_zone_alerts,
    zone_path,
)

ROBOT = "/World/robot"
RED = (1.0, 0.0, 0.0)


def _sphere_part(radius_mm):
    return wb_v2_models.Collider(
        shape=wb_v2_models.ColliderShape(
            wb_v2_models.Sphere(shape_type="sphere", radius=radius_mm)
        ),
        pose=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
    )


def _zone(zone_id, restricted, inverted=False):
    return SafetyZone(
        zone_id=zone_id,
        name=f"zone {zone_id}",
        parts=(_sphere_part(100.0),),
        restricted=restricted,
        inverted=inverted,
    )


def _bound_material(stage, path):
    """The name of the material bound to the prim at *path*."""
    binding = UsdShade.MaterialBindingAPI(stage.GetPrimAtPath(path))
    return binding.GetDirectBinding().GetMaterialPath().name


def _preview(stage, material_path, name):
    shader = stage.GetPrimAtPath(f"{material_path}/PreviewSurface")
    return shader.GetAttribute(name).Get()


def _same(expected, actual):
    # Materials hold linear colors, the expectation is a design system sRGB color.
    return Gf.IsClose(Gf.Vec3f(*linear_rgb(expected)), actual, 1e-5)


class TestZoneAlertLogic(omni.kit.test.AsyncTestCase):
    async def test_a_keep_out_zone_the_robot_is_in_is_violated(self):
        zone = _zone("1", restricted=True)
        self.assertEqual(ZoneAlert.VIOLATED, zone_alert(zone, ZoneStatus.INSIDE))
        self.assertEqual(ZoneAlert.NONE, zone_alert(zone, ZoneStatus.OUTSIDE))

    async def test_a_keep_in_zone_the_robot_left_is_violated(self):
        zone = _zone("1", restricted=True, inverted=True)
        self.assertEqual(ZoneAlert.VIOLATED, zone_alert(zone, ZoneStatus.OUTSIDE))
        self.assertEqual(ZoneAlert.NONE, zone_alert(zone, ZoneStatus.INSIDE))

    async def test_a_monitoring_zone_the_robot_is_in_is_entered_not_violated(self):
        zone = _zone("1", restricted=False)
        self.assertEqual(ZoneAlert.ENTERED, zone_alert(zone, ZoneStatus.INSIDE))
        self.assertEqual(ZoneAlert.NONE, zone_alert(zone, ZoneStatus.OUTSIDE))

    async def test_an_unknown_status_raises_no_alert(self):
        for restricted in (True, False):
            self.assertEqual(
                ZoneAlert.NONE,
                zone_alert(_zone("1", restricted=restricted), ZoneStatus.UNKNOWN),
            )

    async def test_a_zone_the_controller_switched_off_raises_no_alert(self):
        zone = SafetyZone(
            zone_id="1",
            name="",
            parts=(_sphere_part(100.0),),
            restricted=True,
            inverted=False,
            active=False,
        )
        self.assertEqual(ZoneAlert.NONE, zone_alert(zone, ZoneStatus.INSIDE))

    async def test_a_zone_that_is_not_known_to_restrict_is_a_keep_out_zone(self):
        zone = SafetyZone(zone_id="1", name="", parts=(_sphere_part(100.0),))
        self.assertEqual(ZoneAlert.VIOLATED, zone_alert(zone, ZoneStatus.INSIDE))


class TestGlowingMaterials(omni.kit.test.AsyncTestCase):
    async def test_a_glowing_material_emits_its_color(self):
        stage = Usd.Stage.CreateInMemory("TestGlowingMaterials")
        define_translucent_material(stage, "/Looks/Alert", RED, 0.8, glow=30.0)
        mdl = stage.GetPrimAtPath("/Looks/Alert/OmniPBR")
        self.assertTrue(mdl.GetAttribute("inputs:enable_emission").Get())
        self.assertAlmostEqual(
            30.0, mdl.GetAttribute("inputs:emissive_intensity").Get()
        )
        self.assertTrue(
            _same(RED, _preview(stage, "/Looks/Alert", "inputs:emissiveColor"))
        )

    async def test_a_material_without_glow_does_not_emit(self):
        stage = Usd.Stage.CreateInMemory("TestGlowingMaterials")
        define_translucent_material(stage, "/Looks/Plain", RED, 0.4)
        mdl = stage.GetPrimAtPath("/Looks/Plain/OmniPBR")
        self.assertFalse(mdl.GetAttribute("inputs:enable_emission"))

    async def test_repainting_a_glowing_material_repaints_the_glow(self):
        stage = Usd.Stage.CreateInMemory("TestGlowingMaterials")
        define_translucent_material(stage, "/Looks/Alert", RED, 0.8, glow=30.0)
        green = (0.0, 1.0, 0.0)
        set_translucent_material_color(stage, "/Looks/Alert", green)
        mdl = stage.GetPrimAtPath("/Looks/Alert/OmniPBR")
        self.assertTrue(_same(green, mdl.GetAttribute("inputs:emissive_color").Get()))
        self.assertTrue(
            _same(green, _preview(stage, "/Looks/Alert", "inputs:emissiveColor"))
        )


class TestAlertColors(omni.kit.test.AsyncTestCase):
    async def test_the_two_zone_alerts_look_different(self):
        self.assertGreater(_distance(ZONE_ENTERED, ZONE_VIOLATED), 0.25)

    async def test_the_two_joint_alerts_look_different(self):
        self.assertGreater(_distance(JOINT_NEAR, JOINT_PAST), 0.25)

    async def test_the_joint_alerts_differ_from_the_ring_colors(self):
        for alert in (JOINT_NEAR, JOINT_PAST):
            self.assertGreater(_distance(alert, JOINT_ALLOWED), 0.25, alert.label)

    async def test_the_ring_looks_differ_from_each_other_and_from_the_white_marks(self):
        looks = (JOINT_ALLOWED, JOINT_NEAR, JOINT_PAST)
        for index, first in enumerate(looks):
            for second in looks[index + 1 :]:
                self.assertGreater(_distance(first, second), 0.25)
            white = NOVAColor.TEXT_PRIMARY_CONTRAST.rgb
            far = sum((a - b) ** 2 for a, b in zip(first.default.rgb, white)) ** 0.5
            self.assertGreater(far, 0.25, first.label)

    async def test_the_alert_colors_are_editable_overlay_colors(self):
        for color in ALERT_COLORS:
            self.assertIn(color, OVERLAY_COLORS)
            self.assertTrue(color.setting_path.endswith("_color"))


def _distance(first, second):
    return (
        sum((a - b) ** 2 for a, b in zip(first.default.rgb, second.default.rgb)) ** 0.5
    )


class _SavedColors(omni.kit.test.AsyncTestCase):
    """Starts every test with no saved overlay color and puts the saved ones back."""

    async def setUp(self):
        settings = carb.settings.get_settings()
        self._saved = {
            color.setting_path: settings.get_as_string(color.setting_path)
            for color in OVERLAY_COLORS
        }
        for color in OVERLAY_COLORS:
            settings.set_string(color.setting_path, "")

    async def tearDown(self):
        settings = carb.settings.get_settings()
        for path, value in self._saved.items():
            settings.set_string(path, value or "")


class _ZoneSceneTest(_SavedColors):
    """A robot whose joint stands where a test puts it, with two zones around the
    controller world origin: one the controller restricts, one it only monitors."""

    async def setUp(self):
        await super().setUp()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        link_0 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        self.joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{ROBOT}/joint_1")
        self.joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        self.joint.CreateLocalPos0Attr(Gf.Vec3f(5.0, 0.0, 0.0))
        self.config = MotionGroupConfiguration(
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
        )
        self.config.apply_to_prim(self.stage)
        self.zone_set = SafetyZoneSet(
            zones=[
                _zone("1", restricted=False),
                _zone("2", restricted=True),
            ],
            mounting=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
        )

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()
        await super().tearDown()

    def _material_of(self, zone_id):
        return _bound_material(self.stage, zone_path(ROBOT, zone_id))

    def _move_robot_point(self, x_meters):
        self.joint.GetLocalPos0Attr().Set(Gf.Vec3f(x_meters, 0.0, 0.0))


class TestZoneAlertsInStage(_ZoneSceneTest):
    async def test_zones_start_in_the_look_of_their_kind(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        self.assertEqual("Monitor", self._material_of("1"))
        self.assertEqual("KeepOut", self._material_of("2"))

    async def test_an_alert_binds_the_zone_to_its_alert_material(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        set_zone_alerts(
            self.stage,
            ROBOT,
            {"1": ZoneAlert.ENTERED, "2": ZoneAlert.VIOLATED},
        )
        self.assertEqual("Entered", self._material_of("1"))
        self.assertEqual("Violated", self._material_of("2"))

    async def test_no_alert_returns_a_zone_to_the_look_of_its_kind(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        set_zone_alerts(self.stage, ROBOT, {"1": ZoneAlert.ENTERED})
        set_zone_alerts(self.stage, ROBOT, {"1": ZoneAlert.NONE})
        self.assertEqual("Monitor", self._material_of("1"))

    async def test_the_same_alerts_again_write_nothing(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        alerts = {"1": ZoneAlert.ENTERED, "2": ZoneAlert.VIOLATED}
        self.assertTrue(set_zone_alerts(self.stage, ROBOT, alerts))
        counter = EditCounter(self.stage)
        try:
            self.assertFalse(set_zone_alerts(self.stage, ROBOT, alerts))
        finally:
            counter.stop()
        self.assertEqual(0, counter.count)

    async def test_a_hidden_zone_stays_hidden_while_it_alerts(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        UsdGeom.Imageable(
            self.stage.GetPrimAtPath(zone_path(ROBOT, "1"))
        ).MakeInvisible()
        set_zone_alerts(self.stage, ROBOT, {"1": ZoneAlert.ENTERED})
        visibility = UsdGeom.Imageable(
            self.stage.GetPrimAtPath(zone_path(ROBOT, "1"))
        ).GetVisibilityAttr()
        self.assertEqual(UsdGeom.Tokens.invisible, visibility.Get())

    async def test_an_alert_survives_drawing_the_zones_again(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        set_zone_alerts(self.stage, ROBOT, {"2": ZoneAlert.VIOLATED})
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        self.assertEqual("Violated", self._material_of("2"))
        self.assertEqual("Monitor", self._material_of("1"))

    async def test_alert_zones_are_more_opaque_than_the_zones_they_replace(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        entered = _preview(self.stage, f"{looks}/Entered", "inputs:opacity")
        monitor = _preview(self.stage, f"{looks}/Monitor", "inputs:opacity")
        self.assertGreater(entered, monitor)
        self.assertGreaterEqual(entered, 0.75)

    async def test_the_alert_materials_use_the_alert_colors(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        for name, color in (("Entered", ZONE_ENTERED), ("Violated", ZONE_VIOLATED)):
            self.assertTrue(
                _same(
                    color.default.rgb,
                    _preview(self.stage, f"{looks}/{name}", "inputs:diffuseColor"),
                ),
                name,
            )

    async def test_changing_an_alert_color_repaints_the_alert_materials(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        save_overlay_color(ZONE_VIOLATED, RED)
        save_overlay_color(ZONE_ENTERED, RED)
        recolor_safety_zones(self.stage)
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        for name in ("Entered", "Violated"):
            self.assertTrue(
                _same(
                    RED, _preview(self.stage, f"{looks}/{name}", "inputs:diffuseColor")
                ),
                name,
            )
            self.assertTrue(
                _same(
                    RED, _preview(self.stage, f"{looks}/{name}", "inputs:emissiveColor")
                ),
                name,
            )


class TestZoneAlertsFollowTheRobot(_ZoneSceneTest):
    """The zones react to the robot without the inspector: the service follows
    zones that are shown, whichever window showed them."""

    async def _show(self, service):
        async def fetch(_stream):
            return self.zone_set

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await service.show(self.config, True)

    async def test_a_zone_changes_its_look_when_the_robot_enters_and_leaves(self):
        service = SafetyZoneService()
        self.addCleanup(service.destroy)
        await self._show(service)

        self._move_robot_point(5.0)
        service.follow_bases()
        self.assertEqual("Monitor", self._material_of("1"))
        self.assertEqual("KeepOut", self._material_of("2"))

        self._move_robot_point(0.05)
        service.follow_bases()
        self.assertEqual("Entered", self._material_of("1"))
        self.assertEqual("Violated", self._material_of("2"))

        self._move_robot_point(5.0)
        service.follow_bases()
        self.assertEqual("Monitor", self._material_of("1"))
        self.assertEqual("KeepOut", self._material_of("2"))

    async def test_a_resting_robot_causes_no_stage_writes(self):
        service = SafetyZoneService()
        self.addCleanup(service.destroy)
        await self._show(service)
        self._move_robot_point(0.05)
        service.follow_bases()
        counter = EditCounter(self.stage)
        try:
            service.follow_bases()
        finally:
            counter.stop()
        self.assertEqual(0, counter.count)

    async def test_zones_that_are_hidden_raise_no_alert(self):
        service = SafetyZoneService()
        self.addCleanup(service.destroy)
        await self._show(service)
        await service.show(self.config, False)
        self._move_robot_point(0.05)
        service.follow_bases()
        self.assertEqual("KeepOut", self._material_of("2"))


class _RingSceneTest(omni.kit.test.AsyncTestCase):
    """A joint that may turn from -90 to +60 degrees about y."""

    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestJointRingFeedback")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_1")
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{ROBOT}/joint_1")
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.5))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0.0))
        self.limit = JointLimit("joint_1", math.radians(-90.0), math.radians(60.0))

    def _author(self, limit=None):
        return author_joint_limits(
            self.stage, ROBOT, [f"{ROBOT}/joint_1"], [limit or self.limit]
        )

    def _show_angle(self, degrees):
        update_joint_limits(self.stage, ROBOT, [math.radians(degrees)])

    def _ring(self):
        return _bound_material(
            self.stage, f"{joint_limits_path(ROBOT)}/Joint_0/Allowed"
        )

    def _needle(self):
        return _bound_material(
            self.stage, f"{joint_limits_path(ROBOT)}/Joint_0/Needle/Bar"
        )


class TestJointRingStateColors(_RingSceneTest):
    async def test_a_joint_in_the_middle_of_its_range_is_drawn_in_the_normal_look(self):
        self._author()
        self._show_angle(0.0)
        self.assertEqual("Allowed", self._ring())
        self.assertEqual("Needle", self._needle())

    async def test_a_joint_near_a_limit_turns_ring_and_needle_to_the_near_look(self):
        self._author()
        self._show_angle(55.0)
        self.assertEqual("AllowedNear", self._ring())
        self.assertEqual("NeedleNear", self._needle())
        self._show_angle(-85.0)
        self.assertEqual("AllowedNear", self._ring())

    async def test_a_joint_past_a_limit_turns_ring_and_needle_to_the_past_look(self):
        self._author()
        self._show_angle(65.0)
        self.assertEqual("AllowedPast", self._ring())
        self.assertEqual("NeedlePast", self._needle())

    async def test_the_look_returns_when_the_joint_moves_back(self):
        self._author()
        self._show_angle(65.0)
        self._show_angle(0.0)
        self.assertEqual("Allowed", self._ring())
        self.assertEqual("Needle", self._needle())

    async def test_an_unknown_position_keeps_the_normal_ring(self):
        self._author()
        self._show_angle(65.0)
        update_joint_limits(self.stage, ROBOT, [None])
        # Nothing establishes the winding here, so the position is unknown.
        self.assertEqual("Allowed", self._ring())

    async def test_the_same_angle_again_writes_nothing(self):
        self._author()
        self._show_angle(55.0)
        counter = EditCounter(self.stage)
        try:
            self._show_angle(55.0)
        finally:
            counter.stop()
        self.assertEqual(0, counter.count)

    async def test_the_state_materials_use_the_near_and_past_colors(self):
        self._author()
        looks = f"{joint_limits_path(ROBOT)}/Looks"
        for name, color in (
            ("AllowedNear", JOINT_NEAR),
            ("NeedleNear", JOINT_NEAR),
            ("AllowedPast", JOINT_PAST),
            ("NeedlePast", JOINT_PAST),
        ):
            self.assertTrue(
                _same(
                    color.default.rgb,
                    _preview(self.stage, f"{looks}/{name}", "inputs:diffuseColor"),
                ),
                name,
            )


class TestJointRingBoundaries(_RingSceneTest):
    def _boundary_angles(self):
        mesh = UsdGeom.Mesh(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Boundary")
        )
        return [math.atan2(point[1], point[0]) for point in mesh.GetPointsAttr().Get()]

    async def test_the_limits_are_marked_across_the_ring(self):
        self._author()
        angles = self._boundary_angles()
        self.assertEqual(8, len(angles))
        for angle in angles:
            nearest = min(abs(angle - self.limit.lower), abs(angle - self.limit.upper))
            self.assertLess(nearest, math.radians(4.0))
        self.assertTrue(any(abs(angle - self.limit.lower) < 0.06 for angle in angles))
        self.assertTrue(any(abs(angle - self.limit.upper) < 0.06 for angle in angles))

    async def test_the_markers_cross_the_ring(self):
        self._author()
        mesh = UsdGeom.Mesh(
            self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Boundary")
        )
        radii = [math.hypot(point[0], point[1]) for point in mesh.GetPointsAttr().Get()]
        # The ring runs from 0.28 to 0.34 m.
        self.assertLess(min(radii), 0.28)
        self.assertGreater(max(radii), 0.34)

    async def test_the_markers_are_drawn_in_a_contrast_material(self):
        self._author()
        self.assertEqual(
            "Boundary",
            _bound_material(self.stage, f"{joint_limits_path(ROBOT)}/Joint_0/Boundary"),
        )

    async def test_a_joint_that_may_turn_all_the_way_has_no_markers(self):
        self._author(JointLimit("joint_1", -math.pi, math.pi))
        boundary = self.stage.GetPrimAtPath(
            f"{joint_limits_path(ROBOT)}/Joint_0/Boundary"
        )
        self.assertFalse(boundary and boundary.IsActive())

    async def test_markers_do_not_cast_shadows(self):
        self._author()
        prim = self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Boundary")
        self.assertTrue(UsdGeom.PrimvarsAPI(prim).GetPrimvar("doNotCastShadows").Get())


class TestJointRingColorChanges(_SavedColors):
    async def setUp(self):
        await super().setUp()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_1")
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"{ROBOT}/joint_1")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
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
        author_joint_limits(
            self.stage, ROBOT, [f"{ROBOT}/joint_1"], [JointLimit("joint_1", -1.0, 1.0)]
        )

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()
        await super().tearDown()

    async def test_changing_a_color_repaints_every_ring_look_that_uses_it(self):
        save_overlay_color(JOINT_NEAR, RED)
        save_overlay_color(JOINT_PAST, (0.0, 1.0, 0.0))
        recolor_joint_limits(self.stage)
        looks = f"{joint_limits_path(ROBOT)}/Looks"
        for name in ("AllowedNear", "NeedleNear"):
            self.assertTrue(
                _same(
                    RED, _preview(self.stage, f"{looks}/{name}", "inputs:diffuseColor")
                ),
                name,
            )
        for name in ("AllowedPast", "NeedlePast"):
            self.assertTrue(
                _same(
                    (0.0, 1.0, 0.0),
                    _preview(self.stage, f"{looks}/{name}", "inputs:diffuseColor"),
                ),
                name,
            )

    async def test_the_needle_and_the_markers_keep_their_contrast_color(self):
        save_overlay_color(JOINT_ALLOWED, RED)
        recolor_joint_limits(self.stage)
        looks = f"{joint_limits_path(ROBOT)}/Looks"
        for name in ("Needle", "Boundary"):
            self.assertFalse(
                _same(
                    RED, _preview(self.stage, f"{looks}/{name}", "inputs:diffuseColor")
                ),
                name,
            )


class TestLegendGroups(_SavedColors):
    async def setUp(self):
        await super().setUp()
        await omni.usd.get_context().new_stage_async()
        self.window = ui.Window("Test Legend Groups", width=420, height=700)
        with self.window.frame:
            self.legend = LegendSection()
        for _ in range(10):
            await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self.window.destroy()
        await super().tearDown()

    async def test_the_legend_lists_the_colors_in_two_groups(self):
        self.assertEqual(["Safety zones", "Joint limits"], self.legend.group_titles)
        self.assertEqual(
            [
                "Keep-out zone",
                "Keep-in zone",
                "Monitoring zone",
                "Zone entered",
                "Zone violated",
                "Joint range",
                "Near the limit",
                "Past the limit",
            ],
            self.legend.color_labels,
        )

    async def test_resetting_returns_the_alert_colors_to_the_design_system(self):
        for color in ALERT_COLORS:
            save_overlay_color(color, RED)
        self.legend.reset()
        for color in ALERT_COLORS:
            for expected, actual in zip(color.default.rgb, overlay_color_rgb(color)):
                self.assertAlmostEqual(expected, actual, places=2)

    async def test_a_color_picked_for_a_zone_alert_is_kept(self):
        self.legend.set_color(KEEP_OUT, RED)
        self.assertAlmostEqual(1.0, overlay_color_rgb(KEEP_OUT)[0], places=2)


def _wire_material_of(stage, zone_id):
    return _bound_material(stage, f"{zone_path(ROBOT, zone_id)}/Wire_0")


def _wire_diffuse(stage, name):
    return _preview(
        stage, f"{safety_zones_path(ROBOT)}/Looks/{name}", "inputs:diffuseColor"
    )


def _restore_display(test):
    settings = carb.settings.get_settings()
    previous = settings.get_as_string(ZONE_DISPLAY_SETTING)
    test.addCleanup(settings.set_string, ZONE_DISPLAY_SETTING, previous)
    settings.set_string(ZONE_DISPLAY_SETTING, "solid")


class TestZoneWireMaterials(_ZoneSceneTest):
    async def setUp(self):
        await super().setUp()
        _restore_display(self)
        self.zone_set = SafetyZoneSet(
            zones=[
                _zone("1", restricted=False),
                _zone("2", restricted=True),
                _zone("3", restricted=True, inverted=True),
            ],
            mounting=self.zone_set.mounting,
        )

    def _author(self, display=ZoneDisplay.SOLID):
        author_safety_zones(self.stage, ROBOT, self.zone_set, display=display)

    async def test_wires_start_in_the_wire_look_of_their_kind(self):
        self._author()
        self.assertEqual("MonitorWire", _wire_material_of(self.stage, "1"))
        self.assertEqual("KeepOutWire", _wire_material_of(self.stage, "2"))
        self.assertEqual("KeepInWire", _wire_material_of(self.stage, "3"))

    async def test_there_is_a_wire_material_for_every_look(self):
        self._author()
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        for name in ("KeepOut", "KeepIn", "Monitor", "Entered", "Violated"):
            self.assertTrue(self.stage.GetPrimAtPath(f"{looks}/{name}Wire"), name)

    async def test_wires_are_opaque_and_glow(self):
        self._author()
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        for name in ("KeepOut", "KeepIn", "Monitor", "Entered", "Violated"):
            shader = self.stage.GetPrimAtPath(f"{looks}/{name}Wire/OmniPBR")
            self.assertEqual(1.0, shader.GetAttribute("inputs:opacity_constant").Get())
            self.assertTrue(shader.GetAttribute("inputs:enable_emission").Get(), name)
            self.assertGreater(
                shader.GetAttribute("inputs:emissive_intensity").Get(), 0.0, name
            )
            self.assertEqual(
                1.0, _preview(self.stage, f"{looks}/{name}Wire", "inputs:opacity")
            )

    async def test_wires_use_the_overlay_colors(self):
        self._author()
        for name, color in (
            ("KeepOutWire", KEEP_OUT),
            ("KeepInWire", KEEP_IN),
            ("MonitorWire", MONITOR),
            ("EnteredWire", ZONE_ENTERED),
            ("ViolatedWire", ZONE_VIOLATED),
        ):
            self.assertTrue(
                _same(color.default.rgb, _wire_diffuse(self.stage, name)), name
            )

    async def test_an_alert_binds_the_wire_with_the_zone(self):
        self._author()
        set_zone_alerts(
            self.stage, ROBOT, {"1": ZoneAlert.ENTERED, "2": ZoneAlert.VIOLATED}
        )
        self.assertEqual("Entered", _bound_material(self.stage, zone_path(ROBOT, "1")))
        self.assertEqual("EnteredWire", _wire_material_of(self.stage, "1"))
        self.assertEqual("ViolatedWire", _wire_material_of(self.stage, "2"))
        self.assertEqual("KeepInWire", _wire_material_of(self.stage, "3"))

    async def test_no_alert_returns_a_wire_to_the_look_of_its_kind(self):
        self._author()
        set_zone_alerts(self.stage, ROBOT, {"1": ZoneAlert.ENTERED})
        set_zone_alerts(self.stage, ROBOT, {"1": ZoneAlert.NONE})
        self.assertEqual("MonitorWire", _wire_material_of(self.stage, "1"))

    async def test_a_zone_that_alerts_flashes_in_wireframe_mode_too(self):
        self._author(ZoneDisplay.WIREFRAME)
        set_zone_alerts(self.stage, ROBOT, {"2": ZoneAlert.VIOLATED})
        wire = self.stage.GetPrimAtPath(f"{zone_path(ROBOT, '2')}/Wire_0")
        self.assertEqual("ViolatedWire", _wire_material_of(self.stage, "2"))
        self.assertNotEqual(
            UsdGeom.Tokens.invisible,
            UsdGeom.Imageable(wire).ComputeVisibility(),
        )

    async def test_an_alert_survives_drawing_the_zones_again(self):
        self._author()
        set_zone_alerts(self.stage, ROBOT, {"2": ZoneAlert.VIOLATED})
        self._author()
        self.assertEqual("ViolatedWire", _wire_material_of(self.stage, "2"))
        self.assertEqual("MonitorWire", _wire_material_of(self.stage, "1"))

    async def test_the_same_alerts_again_write_nothing(self):
        self._author()
        alerts = {"1": ZoneAlert.ENTERED, "2": ZoneAlert.VIOLATED}
        self.assertTrue(set_zone_alerts(self.stage, ROBOT, alerts))
        counter = EditCounter(self.stage)
        try:
            self.assertFalse(set_zone_alerts(self.stage, ROBOT, alerts))
        finally:
            counter.stop()
        self.assertEqual(0, counter.count)

    async def test_changing_a_color_repaints_the_wire_materials(self):
        self._author()
        for color in (KEEP_OUT, KEEP_IN, MONITOR, ZONE_ENTERED, ZONE_VIOLATED):
            save_overlay_color(color, RED)

        recolor_safety_zones(self.stage)

        looks = f"{safety_zones_path(ROBOT)}/Looks"
        for name in ("KeepOut", "KeepIn", "Monitor", "Entered", "Violated"):
            for input_name in ("inputs:diffuseColor", "inputs:emissiveColor"):
                self.assertTrue(
                    _same(RED, _preview(self.stage, f"{looks}/{name}Wire", input_name)),
                    (name, input_name),
                )

    async def test_the_wire_materials_are_not_bound_to_the_solid(self):
        self._author()
        solid = self.stage.GetPrimAtPath(f"{zone_path(ROBOT, '2')}/Part_0")
        self.assertEqual(
            "KeepOut",
            UsdShade.MaterialBindingAPI(solid)
            .ComputeBoundMaterial()[0]
            .GetPrim()
            .GetName(),
        )


class TestZoneDisplayFollowsTheSetting(_ZoneSceneTest):
    async def setUp(self):
        await super().setUp()
        _restore_display(self)
        # The shared service listens to the same setting; only this test's own
        # service may.
        release_safety_zone_service()
        author_safety_zones(
            self.stage,
            ROBOT,
            self.zone_set,
            owner=connection_owner(self.config),
            display=ZoneDisplay.SOLID,
        )
        self.service = SafetyZoneService()
        self.addCleanup(self.service.destroy)

    def _is_visible(self, name):
        prim = self.stage.GetPrimAtPath(f"{zone_path(ROBOT, '2')}/{name}")
        return UsdGeom.Imageable(prim).GetVisibilityAttr().Get() != (
            UsdGeom.Tokens.invisible
        )

    async def test_changing_the_setting_changes_every_zone_set_that_is_drawn(self):
        save_zone_display(ZoneDisplay.WIREFRAME)
        self.assertFalse(self._is_visible("Part_0"))
        self.assertTrue(self._is_visible("Wire_0"))

        save_zone_display(ZoneDisplay.BOTH)
        self.assertTrue(self._is_visible("Part_0"))
        self.assertTrue(self._is_visible("Wire_0"))

    async def test_the_preferences_page_writes_the_same_setting(self):
        carb.settings.get_settings().set_string(ZONE_DISPLAY_SETTING, "wireframe")
        self.assertFalse(self._is_visible("Part_0"))

    async def test_views_of_the_zones_hear_about_it(self):
        heard = []
        subscription = subscribe_to_safety_zones_changed(heard.append)
        self.addCleanup(setattr, self, "_subscription", None)
        self._subscription = subscription
        save_zone_display(ZoneDisplay.WIREFRAME)
        self.assertEqual([{"prim_path": ROBOT}], heard)

    async def test_the_same_value_written_again_changes_nothing(self):
        save_zone_display(ZoneDisplay.WIREFRAME)
        counter = EditCounter(self.stage)
        try:
            save_zone_display(ZoneDisplay.WIREFRAME)
        finally:
            counter.stop()
        self.assertEqual(0, counter.count)

    async def test_a_destroyed_service_no_longer_listens(self):
        self.service.destroy()
        save_zone_display(ZoneDisplay.WIREFRAME)
        self.assertTrue(self._is_visible("Part_0"))

    async def test_releasing_the_shared_service_stops_it_listening(self):
        self.service.destroy()
        shared = get_safety_zone_service()
        self.addCleanup(release_safety_zone_service)
        save_zone_display(ZoneDisplay.WIREFRAME)
        self.assertFalse(self._is_visible("Part_0"))

        release_safety_zone_service()
        save_zone_display(ZoneDisplay.SOLID)

        self.assertIsNot(shared, get_safety_zone_service())
        self.assertFalse(self._is_visible("Part_0"))

    async def test_a_stage_without_zones_does_not_mind(self):
        await omni.usd.get_context().new_stage_async()
        save_zone_display(ZoneDisplay.WIREFRAME)

    async def test_zones_a_saved_stage_brought_take_the_mode_when_they_are_picked_up(
        self,
    ):
        self.service.destroy()
        carb.settings.get_settings().set_string(ZONE_DISPLAY_SETTING, "wireframe")
        self.assertTrue(self._is_visible("Part_0"))

        async def fetch(_stream):
            return self.zone_set

        later = SafetyZoneService()
        self.addCleanup(later.destroy)
        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await later.load(self.config)
        later.resume(self.config)

        self.assertFalse(self._is_visible("Part_0"))
        self.assertTrue(self._is_visible("Wire_0"))


class TestZoneDisplayInTheSection(_ZoneSceneTest):
    async def setUp(self):
        await super().setUp()
        _restore_display(self)
        zone_set = self.zone_set

        async def fetch(_stream):
            return zone_set

        self._patch = patch.object(
            safety_zone_service_module, "fetch_safety_zones", fetch
        )
        self._patch.start()
        self.window = ui.Window("Test Zone Display", width=500, height=500)
        with self.window.frame:
            self.section = SafetyZonesSection()
        self.section.set_motion_group(self.config)
        await self._settle()

    async def tearDown(self):
        self.section.destroy()
        self.window.destroy()
        self._patch.stop()
        release_safety_zone_service()
        await super().tearDown()

    async def _settle(self):
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()

    def _labels(self):
        model = self.section.display_combo.model
        return [
            model.get_item_value_model(item).as_string
            for item in model.get_item_children(None)
        ]

    def _choose(self, index):
        self.section.display_combo.model.get_item_value_model().set_value(index)

    def _part_visible(self):
        prim = self.stage.GetPrimAtPath(f"{zone_path(ROBOT, '2')}/Part_0")
        return UsdGeom.Imageable(prim).GetVisibilityAttr().Get() != (
            UsdGeom.Tokens.invisible
        )

    async def test_the_card_offers_the_three_ways_to_draw_the_zones(self):
        self.assertEqual(["Transparent blocks", "Wireframe", "Both"], self._labels())

    async def test_the_combo_box_shows_the_mode_that_is_set(self):
        self.assertEqual(
            0, self.section.display_combo.model.get_item_value_model().as_int
        )
        carb.settings.get_settings().set_string(ZONE_DISPLAY_SETTING, "both")
        await get_safety_zone_service().show(self.config, True)
        self.section.refresh()
        await self._settle()
        self.assertEqual(
            2, self.section.display_combo.model.get_item_value_model().as_int
        )

    async def test_choosing_a_mode_saves_it_and_redraws_the_zones_at_once(self):
        await get_safety_zone_service().show(self.config, True)
        self.assertTrue(self._part_visible())

        self._choose(1)

        self.assertEqual(
            "wireframe",
            carb.settings.get_settings().get_as_string(ZONE_DISPLAY_SETTING),
        )
        self.assertFalse(self._part_visible())

    async def test_the_combo_box_follows_a_change_made_before_any_zone_is_drawn(self):
        save_zone_display(ZoneDisplay.WIREFRAME)
        await self._settle()

        self.assertEqual(
            1, self.section.display_combo.model.get_item_value_model().as_int
        )

    async def test_a_destroyed_card_no_longer_follows_the_setting(self):
        combo = self.section.display_combo
        self.section.destroy()
        save_zone_display(ZoneDisplay.BOTH)
        await self._settle()

        self.assertEqual(0, combo.model.get_item_value_model().as_int)

    async def test_the_combo_box_follows_a_change_made_elsewhere(self):
        await get_safety_zone_service().show(self.config, True)
        save_zone_display(ZoneDisplay.BOTH)
        await self._settle()
        self.assertEqual(
            2, self.section.display_combo.model.get_item_value_model().as_int
        )
