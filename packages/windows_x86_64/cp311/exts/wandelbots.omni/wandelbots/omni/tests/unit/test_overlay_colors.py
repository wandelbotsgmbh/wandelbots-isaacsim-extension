"""The colors of the safety zones and joint limits: design system defaults,
changed in the legend, kept in the settings."""

import carb.settings
import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, UsdGeom, UsdPhysics

from wandelbots.omni.core.joint_limits.limits import JointLimit
from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.core.safety.zones import SafetyZone
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
)
from wandelbots.omni.ui.colors import NOVAColor, float_array_to_hex
from wandelbots.omni.ui.preferences import register_setting_defaults
from wandelbots.omni.ui.preferences.settings_catalog import COLOR, classify_setting
from wandelbots.omni.ui.tool.motion_group_inspector.legend_section import LegendSection
from wandelbots.omni.visualization.materials import linear_rgb
from wandelbots.omni.visualization.joint_limits import (
    author_joint_limits,
    joint_limits_path,
    recolor_joint_limits,
)
from wandelbots.omni.visualization.overlay_colors import (
    JOINT_ALLOWED,
    JOINT_NEAR,
    KEEP_IN,
    KEEP_OUT,
    MONITOR,
    KIND_COLORS,
    OVERLAY_COLORS,
    ZONE_ENTERED,
    ZONE_VIOLATED,
    SafetyColor,
    overlay_color_rgb,
    reset_overlay_colors,
    save_overlay_color,
)
from wandelbots.omni.visualization.safety_zones import (
    author_safety_zones,
    recolor_safety_zones,
    safety_zones_path,
)

ROBOT = "/World/robot"
RED = (1.0, 0.0, 0.0)
# Distance in RGB below which two translucent overlays are hard to tell apart.
_MIN_COLOR_DISTANCE = 0.25


def _preview_color(stage, material_path):
    shader = stage.GetPrimAtPath(f"{material_path}/PreviewSurface")
    return shader.GetAttribute("inputs:diffuseColor").Get()


def _same(expected, actual):
    # Materials hold linear colors, the expectation is a design system sRGB color.
    return Gf.IsClose(Gf.Vec3f(*linear_rgb(expected)), actual, 1e-5)


class _SavedSettings(omni.kit.test.AsyncTestCase):
    """Starts every test with no saved color and puts the saved ones back."""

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
            settings.set_string(path, value)


class TestOverlayColorSettings(_SavedSettings):
    async def test_a_color_that_is_not_saved_is_its_default(self):
        for color in OVERLAY_COLORS:
            self.assertEqual(color.default.rgb, overlay_color_rgb(color))

    async def test_no_two_default_colors_look_alike(self):
        for index, first in enumerate(KIND_COLORS):
            for second in KIND_COLORS[index + 1 :]:
                distance = (
                    sum(
                        (a - b) ** 2
                        for a, b in zip(first.default.rgb, second.default.rgb)
                    )
                    ** 0.5
                )
                self.assertGreater(
                    distance,
                    _MIN_COLOR_DISTANCE,
                    f"{first.label} and {second.label} are too close",
                )

    async def test_the_zones_start_in_the_iso_3864_safety_colors(self):
        self.assertEqual(SafetyColor.SIGNAL_RED, KEEP_OUT.default)
        self.assertEqual(SafetyColor.SIGNAL_BLUE, KEEP_IN.default)
        self.assertEqual(SafetyColor.SIGNAL_YELLOW, MONITOR.default)
        self.assertEqual(SafetyColor.SIGNAL_ORANGE, ZONE_ENTERED.default)
        self.assertEqual(SafetyColor.SIGNAL_RED, ZONE_VIOLATED.default)

    async def test_the_safety_colors_are_the_ral_signal_colors(self):
        rgb = {
            SafetyColor.SIGNAL_YELLOW: (232, 191, 40),
            SafetyColor.SIGNAL_ORANGE: (203, 97, 25),
            SafetyColor.SIGNAL_RED: (161, 38, 45),
            SafetyColor.SIGNAL_BLUE: (0, 72, 115),
        }
        for color, expected in rgb.items():
            with self.subTest(color=color.name):
                for channel, value in zip(color.rgb, expected):
                    self.assertAlmostEqual(value / 255.0, channel)

    async def test_a_saved_default_of_an_earlier_version_moves_to_the_new_one(self):
        carb.settings.get_settings().set_string(KEEP_IN.setting_path, "#8E56FCFF")

        register_setting_defaults()

        for expected, actual in zip(
            SafetyColor.SIGNAL_BLUE.rgb, overlay_color_rgb(KEEP_IN)
        ):
            self.assertAlmostEqual(expected, actual, places=2)

    async def test_a_color_the_user_picked_stays(self):
        save_overlay_color(KEEP_IN, (0.2, 0.4, 0.6))

        register_setting_defaults()

        red, green, blue = overlay_color_rgb(KEEP_IN)
        self.assertAlmostEqual(0.2, red, places=2)
        self.assertAlmostEqual(0.6, blue, places=2)

    async def test_the_joint_range_is_a_design_system_color(self):
        self.assertEqual(NOVAColor.SUCCESS_MAIN, JOINT_ALLOWED.default)

    async def test_a_material_color_is_the_design_system_color(self):
        red, green, blue = NOVAColor.ERROR_MAIN.rgb
        self.assertAlmostEqual(0xEF / 255.0, red)
        self.assertAlmostEqual(0x53 / 255.0, green)
        self.assertAlmostEqual(0x50 / 255.0, blue)

    async def test_a_material_gets_the_linear_light_of_the_color(self):
        red, green, blue = linear_rgb((0.9372549, 0.3254902, 0.3137255))
        self.assertAlmostEqual(0.8632, red, places=3)
        self.assertAlmostEqual(0.0865, green, places=3)
        self.assertAlmostEqual(0.0802, blue, places=3)
        self.assertEqual((0.0, 0.0, 0.0), linear_rgb((0.0, 0.0, 0.0)))
        self.assertEqual((1.0, 1.0, 1.0), linear_rgb((1.0, 1.0, 1.0)))

    async def test_a_saved_color_is_read_back(self):
        save_overlay_color(KEEP_OUT, (0.2, 0.4, 0.6))
        red, green, blue = overlay_color_rgb(KEEP_OUT)
        self.assertAlmostEqual(0.2, red, places=2)
        self.assertAlmostEqual(0.4, green, places=2)
        self.assertAlmostEqual(0.6, blue, places=2)
        self.assertEqual(KEEP_IN.default.rgb, overlay_color_rgb(KEEP_IN))

    async def test_a_saved_color_lands_in_the_persistent_settings(self):
        save_overlay_color(MONITOR, RED)
        stored = carb.settings.get_settings().get_as_string(MONITOR.setting_path)
        self.assertEqual("#FF0000FF", stored)
        self.assertTrue(
            MONITOR.setting_path.startswith("/persistent/exts/wandelbots.omni/")
        )

    async def test_a_saved_text_that_is_no_color_falls_back_to_the_default(self):
        carb.settings.get_settings().set_string(KEEP_OUT.setting_path, "not a color")
        self.assertEqual(KEEP_OUT.default.rgb, overlay_color_rgb(KEEP_OUT))

    async def test_resetting_returns_every_color_to_the_default(self):
        for color in OVERLAY_COLORS:
            save_overlay_color(color, RED)
        reset_overlay_colors()
        for color in OVERLAY_COLORS:
            for expected, actual in zip(color.default.rgb, overlay_color_rgb(color)):
                self.assertAlmostEqual(expected, actual, places=2)

    async def test_the_preferences_page_offers_a_picker_for_each_color(self):
        for color in OVERLAY_COLORS:
            self.assertEqual(COLOR, classify_setting(color.setting_path, "#FF0000FF"))

    async def test_the_color_of_the_removed_blocked_ring_is_deleted_from_the_settings(
        self,
    ):
        settings = carb.settings.get_settings()
        stale = "/persistent/exts/wandelbots.omni/joint_limits/blocked_color"
        settings.set_string(stale, "#01579BFF")
        register_setting_defaults()
        self.assertIsNone(settings.get(stale))

    async def test_the_defaults_are_written_where_none_is_saved(self):
        settings = carb.settings.get_settings()
        for color in OVERLAY_COLORS:
            settings.destroy_item(color.setting_path)
        register_setting_defaults()
        for color in OVERLAY_COLORS:
            self.assertEqual(
                float_array_to_hex([*color.default.rgb, 1.0]),
                settings.get_as_string(color.setting_path),
            )


class TestOverlayColorsInStage(_SavedSettings):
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
        self.zone_set = SafetyZoneSet(
            zones=[
                SafetyZone(
                    zone_id="1",
                    name="Keep out",
                    parts=(
                        wb_v2_models.Collider(
                            shape=wb_v2_models.ColliderShape(
                                wb_v2_models.Sphere(shape_type="sphere", radius=100.0)
                            ),
                            pose=wb_v2_models.Pose(
                                position=[0, 0, 0], orientation=[0, 0, 0]
                            ),
                        ),
                    ),
                    restricted=True,
                    inverted=False,
                )
            ],
            mounting=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
        )

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()
        await super().tearDown()

    def _draw_joint_limits(self):
        author_joint_limits(
            self.stage,
            ROBOT,
            [f"{ROBOT}/joint_1"],
            [JointLimit("joint_1", -1.0, 1.0)],
        )

    async def test_zones_are_drawn_in_the_saved_colors(self):
        save_overlay_color(KEEP_OUT, RED)
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        self.assertTrue(_same(RED, _preview_color(self.stage, f"{looks}/KeepOut")))
        self.assertTrue(
            _same(KEEP_IN.default.rgb, _preview_color(self.stage, f"{looks}/KeepIn"))
        )

    async def test_zones_that_keep_the_robot_out_are_the_most_opaque(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        looks = f"{safety_zones_path(ROBOT)}/Looks"

        def opacity(name):
            shader = self.stage.GetPrimAtPath(f"{looks}/{name}/PreviewSurface")
            return shader.GetAttribute("inputs:opacity").Get()

        self.assertGreaterEqual(opacity("KeepOut"), 0.4)
        self.assertGreaterEqual(opacity("Monitor"), 0.35)
        self.assertLess(opacity("KeepIn"), opacity("KeepOut"))

    async def test_changing_a_color_repaints_the_drawn_zones(self):
        author_safety_zones(self.stage, ROBOT, self.zone_set)
        save_overlay_color(MONITOR, RED)
        recolor_safety_zones(self.stage)
        looks = f"{safety_zones_path(ROBOT)}/Looks"
        self.assertTrue(_same(RED, _preview_color(self.stage, f"{looks}/Monitor")))

    async def test_joint_limits_are_drawn_in_the_design_system_colors(self):
        self._draw_joint_limits()
        looks = f"{joint_limits_path(ROBOT)}/Looks"
        self.assertTrue(
            _same(
                JOINT_ALLOWED.default.rgb,
                _preview_color(self.stage, f"{looks}/Allowed"),
            )
        )

    async def test_changing_a_color_repaints_the_drawn_joint_limits(self):
        self._draw_joint_limits()
        save_overlay_color(JOINT_ALLOWED, RED)
        recolor_joint_limits(self.stage)
        looks = f"{joint_limits_path(ROBOT)}/Looks"
        self.assertTrue(_same(RED, _preview_color(self.stage, f"{looks}/Allowed")))
        self.assertTrue(
            _same(
                JOINT_NEAR.default.rgb,
                _preview_color(self.stage, f"{looks}/AllowedNear"),
            )
        )

    async def test_the_legend_saves_a_color_and_repaints_what_is_drawn(self):
        self._draw_joint_limits()
        window = ui.Window("Test Legend", width=400, height=500)
        with window.frame:
            legend = LegendSection()
        try:
            legend.set_color(JOINT_ALLOWED, RED)
            self.assertAlmostEqual(1.0, overlay_color_rgb(JOINT_ALLOWED)[0], places=2)
            looks = f"{joint_limits_path(ROBOT)}/Looks"
            self.assertTrue(_same(RED, _preview_color(self.stage, f"{looks}/Allowed")))
            legend.reset()
            self.assertTrue(
                _same(
                    JOINT_ALLOWED.default.rgb,
                    _preview_color(self.stage, f"{looks}/Allowed"),
                )
            )
        finally:
            window.destroy()
