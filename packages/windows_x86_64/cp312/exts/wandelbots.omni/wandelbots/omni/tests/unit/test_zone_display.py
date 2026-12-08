"""How the safety zones are drawn: as transparent blocks, as wireframes or both."""

import math

import carb.settings
import numpy as np
import omni.kit.test

from wandelbots.omni.ui.preferences import register_setting_defaults
from wandelbots.omni.ui.preferences.settings_registry import constraint_for
from wandelbots.omni.utils.mesh import MeshUtils
from wandelbots.omni.visualization.zone_display import (
    ZONE_DISPLAY_LABELS,
    ZONE_DISPLAY_SETTING,
    ZoneDisplay,
    parse_zone_display,
    save_zone_display,
    zone_display,
)
from wandelbots.omni.visualization.zone_wireframes import (
    capsule_outline,
    cylinder_outline,
    lozenge_outline,
    mesh_edges,
    sphere_outline,
)


def _restore_setting(test):
    settings = carb.settings.get_settings()
    previous = settings.get_as_string(ZONE_DISPLAY_SETTING)
    test.addCleanup(settings.set_string, ZONE_DISPLAY_SETTING, previous)


class TestZoneDisplayMode(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        _restore_setting(self)

    async def test_the_modes_are_named_as_they_are_stored(self):
        self.assertEqual(
            ["solid", "wireframe", "both"], [mode.value for mode in ZoneDisplay]
        )

    async def test_a_stored_name_gives_its_mode(self):
        self.assertIs(ZoneDisplay.SOLID, parse_zone_display("solid"))
        self.assertIs(ZoneDisplay.WIREFRAME, parse_zone_display("wireframe"))
        self.assertIs(ZoneDisplay.BOTH, parse_zone_display("both"))

    async def test_case_and_spaces_around_a_name_do_not_matter(self):
        self.assertIs(ZoneDisplay.WIREFRAME, parse_zone_display("  WireFrame "))

    async def test_anything_else_gives_transparent_blocks(self):
        for value in (None, "", "mesh", "solid;both", 3, ["both"]):
            self.assertIs(ZoneDisplay.SOLID, parse_zone_display(value), value)

    async def test_the_solid_and_the_wire_follow_the_mode(self):
        self.assertEqual(
            [(True, False), (False, True), (True, True)],
            [(mode.shows_solid, mode.shows_wire) for mode in ZoneDisplay],
        )

    async def test_every_mode_has_a_label_for_the_combo_box(self):
        self.assertEqual(
            ["Transparent blocks", "Wireframe", "Both"],
            [ZONE_DISPLAY_LABELS[mode] for mode in ZoneDisplay],
        )

    async def test_the_setting_is_read_as_a_mode(self):
        carb.settings.get_settings().set_string(ZONE_DISPLAY_SETTING, "both")
        self.assertIs(ZoneDisplay.BOTH, zone_display())

    async def test_a_setting_that_holds_nonsense_falls_back_to_blocks(self):
        carb.settings.get_settings().set_string(ZONE_DISPLAY_SETTING, "sparkles")
        self.assertIs(ZoneDisplay.SOLID, zone_display())

    async def test_saving_a_mode_writes_its_name(self):
        save_zone_display(ZoneDisplay.WIREFRAME)
        self.assertEqual(
            "wireframe",
            carb.settings.get_settings().get_as_string(ZONE_DISPLAY_SETTING),
        )

    async def test_the_setting_has_a_default_and_offers_its_names_as_choices(self):
        carb.settings.get_settings().destroy_item(ZONE_DISPLAY_SETTING)
        register_setting_defaults()
        self.assertEqual(
            "solid", carb.settings.get_settings().get_as_string(ZONE_DISPLAY_SETTING)
        )
        constraint = constraint_for(ZONE_DISPLAY_SETTING)
        self.assertEqual(("solid", "wireframe", "both"), constraint.choices)
        self.assertEqual(tuple(mode.value for mode in ZoneDisplay), constraint.choices)


def _hull_faces(vertices):
    _, faces, _ = MeshUtils.triangulate_convex_hull(np.asarray(vertices).tolist())
    return faces


def _cube(half=50.0):
    return np.array(
        [[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)]
    )


def _lengths(edges):
    return [float(np.linalg.norm(edge[1] - edge[0])) for edge in edges]


class TestZoneWireGeometry(omni.kit.test.AsyncTestCase):
    async def test_a_cube_has_its_twelve_edges_and_no_diagonals(self):
        vertices = _cube()
        edges = mesh_edges(vertices, _hull_faces(vertices))
        self.assertEqual(12, len(edges))
        for length in _lengths(edges):
            self.assertAlmostEqual(100.0, length, places=6)

    async def test_an_edge_between_two_coplanar_faces_is_dropped(self):
        vertices = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], dtype=float)
        faces = [[0, 1, 2], [0, 2, 3]]
        edges = mesh_edges(vertices, faces)
        self.assertEqual(4, len(edges))

    async def test_a_single_polygon_is_its_outline(self):
        vertices = np.array([[0, 0, 0], [2, 0, 0], [2, 1, 0], [0, 1, 0]], dtype=float)
        self.assertEqual(4, len(mesh_edges(vertices, [[0, 1, 2, 3]])))

    async def test_an_edge_where_the_faces_bend_is_kept(self):
        vertices = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float)
        edges = mesh_edges(vertices, _hull_faces(vertices))
        self.assertEqual(6, len(edges))

    async def test_a_sphere_is_three_great_circles(self):
        outline = sphere_outline(100.0)
        self.assertEqual(3, len(outline))
        for loop in outline:
            np.testing.assert_allclose(loop[0], loop[-1], atol=1e-9)
            np.testing.assert_allclose(np.linalg.norm(loop, axis=1), 100.0, atol=1e-6)
        zeroed = sorted(int(np.argmin(np.abs(loop).max(axis=0))) for loop in outline)
        self.assertEqual([0, 1, 2], zeroed)

    async def test_a_cylinder_is_two_end_rings_and_four_lines(self):
        outline = cylinder_outline(50.0, 200.0)
        rings = [loop for loop in outline if len(loop) > 2]
        lines = [loop for loop in outline if len(loop) == 2]
        self.assertEqual(2, len(rings))
        self.assertEqual(4, len(lines))
        self.assertEqual([-100.0, 100.0], sorted(float(r[0][2]) for r in rings))
        for ring in rings:
            np.testing.assert_allclose(
                np.hypot(ring[:, 0], ring[:, 1]), 50.0, atol=1e-6
            )
        for line in lines:
            self.assertAlmostEqual(200.0, abs(line[1][2] - line[0][2]), places=6)

    async def test_a_capsule_is_two_end_rings_and_two_meridian_pairs(self):
        outline = capsule_outline(50.0, 200.0)
        self.assertEqual(4, len(outline))
        everything = np.vstack(outline)
        self.assertAlmostEqual(150.0, float(np.abs(everything[:, 2]).max()), places=6)
        self.assertAlmostEqual(50.0, float(np.abs(everything[:, 0]).max()), places=6)
        rings = [loop for loop in outline if np.ptp(loop[:, 2]) < 1e-9]
        self.assertEqual(2, len(rings))
        self.assertEqual(
            [-100.0, 100.0], sorted(round(float(r[0][2]), 6) for r in rings)
        )

    async def test_a_lozenge_is_its_outline_and_its_two_profiles(self):
        outline = lozenge_outline(20.0, 100.0, 60.0)
        self.assertEqual(3, len(outline))
        everything = np.vstack(outline)
        np.testing.assert_allclose(
            np.abs(everything).max(axis=0), [120.0, 80.0, 20.0], atol=1e-6
        )
        equator = [loop for loop in outline if np.ptp(loop[:, 2]) < 1e-9]
        self.assertEqual(1, len(equator))
        # The straight sides run along the rectangle of the sphere centres.
        self.assertAlmostEqual(float(np.abs(equator[0][:, 0]).max()), 120.0, places=6)
        for loop in outline:
            np.testing.assert_allclose(loop[0], loop[-1], atol=1e-9)

    async def test_the_rings_are_smooth_enough_to_read_as_circles(self):
        loop = sphere_outline(100.0)[0]
        steps = np.linalg.norm(np.diff(loop, axis=0), axis=1)
        self.assertLess(float(steps.max()), 2.0 * math.pi * 100.0 / 24.0)
