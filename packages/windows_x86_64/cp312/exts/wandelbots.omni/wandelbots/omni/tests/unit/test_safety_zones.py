import asyncio
import math
import types
from unittest.mock import patch

import carb.settings
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, Vt

import wandelbots.omni.ui.instances.safety.safety_zone_service as safety_zone_service_module
from wandelbots.omni.tests.stage_utils import EditCounter
import wandelbots.usd as wb_schema
from wandelbots.omni.utils.math import rotvec_to_matrix
from wandelbots.omni.core.safety.controller_zones import fetch_zones_to_count
from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.core.safety.zones import (
    SafetyZone,
    ZoneStatus,
    count_motion_group_zones,
    count_safety_zones,
    is_violation,
    merge_virtual_controller_zones,
    parts_from_safety_geometry,
    shape_vertices,
    zone_status,
    zones_from_description,
)
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
)
from wandelbots.omni.ui.instances.safety.controller_safety_state import (
    ControllerSafetyState,
)
from wandelbots.omni.ui.instances.safety.safety_zone_service import (
    SafetyZoneService,
    connection_owner,
)
from wandelbots.omni.visualization.materials import (
    linear_rgb,
    set_translucent_material_color,
)
from wandelbots.omni.visualization.overlay_colors import KEEP_IN, overlay_color_rgb
from wandelbots.omni.visualization.zone_display import (
    ZONE_DISPLAY_SETTING,
    ZoneDisplay,
)
from wandelbots.omni.visualization.safety_zones import (
    author_safety_zones,
    controller_frame,
    robot_points_in_zone_frame,
    safety_zones_owner,
    safety_zones_path,
    safety_zones_visible,
    set_safety_zones_visible,
    set_zone_display,
    set_zone_visible,
    sync_safety_zones_frame,
    wire_width_mm,
    zone_path,
    zone_visible,
)


def _collider(shape, position=(0, 0, 0), orientation=(0, 0, 0)):
    return wb_v2_models.Collider(
        shape=wb_v2_models.ColliderShape(shape),
        pose=wb_v2_models.Pose(position=list(position), orientation=list(orientation)),
    )


def _sphere(radius, position=(0, 0, 0)):
    return _collider(wb_v2_models.Sphere(shape_type="sphere", radius=radius), position)


def _hull(vertices):
    return _collider(
        wb_v2_models.ConvexHull(shape_type="convex_hull", vertices=vertices)
    )


def _box_vertices(low, high):
    return [
        [x, y, z]
        for x in (low[0], high[0])
        for y in (low[1], high[1])
        for z in (low[2], high[2])
    ]


def _walls(low, high):
    """The six faces NOVA describes a keep-in box with."""
    (x0, y0, z0), (x1, y1, z1) = low, high
    return {
        "bottom": [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0]],
        "top": [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        "side_0": [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        "side_1": [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
        "side_2": [[x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]],
        "side_3": [[x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]],
    }


def _controller_zone(zone_id, name, geometry, restricted=True, inverted=False):
    return wb_v2_models.SafetyZone(
        id=zone_id,
        name=name,
        priority=0,
        restricted=restricted,
        active=True,
        mg_uid=0,
        uid_ref_cs="",
        geometry=wb_v2_models.SafetyGeometry(
            id=str(zone_id), inverted=inverted, **geometry
        ),
    )


class TestSafetyZoneGrouping(omni.kit.test.AsyncTestCase):
    def test_parts_are_grouped_by_zone_id_and_name(self):
        walls = _walls((-1000, -1000, -500), (1000, 1000, 2000))
        description = {
            f"0_CellArea_0_{face}": _hull(points) for face, points in walls.items()
        }
        description["2__0"] = _sphere(100)
        description["4_Operator sphere_0"] = _sphere(250, (900, 600, 800))

        zones = zones_from_description(description)

        self.assertEqual([zone.zone_id for zone in zones], ["0", "2", "4"])
        self.assertEqual(
            [zone.name for zone in zones], ["CellArea", "", "Operator sphere"]
        )
        self.assertEqual(len(zones[0].parts), 6)
        self.assertEqual(zones[1].label, "Zone 2")

    def test_a_zone_of_faces_is_a_keep_in_zone(self):
        walls = _walls((-1000, -1000, -500), (1000, 1000, 2000))
        zones = zones_from_description(
            {f"1__0_{face}": _hull(p) for face, p in walls.items()}
        )
        self.assertTrue(zones[0].keep_in)
        self.assertFalse(zones_from_description({"2__0": _sphere(100)})[0].keep_in)

    def test_the_count_matches_the_zones_not_the_parts(self):
        walls = _walls((0, 0, 0), (1, 1, 1))
        description = wb_v2_models.MotionGroupDescription.model_construct(
            safety_zones={f"1__0_{face}": _hull(p) for face, p in walls.items()}
        )
        self.assertEqual(count_safety_zones(description), 1)

    def test_the_virtual_controller_adds_flags_and_monitoring_zones(self):
        zones = zones_from_description({"0_CellArea_0": _sphere(500)})
        box = wb_v2_models.SafetyGeometryBox(
            center=[1100, 450, -750],
            neighbour=[1100, 1250, -750, 1100, 450, 450, -100, 450, -750],
        )
        controller = [
            _controller_zone(
                0,
                "CellArea",
                {
                    "sphere": wb_v2_models.SafetyGeometrySphere(
                        center=[0, 0, 0], radius=500
                    )
                },
                inverted=True,
            ),
            _controller_zone(5, "S05MoniWz", {"box": box}, restricted=False),
        ]

        merged = merge_virtual_controller_zones(zones, controller)

        self.assertEqual([zone.zone_id for zone in merged], ["0", "5"])
        self.assertTrue(merged[0].inverted)
        self.assertTrue(merged[0].restricted)
        self.assertFalse(merged[1].restricted)
        self.assertEqual(merged[1].name, "S05MoniWz")

    def test_a_controller_box_is_spanned_from_its_corner(self):
        box = wb_v2_models.SafetyGeometryBox(
            center=[1100, 450, -750],
            neighbour=[1100, 1250, -750, 1100, 450, 450, -100, 450, -750],
        )
        (part,) = parts_from_safety_geometry(
            wb_v2_models.SafetyGeometry(id="5", inverted=False, box=box)
        )
        vertices = np.asarray(part.shape.actual_instance.vertices)
        np.testing.assert_allclose(vertices.min(axis=0), [-100, 450, -750])
        np.testing.assert_allclose(vertices.max(axis=0), [1100, 1250, 450])

    def test_the_padding_of_a_prism_outline_is_dropped(self):
        outline = [2350, -2360, 2350, 3000, -1120, 3000, -1120, -2360] + [0, 0] * 28
        prism = wb_v2_models.SafetyGeometryPrism(point=outline, top=3000, bottom=-1100)
        (part,) = parts_from_safety_geometry(
            wb_v2_models.SafetyGeometry(id="0", inverted=True, prism=prism)
        )
        self.assertEqual(len(part.shape.actual_instance.vertices), 8)

    def test_a_capsule_is_turned_onto_its_axis(self):
        capsule = wb_v2_models.SafetyGeometryCapsule(
            top=[1000, 0, 0], bottom=[0, 0, 0], radius=50
        )
        (part,) = parts_from_safety_geometry(
            wb_v2_models.SafetyGeometry(id="1", inverted=False, capsule=capsule)
        )
        zone = SafetyZone(zone_id="1", name="", parts=(part,))
        self.assertEqual(part.shape.actual_instance.cylinder_height, 1000)
        self.assertIs(
            zone_status(zone, np.array([[900.0, 0.0, 0.0]])), ZoneStatus.INSIDE
        )
        self.assertIs(
            zone_status(zone, np.array([[500.0, 0.0, 100.0]])), ZoneStatus.OUTSIDE
        )


class TestSafetyZoneContainment(omni.kit.test.AsyncTestCase):
    def _status(self, part, point, **flags):
        zone = SafetyZone(zone_id="1", name="", parts=(part,), **flags)
        return zone_status(zone, np.array([point], dtype=float))

    def test_every_shape_contains_its_centre_and_not_a_far_point(self):
        shapes = [
            wb_v2_models.Sphere(shape_type="sphere", radius=100),
            wb_v2_models.Capsule(shape_type="capsule", radius=50, cylinder_height=400),
            wb_v2_models.Cylinder(shape_type="cylinder", radius=50, height=400),
            wb_v2_models.Box(
                shape_type="box", size_x=200, size_y=100, size_z=50, box_type="FULL"
            ),
            wb_v2_models.RectangularCapsule(
                shape_type="rectangular_capsule",
                radius=20,
                sphere_center_distance_x=600,
                sphere_center_distance_y=300,
            ),
            wb_v2_models.ConvexHull(
                shape_type="convex_hull",
                vertices=_box_vertices((-50, -50, -50), (50, 50, 50)),
            ),
        ]
        for shape in shapes:
            part = _collider(shape, position=(1000, 0, 0))
            with self.subTest(shape=shape.shape_type):
                self.assertIs(self._status(part, (1000, 0, 0)), ZoneStatus.INSIDE)
                self.assertIs(self._status(part, (3000, 0, 0)), ZoneStatus.OUTSIDE)

    def test_the_part_pose_turns_the_shape(self):
        capsule = wb_v2_models.Capsule(
            shape_type="capsule", radius=50, cylinder_height=1000
        )
        lying = _collider(capsule, orientation=(0, math.pi / 2, 0))
        self.assertIs(self._status(lying, (450, 0, 0)), ZoneStatus.INSIDE)
        self.assertIs(self._status(lying, (0, 0, 450)), ZoneStatus.OUTSIDE)

    def test_a_keep_in_zone_is_left_when_any_point_is_outside(self):
        walls = _walls((-1000, -1000, -500), (1000, 1000, 2000))
        (zone,) = zones_from_description(
            {f"1__0_{face}": _hull(p) for face, p in walls.items()}
        )
        inside = np.array([[0, 0, 0], [500, 500, 1500]], dtype=float)
        self.assertIs(zone_status(zone, inside), ZoneStatus.INSIDE)
        self.assertIs(
            zone_status(zone, np.vstack([inside, [[1500, 0, 0]]])), ZoneStatus.OUTSIDE
        )

    def test_a_keep_out_zone_is_entered_when_any_point_is_inside(self):
        zone = SafetyZone(zone_id="2", name="", parts=(_sphere(100),))
        points = np.array([[1000, 0, 0], [50, 0, 0]], dtype=float)
        self.assertIs(zone_status(zone, points), ZoneStatus.INSIDE)
        self.assertIs(zone_status(zone, np.zeros((0, 3))), ZoneStatus.UNKNOWN)

    def test_violations_follow_the_kind_of_zone(self):
        keep_out = SafetyZone(
            zone_id="1", name="", parts=(_sphere(1),), restricted=True, inverted=False
        )
        keep_in = SafetyZone(
            zone_id="2", name="", parts=(_sphere(1),), restricted=True, inverted=True
        )
        monitor = SafetyZone(
            zone_id="3", name="", parts=(_sphere(1),), restricted=False, inverted=False
        )
        self.assertTrue(is_violation(keep_out, ZoneStatus.INSIDE))
        self.assertFalse(is_violation(keep_out, ZoneStatus.OUTSIDE))
        self.assertTrue(is_violation(keep_in, ZoneStatus.OUTSIDE))
        self.assertFalse(is_violation(keep_in, ZoneStatus.INSIDE))
        self.assertFalse(is_violation(monitor, ZoneStatus.INSIDE))


class TestSafetyZonesInStage(omni.kit.test.AsyncTestCase):
    """A robot on a centimetre stage, its base 2 m along x and turned 90 degrees."""

    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("safety_zones.usda")
        UsdGeom.SetStageMetersPerUnit(self.stage, 0.01)
        robot = UsdGeom.Xform.Define(self.stage, "/World/robot")
        robot.AddTranslateOp().Set(Gf.Vec3d(200, 0, 0))
        robot.AddRotateZOp().Set(90.0)
        link_0 = UsdGeom.Xform.Define(self.stage, "/World/robot/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        flange = UsdGeom.Xform.Define(self.stage, "/World/robot/link_0/tcp_flange")
        flange.AddTranslateOp().Set(Gf.Vec3d(0, 0, 100))
        # The link prim sits far from its joint, as in some robot assets.
        link_1 = UsdGeom.Xform.Define(self.stage, "/World/robot/link_1")
        UsdPhysics.RigidBodyAPI.Apply(link_1.GetPrim())
        link_1.AddTranslateOp().Set(Gf.Vec3d(0, 0, 300))
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/robot/joint_1")
        joint.CreateBody0Rel().SetTargets(["/World/robot/link_0"])
        joint.CreateBody1Rel().SetTargets(["/World/robot/link_1"])
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 40))
        self.robot_path = "/World/robot"
        self.zone_set = SafetyZoneSet(
            zones=[
                SafetyZone(
                    zone_id="4", name="Operator", parts=(_sphere(250, (1000, 0, 0)),)
                ),
                SafetyZone(
                    zone_id="5",
                    name="Rack",
                    parts=(_hull(_box_vertices((0, 0, 0), (100, 100, 100))),),
                ),
            ],
            # The base sits 500 mm above the controller world.
            mounting=wb_v2_models.Pose(position=[0, 0, 500], orientation=[0, 0, 0]),
        )

    def _world(self, path):
        return UsdGeom.Xformable(
            self.stage.GetPrimAtPath(path)
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    def test_zones_sit_in_the_controller_world_below_the_base(self):
        author_safety_zones(self.stage, self.robot_path, self.zone_set)

        group = self._world(safety_zones_path(self.robot_path))
        # Controller world origin: 500 mm (50 cm) below the base, which is at x=200 cm.
        np.testing.assert_allclose(
            list(group.ExtractTranslation()), [200, 0, -50], atol=1e-6
        )
        sphere_centre = self._world(
            f"{zone_path(self.robot_path, '4')}/Part_0"
        ).ExtractTranslation()
        # 1000 mm along the base's x, which the 90 degree turn points along world y.
        np.testing.assert_allclose(list(sphere_centre), [200, 100, -50], atol=1e-6)
        radius = (
            UsdGeom.Sphere(
                self.stage.GetPrimAtPath(f"{zone_path(self.robot_path, '4')}/Part_0")
            )
            .GetRadiusAttr()
            .Get()
        )
        self.assertAlmostEqual(radius, 25.0)

    def test_zones_carry_no_physics(self):
        author_safety_zones(self.stage, self.robot_path, self.zone_set)
        for prim in Usd.PrimRange(
            self.stage.GetPrimAtPath(safety_zones_path(self.robot_path))
        ):
            self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI), prim.GetPath())
            self.assertFalse(prim.HasAPI(UsdPhysics.RigidBodyAPI), prim.GetPath())

    def test_visibility_is_kept_when_the_zones_are_drawn_again(self):
        self.assertIsNone(safety_zones_visible(self.stage, self.robot_path))
        author_safety_zones(self.stage, self.robot_path, self.zone_set)
        self.assertTrue(safety_zones_visible(self.stage, self.robot_path))

        set_zone_visible(self.stage, self.robot_path, "5", False)
        set_safety_zones_visible(self.stage, self.robot_path, False)
        author_safety_zones(self.stage, self.robot_path, self.zone_set)

        self.assertFalse(safety_zones_visible(self.stage, self.robot_path))
        self.assertFalse(zone_visible(self.stage, self.robot_path, "5"))
        self.assertTrue(zone_visible(self.stage, self.robot_path, "4"))

    def test_the_robot_is_sampled_in_millimetres_in_the_zone_frame(self):
        frame = controller_frame(self.stage, self.robot_path, self.zone_set.mounting)
        points = robot_points_in_zone_frame(self.stage, self.robot_path, frame)
        # The joint 40 cm and the flange 100 cm above the base, which sits 500 mm
        # above the zone frame; the far-off link_1 origin is not a sample.
        np.testing.assert_allclose(
            sorted(points.tolist()), [[0, 0, 900], [0, 0, 1500]], atol=1e-6
        )


def _prism_zone(outline, bottom, top, zone_id=1, inverted=True, **zone_fields):
    prism = wb_v2_models.SafetyGeometryPrism(point=outline, top=top, bottom=bottom)
    return _controller_zone(
        zone_id, "Prism", {"prism": prism}, inverted=inverted, **zone_fields
    )


_L_SHAPE = [0, 0, 2000, 0, 2000, 1000, 1000, 1000, 1000, 2000, 0, 2000]


def _l_shape_walls(bottom, top):
    corners = list(zip(_L_SHAPE[0::2], _L_SHAPE[1::2]))
    walls = {}
    for index, (start, end) in enumerate(zip(corners, corners[1:] + corners[:1])):
        walls[f"side_{index}"] = [
            [start[0], start[1], bottom],
            [end[0], end[1], bottom],
            [end[0], end[1], top],
            [start[0], start[1], top],
        ]
    return walls


class TestSafetyZoneShapes(omni.kit.test.AsyncTestCase):
    """Shapes whose membership a convex approximation or a guess gets wrong."""

    def _status(self, zone, point):
        return zone_status(zone, np.array([point], dtype=float))

    def test_a_concave_controller_prism_keeps_its_notch(self):
        (zone,) = merge_virtual_controller_zones([], [_prism_zone(_L_SHAPE, 0, 1000)])
        self.assertIs(self._status(zone, (500, 500, 500)), ZoneStatus.INSIDE)
        self.assertIs(self._status(zone, (1400, 1400, 500)), ZoneStatus.OUTSIDE)

    def test_a_concave_keep_in_described_by_its_walls_keeps_its_notch(self):
        walls = _l_shape_walls(0, 1000)
        (zone,) = zones_from_description(
            {f"1__0_{face}": _hull(points) for face, points in walls.items()}
        )
        self.assertTrue(zone.keep_in)
        self.assertIs(self._status(zone, (500, 1500, 500)), ZoneStatus.INSIDE)
        self.assertIs(self._status(zone, (1400, 1400, 500)), ZoneStatus.OUTSIDE)

    def test_a_square_with_a_corner_at_the_origin_stays_a_square(self):
        (zone,) = merge_virtual_controller_zones(
            [], [_prism_zone([0, 100, 100, 100, 100, 0, 0, 0], 0, 100, inverted=False)]
        )
        self.assertEqual(len(zone.prism.outline), 4)
        self.assertIs(self._status(zone, (10, 10, 50)), ZoneStatus.INSIDE)

    def test_a_plane_has_no_status_on_either_side(self):
        plane = wb_v2_models.SafetyGeometryPlane(
            point=[0, 0, 0, 1000, 0, 0, 0, 1000, 0]
        )
        (zone,) = merge_virtual_controller_zones(
            [], [_controller_zone(3, "Floor", {"plane": plane})]
        )
        self.assertIs(self._status(zone, (0, 0, -100)), ZoneStatus.UNKNOWN)
        self.assertIs(self._status(zone, (0, 0, 100)), ZoneStatus.UNKNOWN)
        self.assertTrue(zone.status_note)

    def test_a_zone_in_a_user_frame_is_placed_in_the_controller_world(self):
        sphere = wb_v2_models.SafetyGeometrySphere(center=[100, 0, 0], radius=50)
        source = _controller_zone(4, "Tool rest", {"sphere": sphere})
        source.uid_ref_cs = "1"
        frames = {
            "1": wb_v2_models.CoordinateSystem(
                coordinate_system="1",
                reference_coordinate_system="",
                position=[1000, 0, 0],
                orientation=[0, 0, math.pi / 2],
            )
        }
        (zone,) = merge_virtual_controller_zones(
            [], [source], coordinate_systems=frames
        )
        # 100 mm along the frame's x, which points along the world y.
        self.assertIs(self._status(zone, (1000, 100, 0)), ZoneStatus.INSIDE)
        self.assertIs(self._status(zone, (100, 0, 0)), ZoneStatus.OUTSIDE)

    def test_a_zone_in_an_unknown_frame_is_listed_but_not_judged(self):
        sphere = wb_v2_models.SafetyGeometrySphere(center=[100, 0, 0], radius=50)
        source = _controller_zone(4, "Tool rest", {"sphere": sphere})
        source.uid_ref_cs = "missing"
        (zone,) = merge_virtual_controller_zones([], [source], coordinate_systems={})
        self.assertFalse(zone.drawable)
        self.assertIs(self._status(zone, (100, 0, 0)), ZoneStatus.UNKNOWN)
        self.assertIn("missing", zone.status_note)

    def test_only_the_zones_of_this_motion_group_are_merged(self):
        sphere = wb_v2_models.SafetyGeometrySphere(center=[0, 0, 0], radius=50)
        first = _controller_zone(1, "Arm", {"sphere": sphere})
        second = _controller_zone(2, "Positioner", {"sphere": sphere})
        second.mg_uid = 16
        merged = merge_virtual_controller_zones(
            [], [first, second], motion_group="16@yaskawa-zones"
        )
        self.assertEqual([zone.zone_id for zone in merged], ["2"])

    def test_monitoring_zones_count_without_a_description(self):
        box = wb_v2_models.SafetyGeometryBox(
            center=[0, 0, 0], neighbour=[100, 0, 0, 0, 100, 0, 0, 0, 100]
        )
        description = wb_v2_models.MotionGroupDescription.model_construct(
            safety_zones={}
        )
        controller = [
            _controller_zone(5, "S05", {"box": box}, restricted=False),
            _controller_zone(6, "S06", {"box": box}, restricted=False),
        ]
        self.assertEqual(
            count_motion_group_zones(description, controller, "0@kuka-kr150"), 2
        )

    def test_a_hull_margin_widens_the_zone(self):
        part = wb_v2_models.Collider(
            shape=wb_v2_models.ColliderShape(
                wb_v2_models.ConvexHull(
                    shape_type="convex_hull",
                    vertices=_box_vertices((-50, -50, -50), (50, 50, 50)),
                )
            ),
            pose=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
            margin=20,
        )
        zone = SafetyZone(zone_id="1", name="", parts=(part,))
        self.assertIs(self._status(zone, (60, 0, 0)), ZoneStatus.INSIDE)
        self.assertIs(self._status(zone, (80, 0, 0)), ZoneStatus.OUTSIDE)


class TestSafetyZonesInComposedStages(omni.kit.test.AsyncTestCase):
    """Authoring that has to respect what is already in the stage."""

    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("safety_zones_review.usda")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        robot = UsdGeom.Xform.Define(self.stage, "/World/robot").GetPrim()
        # With the API, link_0 is the base the zones hang from.
        robot.ApplyAPI(wb_schema.MotionGroupAPI)
        link_0 = UsdGeom.Xform.Define(self.stage, "/World/robot/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        self.robot_path = "/World/robot"
        self.zone_set = SafetyZoneSet(
            zones=[
                SafetyZone(zone_id="4", name="Operator", parts=(_sphere(250),)),
                SafetyZone(zone_id="5", name="Rack", parts=(_sphere(100),)),
            ]
        )

    def _world(self, path):
        return UsdGeom.Xformable(
            self.stage.GetPrimAtPath(path)
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    def test_unrelated_content_named_safety_zones_survives(self):
        UsdGeom.Xform.Define(self.stage, "/World/robot/SafetyZones/CustomerGeometry")
        self.assertIsNone(
            author_safety_zones(self.stage, self.robot_path, self.zone_set)
        )
        self.assertTrue(
            self.stage.GetPrimAtPath("/World/robot/SafetyZones/CustomerGeometry")
        )

    def test_the_owner_is_stored_with_the_zones(self):
        author_safety_zones(
            self.stage, self.robot_path, self.zone_set, owner="host|cell|a|0@a"
        )
        self.assertEqual(
            safety_zones_owner(self.stage, self.robot_path), "host|cell|a|0@a"
        )

    def test_zones_from_a_sublayer_are_replaced_without_errors(self):
        sublayer = Sdf.Layer.CreateAnonymous("zones.usda")
        self.stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(self.stage, Usd.EditTarget(sublayer)):
            author_safety_zones(self.stage, self.robot_path, self.zone_set)
        fewer = SafetyZoneSet(zones=[self.zone_set.zones[0]])

        self.assertIsNotNone(author_safety_zones(self.stage, self.robot_path, fewer))

        removed = self.stage.GetPrimAtPath(zone_path(self.robot_path, "5"))
        self.assertFalse(removed.IsActive())
        self.assertTrue(
            self.stage.GetPrimAtPath(zone_path(self.robot_path, "4")).IsActive()
        )

    def test_the_drawn_zones_follow_a_moved_base(self):
        author_safety_zones(self.stage, self.robot_path, self.zone_set)
        UsdGeom.Xformable(
            self.stage.GetPrimAtPath("/World/robot/link_0")
        ).AddTranslateOp().Set(Gf.Vec3d(1, 0, 0))
        frame = controller_frame(self.stage, self.robot_path, None)

        self.assertTrue(sync_safety_zones_frame(self.stage, self.robot_path, frame))

        group = self._world(safety_zones_path(self.robot_path))
        np.testing.assert_allclose(
            list(group.ExtractTranslation()), list(frame.ExtractTranslation())
        )
        self.assertFalse(sync_safety_zones_frame(self.stage, self.robot_path, frame))

    def test_a_concave_prism_is_drawn_as_one_closed_mesh(self):
        (zone,) = merge_virtual_controller_zones([], [_prism_zone(_L_SHAPE, 0, 1000)])
        author_safety_zones(self.stage, self.robot_path, SafetyZoneSet(zones=[zone]))
        mesh = UsdGeom.Mesh(
            self.stage.GetPrimAtPath(f"{zone_path(self.robot_path, '1')}/Part_0")
        )
        counts = list(mesh.GetFaceVertexCountsAttr().Get())
        # Four triangles per cap for six corners, and one quad per side.
        self.assertEqual(counts.count(3), 8)
        self.assertEqual(counts.count(4), 6)


class TestSafetyZoneServiceIdentity(omni.kit.test.AsyncTestCase):
    def _config(self, controller):
        return MotionGroupConfiguration(
            name=f"0@{controller}",
            prim_path="/World/robot",
            enabled=True,
            motion_stream_configuration=MotionStreamConfiguration(
                host="nova.example.com",
                secure_connection=False,
                cell="cell",
                controller=controller,
                motion_group=f"0@{controller}",
            ),
        )

    async def test_a_rebound_robot_gets_the_zones_of_its_new_controller(self):
        async def fetch(stream):
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id=stream.controller, name="", parts=())]
            )

        service = SafetyZoneService()
        self.addCleanup(service.destroy)
        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await service.load(self._config("a"))
            zones_b = await service.load(self._config("b"))

        self.assertEqual([zone.zone_id for zone in zones_b.zones], ["b"])
        self.assertEqual(service.zone_set(self._config("a")).zones[0].zone_id, "a")


class TestControllerSafetyStateExpiry(omni.kit.test.AsyncTestCase):
    async def test_the_state_expires_when_the_controller_falls_silent(self):
        now = [100.0]
        state = ControllerSafetyState(
            MotionStreamConfiguration(
                host="nova.example.com",
                secure_connection=False,
                cell="cell",
                controller="kuka",
                motion_group="0@kuka",
            ),
            clock=lambda: now[0],
        )
        state.receive(b'{"safety_state": "SAFETY_STATE_NORMAL"}')
        self.assertEqual(state.safety_state, "SAFETY_STATE_NORMAL")

        now[0] += 5.0

        self.assertIsNone(state.safety_state)


def _rotated_about_x(points, degrees):
    angle = math.radians(degrees)
    rotation = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, math.cos(angle), -math.sin(angle)],
            [0.0, math.sin(angle), math.cos(angle)],
        ]
    )
    return (np.asarray(points, dtype=float) @ rotation.T).tolist()


def _margin_cube(margin):
    return wb_v2_models.Collider(
        shape=wb_v2_models.ColliderShape(
            wb_v2_models.ConvexHull(
                shape_type="convex_hull",
                vertices=_box_vertices((-50, -50, -50), (50, 50, 50)),
            )
        ),
        pose=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
        margin=margin,
    )


class TestSafetyZoneReviewGeometry(omni.kit.test.AsyncTestCase):
    """Boundaries, tilted prisms and margins the first geometry got wrong."""

    def _status(self, zone, point):
        return zone_status(zone, np.array([point], dtype=float))

    def test_every_edge_and_corner_of_a_prism_counts_as_inside(self):
        (zone,) = merge_virtual_controller_zones(
            [], [_prism_zone([0, 0, 100, 0, 100, 100, 0, 100], 0, 100, inverted=False)]
        )
        on_the_boundary = [
            (0, 50, 50),
            (100, 50, 50),
            (50, 0, 50),
            (50, 100, 50),
            (0, 0, 50),
            (100, 0, 50),
            (100, 100, 50),
            (0, 100, 50),
        ]
        for point in on_the_boundary:
            self.assertIs(self._status(zone, point), ZoneStatus.INSIDE, point)
        self.assertIs(self._status(zone, (100.5, 50, 50)), ZoneStatus.OUTSIDE)
        self.assertIs(self._status(zone, (50, -0.5, 50)), ZoneStatus.OUTSIDE)

    def test_a_tilted_keep_in_prism_keeps_its_notch(self):
        walls = _l_shape_walls(0, 1000)
        (zone,) = zones_from_description(
            {
                f"1__0_{face}": _hull(_rotated_about_x(points, 45))
                for face, points in walls.items()
            }
        )
        self.assertIsNotNone(zone.prism)
        inside = _rotated_about_x([(500, 1500, 500)], 45)[0]
        notch = _rotated_about_x([(1400, 1400, 500)], 45)[0]
        self.assertIs(self._status(zone, inside), ZoneStatus.INSIDE)
        self.assertIs(self._status(zone, notch), ZoneStatus.OUTSIDE)

    def test_faces_that_close_no_prism_are_not_judged(self):
        apex = [50, 50, 100]
        base = [[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]]
        faces = {"bottom": base}
        for index, (start, end) in enumerate(zip(base, base[1:] + base[:1])):
            faces[f"side_{index}"] = [start, end, apex]
        (zone,) = zones_from_description(
            {f"1__0_{face}": _hull(points) for face, points in faces.items()}
        )
        self.assertTrue(zone.keep_in)
        self.assertIsNone(zone.prism)
        self.assertTrue(zone.status_note)
        self.assertIs(self._status(zone, (50, 50, 10)), ZoneStatus.UNKNOWN)

    def test_a_hull_margin_reaches_as_far_as_containment_does(self):
        part = _margin_cube(20)
        vertices = shape_vertices(part, with_margin=True)
        np.testing.assert_allclose(np.abs(vertices).max(axis=0), [70, 70, 70])
        zone = SafetyZone(zone_id="1", name="", parts=(part,))
        self.assertIs(self._status(zone, (69, 69, 69)), ZoneStatus.INSIDE)
        self.assertIs(self._status(zone, (71, 0, 0)), ZoneStatus.OUTSIDE)


def _gprims(root):
    return [prim for prim in Usd.PrimRange(root) if prim.IsA(UsdGeom.Gprim)]


class TestSafetyZonesDrawnWithoutShadows(omni.kit.test.AsyncTestCase):
    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("safety_zones_shadows.usda")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        robot = UsdGeom.Xform.Define(self.stage, "/World/robot").GetPrim()
        robot.ApplyAPI(wb_schema.MotionGroupAPI)
        link_0 = UsdGeom.Xform.Define(self.stage, "/World/robot/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        (prism_zone,) = merge_virtual_controller_zones(
            [], [_prism_zone(_L_SHAPE, 0, 1000, zone_id=3)]
        )
        self.zone_set = SafetyZoneSet(
            zones=[
                SafetyZone(zone_id="1", name="Sphere", parts=(_sphere(100),)),
                SafetyZone(zone_id="2", name="Cube", parts=(_margin_cube(20),)),
                prism_zone,
            ]
        )

    def _assert_no_shadows(self):
        group = self.stage.GetPrimAtPath(safety_zones_path("/World/robot"))
        gprims = [
            prim for prim in _gprims(group) if "Looks" not in prim.GetPath().pathString
        ]
        self.assertGreaterEqual(len(gprims), 3)
        for prim in gprims:
            attribute = prim.GetAttribute("primvars:doNotCastShadows")
            self.assertTrue(attribute and attribute.Get(), prim.GetPath())

    def test_every_zone_part_casts_no_shadow(self):
        author_safety_zones(self.stage, "/World/robot", self.zone_set)
        self._assert_no_shadows()

    def test_parts_that_are_reused_by_a_redraw_cast_no_shadow(self):
        author_safety_zones(self.stage, "/World/robot", self.zone_set)
        for prim in _gprims(
            self.stage.GetPrimAtPath(safety_zones_path("/World/robot"))
        ):
            prim.GetAttribute("primvars:doNotCastShadows").Set(False)
        author_safety_zones(self.stage, "/World/robot", self.zone_set)
        self._assert_no_shadows()

    def test_a_hull_margin_is_drawn_where_containment_ends(self):
        author_safety_zones(self.stage, "/World/robot", self.zone_set)
        mesh = UsdGeom.Mesh(
            self.stage.GetPrimAtPath(f"{zone_path('/World/robot', '2')}/Part_0")
        )
        points = np.array(mesh.GetPointsAttr().Get())
        np.testing.assert_allclose(np.abs(points).max(axis=0), [0.07] * 3, atol=1e-6)


class TestSafetyZoneFrameFollowing(omni.kit.test.AsyncTestCase):
    """A centimetre stage, where a stage-length tolerance is far too coarse for
    a rotation."""

    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("safety_zones_following.usda")
        UsdGeom.SetStageMetersPerUnit(self.stage, 0.01)
        robot = UsdGeom.Xform.Define(self.stage, "/World/robot").GetPrim()
        robot.ApplyAPI(wb_schema.MotionGroupAPI)
        link_0 = UsdGeom.Xform.Define(self.stage, "/World/robot/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        self.turn = link_0.AddRotateZOp()
        self.turn.Set(0.0)
        author_safety_zones(
            self.stage,
            "/World/robot",
            SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=(_sphere(100),))]
            ),
        )

    def _sync(self):
        frame = controller_frame(self.stage, "/World/robot", None)
        return sync_safety_zones_frame(self.stage, "/World/robot", frame)

    def test_a_half_degree_turn_of_the_base_moves_the_zones(self):
        self.turn.Set(0.5)
        self.assertTrue(self._sync())

    def test_noise_far_below_a_degree_leaves_the_zones_alone(self):
        self.turn.Set(1e-5)
        self.assertFalse(self._sync())


def _connected_robot(stage, controller="a"):
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/robot")
    config = MotionGroupConfiguration(
        name=f"0@{controller}",
        prim_path="/World/robot",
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
    if not stage.GetPrimAtPath("/World/robot/link_0"):
        link_0 = UsdGeom.Xform.Define(stage, "/World/robot/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
    return config


class TestSafetyZoneServiceLifecycle(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        self.config_a = _connected_robot(self.stage, "a")
        self.service = SafetyZoneService()
        self.addCleanup(self.service.destroy)

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def _next_updates(self, count=3):
        for _ in range(count):
            await omni.kit.app.get_app().next_update_async()

    async def test_a_late_show_does_not_overwrite_the_zones_of_a_newer_connection(self):
        gate = asyncio.Event()

        async def fetch(stream):
            if stream.controller == "a":
                await gate.wait()
            return SafetyZoneSet(
                zones=[
                    SafetyZone(
                        zone_id=stream.controller, name="", parts=(_sphere(100),)
                    )
                ]
            )

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            late = asyncio.ensure_future(self.service.show(self.config_a, True))
            await self._next_updates()
            config_b = _connected_robot(self.stage, "b")
            self.assertTrue(await self.service.show(config_b, True))
            gate.set()
            self.assertFalse(await late)

        self.assertEqual(
            safety_zones_owner(self.stage, "/World/robot"), connection_owner(config_b)
        )
        self.assertFalse(
            self.stage.GetPrimAtPath(zone_path("/World/robot", "a")).IsValid()
        )

    async def test_resumed_zones_take_the_colors_of_the_settings(self):
        async def fetch(_stream):
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=(_sphere(100),))]
            )

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await self.service.show(self.config_a, True)
        looks = f"{safety_zones_path('/World/robot')}/Looks"
        # As a stage saved before the palette changed brings them back.
        set_translucent_material_color(self.stage, f"{looks}/KeepIn", (0.5, 0.0, 0.5))
        self.service.stop_following()

        self.service.resume(self.config_a)

        color = (
            self.stage.GetPrimAtPath(f"{looks}/KeepIn/PreviewSurface")
            .GetAttribute("inputs:diffuseColor")
            .Get()
        )
        expected = linear_rgb(overlay_color_rgb(KEEP_IN))
        self.assertTrue(Gf.IsClose(color, Gf.Vec3f(*expected), 1e-5))

    async def test_zones_saved_without_wire_materials_still_resume(self):
        async def fetch(_stream):
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=(_sphere(100),))]
            )

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await self.service.show(self.config_a, True)
        looks = self.stage.GetPrimAtPath(f"{safety_zones_path('/World/robot')}/Looks")
        # A stage saved before the zones had wireframes has no wire materials.
        for look in list(looks.GetChildren()):
            if look.GetName().endswith("Wire"):
                self.stage.RemovePrim(look.GetPath())
        self.service.stop_following()

        self.service.resume(self.config_a)

        self.assertTrue(self.service.following("/World/robot"))

    async def test_zones_shown_without_the_inspector_follow_the_base(self):
        async def fetch(_stream):
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=(_sphere(100),))]
            )

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await self.service.show(self.config_a, True)
        UsdGeom.Xformable(
            self.stage.GetPrimAtPath("/World/robot/link_0")
        ).AddTranslateOp().Set(Gf.Vec3d(1, 0, 0))

        self.service.follow_bases()

        group = UsdGeom.Xformable(
            self.stage.GetPrimAtPath(safety_zones_path("/World/robot"))
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        np.testing.assert_allclose(
            list(group.ExtractTranslation()), [1, 0, 0], atol=1e-6
        )

    async def test_a_stage_that_closes_during_a_tick_ends_the_following(self):
        async def fetch(_stream):
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=(_sphere(100),))]
            )

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await self.service.show(self.config_a, True)
        self.assertTrue(self.service.following("/World/robot"))

        def expired(*_args):
            raise Tf.CppException("Used expired prim")

        with patch.object(safety_zone_service_module, "safety_zones_owner", expired):
            self.service.follow_bases()

        self.assertFalse(self.service.following("/World/robot"))

    async def test_zones_that_are_hidden_are_no_longer_followed(self):
        async def fetch(_stream):
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=(_sphere(100),))]
            )

        with patch.object(safety_zone_service_module, "fetch_safety_zones", fetch):
            await self.service.show(self.config_a, True)
            await self.service.show(self.config_a, False)
        UsdGeom.Xformable(
            self.stage.GetPrimAtPath("/World/robot/link_0")
        ).AddTranslateOp().Set(Gf.Vec3d(1, 0, 0))

        self.service.follow_bases()

        group = UsdGeom.Xformable(
            self.stage.GetPrimAtPath(safety_zones_path("/World/robot"))
        ).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        np.testing.assert_allclose(
            list(group.ExtractTranslation()), [0, 0, 0], atol=1e-6
        )


class TestHullMarginAwayFromTheOrigin(omni.kit.test.AsyncTestCase):
    """The margin reaches as far in the drawing as in the check, wherever the
    hull sits and however it is turned."""

    def setUp(self):
        self.rotation = rotvec_to_matrix(0.235, 0.612, 0.402)
        self.centre = np.array([1000.0, 1000.0, 1000.0])
        cube = np.array(_box_vertices((-50, -50, -50), (50, 50, 50)), dtype=float)
        self.part = wb_v2_models.Collider(
            shape=wb_v2_models.ColliderShape(
                wb_v2_models.ConvexHull(
                    shape_type="convex_hull",
                    vertices=(cube @ self.rotation.T + self.centre).tolist(),
                )
            ),
            pose=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
            margin=20,
        )

    def test_the_corners_of_a_translated_and_turned_hull_move_out_by_the_margin(self):
        corners = shape_vertices(self.part, with_margin=True)
        self.assertEqual(8, len(corners))
        local = (corners - self.centre) @ self.rotation
        np.testing.assert_allclose(np.abs(local), np.full((8, 3), 70.0), atol=1e-3)

    def test_a_point_the_check_counts_as_inside_is_inside_the_drawing(self):
        point = self.centre + self.rotation @ np.array([65.0, 0.0, 0.0])
        zone = SafetyZone(zone_id="1", name="", parts=(self.part,))
        self.assertIs(zone_status(zone, np.array([point])), ZoneStatus.INSIDE)
        corners = shape_vertices(self.part, with_margin=True)
        local = (corners - self.centre) @ self.rotation
        self.assertGreater(np.abs(local[:, 0]).max(), 65.0)


def _capsule(radius, cylinder_height, position=(0, 0, 0)):
    return _collider(
        wb_v2_models.Capsule(
            shape_type="capsule", radius=radius, cylinder_height=cylinder_height
        ),
        position,
    )


def _cylinder(radius, height):
    return _collider(
        wb_v2_models.Cylinder(shape_type="cylinder", radius=radius, height=height)
    )


def _lozenge(radius, distance_x, distance_y):
    return _collider(
        wb_v2_models.RectangularCapsule(
            shape_type="rectangular_capsule",
            radius=radius,
            sphere_center_distance_x=distance_x,
            sphere_center_distance_y=distance_y,
        )
    )


def _wire_zone_set():
    (prism_zone,) = merge_virtual_controller_zones(
        [], [_prism_zone(_L_SHAPE, 0, 1000, zone_id=7)]
    )
    flat = _hull([[0, 0, 0], [100, 0, 0], [100, 50, 0], [0, 50, 0]])
    return SafetyZoneSet(
        zones=[
            SafetyZone(zone_id="1", name="Cube", parts=(_margin_cube(0),)),
            SafetyZone(zone_id="2", name="Sphere", parts=(_sphere(100),)),
            SafetyZone(zone_id="3", name="Capsule", parts=(_capsule(50, 200),)),
            SafetyZone(zone_id="4", name="Cylinder", parts=(_cylinder(50, 200),)),
            SafetyZone(zone_id="5", name="Lozenge", parts=(_lozenge(20, 200, 120),)),
            SafetyZone(zone_id="6", name="Face", parts=(flat,)),
            prism_zone,
            SafetyZone(
                zone_id="8",
                name="Two parts",
                parts=(_sphere(30, (500, 0, 0)), _sphere(40, (-500, 0, 0))),
            ),
            SafetyZone(zone_id="9", name="Margin", parts=(_margin_cube(20),)),
        ]
    )


ROBOT_PATH = "/World/robot"


def _wire_stage(name, meters_per_unit=1.0):
    stage = Usd.Stage.CreateInMemory(name)
    UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)
    robot = UsdGeom.Xform.Define(stage, ROBOT_PATH).GetPrim()
    robot.ApplyAPI(wb_schema.MotionGroupAPI)
    link_0 = UsdGeom.Xform.Define(stage, f"{ROBOT_PATH}/link_0")
    UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
    return stage


def _wire_prim(stage, zone_id, index=0):
    return stage.GetPrimAtPath(f"{zone_path(ROBOT_PATH, zone_id)}/Wire_{index}")


def _part_prim(stage, zone_id, index=0):
    return stage.GetPrimAtPath(f"{zone_path(ROBOT_PATH, zone_id)}/Part_{index}")


def _curve_counts(stage, zone_id, index=0):
    curves = UsdGeom.BasisCurves(_wire_prim(stage, zone_id, index))
    return list(curves.GetCurveVertexCountsAttr().Get())


class TestZoneWiresInStage(omni.kit.test.AsyncTestCase):
    def setUp(self):
        self.stage = _wire_stage("zone_wires.usda")
        self.zone_set = _wire_zone_set()
        author_safety_zones(self.stage, ROBOT_PATH, self.zone_set)

    def test_every_zone_part_has_a_wire_beside_it(self):
        for zone in self.zone_set.zones:
            parts = len(zone.parts) if zone.prism is None else 1
            for index in range(parts):
                self.assertTrue(_part_prim(self.stage, zone.zone_id, index))
                self.assertTrue(
                    _wire_prim(self.stage, zone.zone_id, index).IsA(
                        UsdGeom.BasisCurves
                    ),
                    (zone.zone_id, index),
                )

    def test_a_wire_is_a_linear_curve_of_constant_width(self):
        curves = UsdGeom.BasisCurves(_wire_prim(self.stage, "1"))
        self.assertEqual(UsdGeom.Tokens.linear, curves.GetTypeAttr().Get())
        self.assertEqual(UsdGeom.Tokens.constant, curves.GetWidthsInterpolation())
        widths = list(curves.GetWidthsAttr().Get())
        self.assertEqual(1, len(widths))
        points_mm = np.array(curves.GetPointsAttr().Get(), dtype=float) * 1000.0
        self.assertAlmostEqual(wire_width_mm(points_mm) / 1000.0, widths[0], places=6)

    def test_the_width_is_the_same_on_a_centimetre_stage(self):
        stage = _wire_stage("zone_wires_cm.usda", meters_per_unit=0.01)
        author_safety_zones(stage, ROBOT_PATH, self.zone_set)
        in_metres = UsdGeom.BasisCurves(_wire_prim(self.stage, "1")).GetWidthsAttr()
        in_centimetres = UsdGeom.BasisCurves(_wire_prim(stage, "1")).GetWidthsAttr()
        self.assertAlmostEqual(
            in_metres.Get()[0] * 100.0, in_centimetres.Get()[0], places=4
        )

    def test_a_cube_is_drawn_with_its_twelve_edges(self):
        self.assertEqual([2] * 12, _curve_counts(self.stage, "1"))

    def test_a_face_is_drawn_with_its_outline(self):
        self.assertEqual([2] * 4, _curve_counts(self.stage, "6"))

    def test_a_prism_is_drawn_with_three_edges_per_corner(self):
        self.assertEqual(3 * 6, len(_curve_counts(self.stage, "7")))

    def test_a_sphere_is_drawn_with_three_rings(self):
        self.assertEqual(3, len(_curve_counts(self.stage, "2")))

    def test_a_capsule_a_cylinder_and_a_lozenge_are_drawn_with_rings_and_profiles(self):
        self.assertEqual(4, len(_curve_counts(self.stage, "3")))
        self.assertEqual(6, len(_curve_counts(self.stage, "4")))
        self.assertEqual(3, len(_curve_counts(self.stage, "5")))

    def test_each_part_of_a_zone_has_its_own_wire(self):
        self.assertEqual(3, len(_curve_counts(self.stage, "8", 0)))
        self.assertEqual(3, len(_curve_counts(self.stage, "8", 1)))

    def test_a_wire_reaches_as_far_as_the_solid_with_its_margin(self):
        points = np.array(
            UsdGeom.BasisCurves(_wire_prim(self.stage, "9")).GetPointsAttr().Get()
        )
        np.testing.assert_allclose(np.abs(points).max(axis=0), [0.07] * 3, atol=1e-6)

    def test_a_wire_sits_where_its_part_does(self):
        part = UsdGeom.Xformable(_part_prim(self.stage, "2")).GetLocalTransformation(
            Usd.TimeCode.Default()
        )
        wire = UsdGeom.Xformable(_wire_prim(self.stage, "2")).GetLocalTransformation(
            Usd.TimeCode.Default()
        )
        self.assertEqual(part, wire)

    def test_a_wire_is_not_physics(self):
        for prim in Usd.PrimRange(
            self.stage.GetPrimAtPath(safety_zones_path(ROBOT_PATH))
        ):
            self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI), prim.GetPath())

    def test_a_part_that_is_gone_takes_its_wire_with_it(self):
        smaller = SafetyZoneSet(
            zones=[SafetyZone(zone_id="8", name="One part", parts=(_sphere(30),))]
        )
        author_safety_zones(self.stage, ROBOT_PATH, smaller)
        self.assertTrue(_wire_prim(self.stage, "8", 0).IsActive())
        self.assertFalse(_wire_prim(self.stage, "8", 1).IsActive())
        self.assertFalse(_part_prim(self.stage, "8", 1).IsActive())

    def test_every_wire_casts_no_shadow(self):
        group = self.stage.GetPrimAtPath(safety_zones_path(ROBOT_PATH))
        wires = [prim for prim in _gprims(group) if prim.IsA(UsdGeom.BasisCurves)]
        self.assertGreaterEqual(len(wires), len(self.zone_set.zones))
        for prim in wires:
            prim.GetAttribute("primvars:doNotCastShadows").Set(False)

        author_safety_zones(self.stage, ROBOT_PATH, self.zone_set)

        for prim in wires:
            attribute = prim.GetAttribute("primvars:doNotCastShadows")
            self.assertTrue(attribute and attribute.Get(), prim.GetPath())


def _own_visibility(prim):
    return UsdGeom.Imageable(prim).GetVisibilityAttr().Get()


def _display_stage(mode):
    stage = _wire_stage("zone_display.usda")
    author_safety_zones(stage, ROBOT_PATH, _wire_zone_set(), display=mode)
    return stage


class TestZoneDisplayInStage(omni.kit.test.AsyncTestCase):
    def _assert_drawn_as(self, stage, solid, wire):
        for zone_id in ("1", "2", "8"):
            for index in range(2 if zone_id == "8" else 1):
                self.assertEqual(
                    solid,
                    _own_visibility(_part_prim(stage, zone_id, index))
                    != UsdGeom.Tokens.invisible,
                    (zone_id, index),
                )
                self.assertEqual(
                    wire,
                    _own_visibility(_wire_prim(stage, zone_id, index))
                    != UsdGeom.Tokens.invisible,
                    (zone_id, index),
                )

    def test_blocks_are_drawn_without_edges(self):
        self._assert_drawn_as(_display_stage(ZoneDisplay.SOLID), True, False)

    def test_a_wireframe_is_drawn_without_blocks(self):
        self._assert_drawn_as(_display_stage(ZoneDisplay.WIREFRAME), False, True)

    def test_both_draws_blocks_and_edges(self):
        self._assert_drawn_as(_display_stage(ZoneDisplay.BOTH), True, True)

    def test_switching_the_mode_only_changes_visibility(self):
        stage = _display_stage(ZoneDisplay.SOLID)
        marker = Vt.Vec3fArray([Gf.Vec3f(9, 9, 9)])
        wire_points = UsdGeom.BasisCurves(_wire_prim(stage, "2")).GetPointsAttr()
        wire_points.Set(marker)
        part_radius = UsdGeom.Sphere(_part_prim(stage, "2")).GetRadiusAttr()
        part_radius.Set(7.0)

        for mode in (ZoneDisplay.WIREFRAME, ZoneDisplay.BOTH, ZoneDisplay.SOLID):
            set_zone_display(stage, ROBOT_PATH, mode)

        self.assertEqual(marker, wire_points.Get())
        self.assertEqual(7.0, part_radius.Get())

    def test_the_same_mode_again_writes_nothing(self):
        stage = _display_stage(ZoneDisplay.WIREFRAME)
        counter = EditCounter(stage)
        try:
            set_zone_display(stage, ROBOT_PATH, ZoneDisplay.WIREFRAME)
        finally:
            counter.stop()
        self.assertEqual(0, counter.count)

    def test_a_hidden_zone_stays_hidden_in_every_mode(self):
        stage = _display_stage(ZoneDisplay.SOLID)
        set_zone_visible(stage, ROBOT_PATH, "2", False)
        for mode in ZoneDisplay:
            set_zone_display(stage, ROBOT_PATH, mode)
            self.assertFalse(zone_visible(stage, ROBOT_PATH, "2"), mode)
            self.assertTrue(zone_visible(stage, ROBOT_PATH, "1"), mode)
            for prim in (_part_prim(stage, "2"), _wire_prim(stage, "2")):
                self.assertEqual(
                    UsdGeom.Tokens.invisible,
                    UsdGeom.Imageable(prim).ComputeVisibility(),
                    (mode, prim.GetPath()),
                )

    def test_hidden_zones_stay_hidden_when_they_are_drawn_again(self):
        stage = _display_stage(ZoneDisplay.WIREFRAME)
        set_safety_zones_visible(stage, ROBOT_PATH, False)
        set_zone_visible(stage, ROBOT_PATH, "2", False)

        author_safety_zones(
            stage, ROBOT_PATH, _wire_zone_set(), display=ZoneDisplay.BOTH
        )

        self.assertFalse(safety_zones_visible(stage, ROBOT_PATH))
        self.assertFalse(zone_visible(stage, ROBOT_PATH, "2"))
        self.assertTrue(zone_visible(stage, ROBOT_PATH, "1"))

    def test_drawing_again_keeps_the_mode(self):
        stage = _display_stage(ZoneDisplay.WIREFRAME)
        author_safety_zones(
            stage, ROBOT_PATH, _wire_zone_set(), display=ZoneDisplay.WIREFRAME
        )
        self._assert_drawn_as(stage, False, True)

    def test_the_setting_decides_when_no_mode_is_given(self):
        settings = carb.settings.get_settings()
        previous = settings.get_as_string(ZONE_DISPLAY_SETTING)
        self.addCleanup(settings.set_string, ZONE_DISPLAY_SETTING, previous)
        settings.set_string(ZONE_DISPLAY_SETTING, "wireframe")
        stage = _wire_stage("zone_display_setting.usda")

        author_safety_zones(stage, ROBOT_PATH, _wire_zone_set())

        self._assert_drawn_as(stage, False, True)

    def test_zones_drawn_without_wires_stay_visible_in_wireframe_mode(self):
        stage = _display_stage(ZoneDisplay.SOLID)
        for zone_id in ("1", "2", "8"):
            for index in range(2 if zone_id == "8" else 1):
                stage.RemovePrim(_wire_prim(stage, zone_id, index).GetPath())

        set_zone_display(stage, ROBOT_PATH, ZoneDisplay.WIREFRAME)

        for zone_id in ("1", "2", "8"):
            self.assertNotEqual(
                UsdGeom.Tokens.invisible,
                _own_visibility(_part_prim(stage, zone_id)),
                zone_id,
            )

    def test_drawing_zones_of_an_earlier_version_again_adds_their_wires(self):
        stage = _display_stage(ZoneDisplay.SOLID)
        for zone_id in ("1", "2", "8"):
            for index in range(2 if zone_id == "8" else 1):
                stage.RemovePrim(_wire_prim(stage, zone_id, index).GetPath())
        self.assertFalse(_wire_prim(stage, "2"))

        author_safety_zones(
            stage, ROBOT_PATH, _wire_zone_set(), display=ZoneDisplay.WIREFRAME
        )

        self.assertTrue(_wire_prim(stage, "2").IsA(UsdGeom.BasisCurves))
        self._assert_drawn_as(stage, False, True)

    def test_nothing_is_set_where_no_zones_are_drawn(self):
        stage = _wire_stage("zone_display_none.usda")
        self.assertFalse(set_zone_display(stage, ROBOT_PATH, ZoneDisplay.BOTH))


class TestZoneOutlineWidth(omni.kit.test.AsyncTestCase):
    """The outline grows with the part, between a thin and a still readable line."""

    @staticmethod
    def _box(size_mm: float) -> np.ndarray:
        return np.array([[0.0, 0.0, 0.0], [size_mm, size_mm, size_mm]])

    def test_a_small_part_gets_the_thinnest_line(self):
        self.assertAlmostEqual(2.0, wire_width_mm(self._box(100.0)))

    def test_a_part_the_size_of_a_cell_gets_the_widest_line(self):
        self.assertAlmostEqual(8.0, wire_width_mm(self._box(5000.0)))

    def test_a_part_in_between_gets_a_share_of_its_diagonal(self):
        diagonal = math.sqrt(3.0) * 1500.0
        self.assertAlmostEqual(diagonal * 0.002, wire_width_mm(self._box(1500.0)))

    def test_no_line_is_as_wide_as_before(self):
        self.assertLess(wire_width_mm(self._box(100000.0)), 16.0)


class TestZonesToCount(omni.kit.test.AsyncTestCase):
    """The zone count of Connect to NOVA reads the virtual controller's zones
    whenever the controller supports zones, not only when a description has none."""

    class _VirtualControllers:
        def __init__(self, zones):
            self.zones = zones
            self.calls = 0

        async def get_virtual_controller_safety_zones(self, cell, controller):
            self.calls += 1
            return types.SimpleNamespace(safety_zones=self.zones)

    async def _fetch(self, api, supports_zones=True):
        description = types.SimpleNamespace(supports_safety_zones=supports_zones)
        return await fetch_zones_to_count(api, description, "cell", "kuka", 1.0)

    async def test_the_controller_zones_are_read_even_if_a_description_has_one(self):
        zones = [object(), object(), object()]
        api = self._VirtualControllers(zones)

        self.assertEqual(zones, await self._fetch(api))
        self.assertEqual(1, api.calls)

    async def test_a_controller_without_zone_support_is_not_asked(self):
        api = self._VirtualControllers([object()])

        self.assertIsNone(await self._fetch(api, supports_zones=False))
        self.assertEqual(0, api.calls)
