"""Unit tests for the camera capture service data handling.

The replicator capture itself needs a renderer, so these tests patch the
replicator module and cover the data handling around it: non-finite depth sanitizing, the no-labels point cloud
guard, stage-unit scaling, and the pending-capture retry with cleanup.
"""

import asyncio
from unittest import mock

import carb.settings
import numpy as np
import omni.kit.test
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom

import wandelbots.omni.periphery.camera_capture_service as capture_service_module
from wandelbots.omni.periphery.camera_capture_service import (
    ASYNC_RENDERING_SETTING,
    CameraCaptureService,
    NoCameraAtPathError,
    NoLabeledObjectsError,
    open_render_gate_while_idle,
)
from wandelbots.omni.utils.synthetic_data import SyntheticDataUtils
from wandelbots.omni.utils.math import pose_to_matrix
from wandelbots.omni.utils.prims import PrimUtils


def _capture_returning(data):
    """Stands in for the renderer: every annotator answers data at once."""
    annotator = mock.Mock()
    annotator.get_data.return_value = data
    return mock.patch.object(
        capture_service_module,
        "rep",
        _replicator_with_annotator(annotator, mock.Mock()),
    )


# One bounding_box_3d annotator row, in the dtype replicator hands back.
BOUNDING_BOX_3D_DTYPE = np.dtype(
    [
        ("semanticId", "<u4"),
        ("x_min", "<f4"),
        ("y_min", "<f4"),
        ("z_min", "<f4"),
        ("x_max", "<f4"),
        ("y_max", "<f4"),
        ("z_max", "<f4"),
        ("transform", "<f4", (4, 4)),
        ("occlusionRatio", "<f4"),
    ]
)


class TestCameraCaptureDataHandling(omni.kit.test.AsyncTestCase):
    def setUp(self):
        self.service = CameraCaptureService()

    async def test_distance_json_replaces_non_finite_values_with_zero(self):
        # SceneUtils reads the stage from the usd context, so the unit has to
        # be set there rather than on an in-memory stage.
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 1.0)
        capture = np.array([[1.5, np.inf], [np.nan, -np.inf]], dtype=np.float32)
        with _capture_returning(capture):
            distance = await self.service.get_distance("/World/Camera", (2, 2))
        self.assertEqual(distance, [[1500.0, 0.0], [0.0, 0.0]])

    async def test_distance_scales_stage_units_to_millimetres(self):
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 0.01)
        capture = np.array([[1.0, 2.0]], dtype=np.float32)

        with _capture_returning(capture):
            distance = await self.service.get_distance("/World/Camera", (2, 1))

        # 1 cm is 10 mm
        self.assertEqual(distance, [[10.0, 20.0]])

    async def test_camera_intrinsics_scale_with_requested_resolution(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))

        self.assertAlmostEqual(intrinsics[0][0], 1280 * 24.0 / 20.955, places=3)
        # fy is fx: Isaac Sim renders square pixels, so it does not come from
        # the authored verticalAperture.
        self.assertAlmostEqual(intrinsics[1][1], 1280 * 24.0 / 20.955, places=3)
        self.assertEqual(intrinsics[0][2], 640.0)
        self.assertEqual(intrinsics[1][2], 360.0)
        self.assertEqual(intrinsics[2], [0.0, 0.0, 1.0])

    async def test_camera_intrinsics_halve_with_half_the_resolution(self):
        """The same camera rendered smaller has proportionally smaller fx/fy -
        this is what makes pairing intrinsics with the wrong resolution wrong."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)

        full = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))
        half = self.service.get_camera_intrinsics("/World/Camera", (640, 360))

        self.assertAlmostEqual(full[0][0] / 2.0, half[0][0], places=6)
        self.assertAlmostEqual(full[1][1] / 2.0, half[1][1], places=6)

    async def test_pixels_stay_square_at_any_requested_aspect_ratio(self):
        """The authored verticalAperture belongs to the camera's own resolution.

        Pairing it with a different requested height made fy anamorphic: a ZED
        authored at 1920x1080 and asked for 1280x720 reported an fy that skewed
        every unprojection downstream. Isaac Sim renders square pixels, so fy
        follows fx whatever aspect ratio is asked for.
        """
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        # In sync with 1920x1080, the camera's native resolution.
        camera.GetVerticalApertureAttr().Set(20.955 * 1080.0 / 1920.0)

        for resolution in ((1920, 1080), (1280, 720), (640, 640), (800, 1200)):
            with self.subTest(resolution=resolution):
                intrinsics = self.service.get_camera_intrinsics(
                    "/World/Camera", resolution
                )

                self.assertAlmostEqual(intrinsics[0][0], intrinsics[1][1], places=6)

    async def test_an_out_of_sync_vertical_aperture_does_not_skew_fy(self):
        """The attribute can be left at anything; it must not reach the matrix."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(3.0)

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))

        self.assertAlmostEqual(intrinsics[0][0], intrinsics[1][1], places=6)

    async def test_a_lens_shift_moves_the_principal_point(self):
        """The principal point is where USD's own frustum projects the optical axis."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)
        camera.GetHorizontalApertureOffsetAttr().Set(0.4)
        camera.GetVerticalApertureOffsetAttr().Set(-0.3)
        projection = camera.GetCamera(
            Usd.TimeCode.Default()
        ).frustum.ComputeProjectionMatrix()
        axis = projection.Transform(Gf.Vec3d(0.0, 0.0, -2.0))

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))

        self.assertAlmostEqual(intrinsics[0][2], (axis[0] + 1.0) / 2.0 * 1280, places=3)
        self.assertAlmostEqual(intrinsics[1][2], (1.0 - axis[1]) / 2.0 * 720, places=3)

    async def test_the_lens_shift_scales_with_the_requested_resolution(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetHorizontalApertureOffsetAttr().Set(0.0705)
        camera.GetVerticalApertureOffsetAttr().Set(-0.3)

        full = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))
        half = self.service.get_camera_intrinsics("/World/Camera", (640, 360))

        self.assertGreater(abs(full[0][2] - 640.0), 1.0)
        self.assertGreater(abs(full[1][2] - 360.0), 1.0)
        self.assertAlmostEqual(full[0][2], 2.0 * half[0][2], places=6)
        self.assertAlmostEqual(full[1][2], 2.0 * half[1][2], places=6)

    async def test_an_out_of_sync_vertical_aperture_does_not_move_cy(self):
        """Isaac Sim renders square pixels, so the vertical shift scales like fx."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(20.955 * 720.0 / 1280.0)
        camera.GetVerticalApertureOffsetAttr().Set(-0.3)
        in_sync = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))

        camera.GetVerticalApertureAttr().Set(3.0)
        out_of_sync = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))

        self.assertAlmostEqual(in_sync[1][2], out_of_sync[1][2], places=6)

    async def test_get_depth_capture_combines_distance_and_intrinsics(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)
        capture = np.array([[1.0, np.inf]], dtype=np.float32)

        with _capture_returning(capture):
            result = await self.service.get_depth_capture("/World/Camera", (2, 1))

        self.assertEqual(result.depth, [[1000.0, 0.0]])
        self.assertEqual("mm", result.unit)
        self.assertEqual(
            result.camera_intrinsics,
            self.service.get_camera_intrinsics("/World/Camera", (2, 1)),
        )
        self.assertEqual(
            result.camera_distortion,
            self.service.get_camera_distortion("/World/Camera"),
        )

    async def test_depth_can_be_asked_for_in_metres(self):
        """The unit is a request parameter and comes back with the answer, so
        the next caller who wants metres needs no new contract."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)
        capture = np.array([[1.0, np.inf]], dtype=np.float32)

        with _capture_returning(capture):
            result = await self.service.get_depth_capture("/World/Camera", (2, 1), "m")

        self.assertEqual(result.depth, [[1.0, 0.0]])
        self.assertEqual("m", result.unit)

    async def test_the_unit_does_not_touch_the_intrinsics(self):
        """fx/fy/cx/cy are pixels; they must not move with the depth unit."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)
        capture = np.array([[1.0, 2.0]], dtype=np.float32)

        with _capture_returning(capture):
            in_millimetres = await self.service.get_depth_capture(
                "/World/Camera", (2, 1), "mm"
            )
        with _capture_returning(capture):
            in_metres = await self.service.get_depth_capture(
                "/World/Camera", (2, 1), "m"
            )

        self.assertEqual(in_millimetres.camera_intrinsics, in_metres.camera_intrinsics)

    async def test_intrinsics_are_a_three_by_three_matrix(self):
        """The K matrix is what the caller multiplies pixel coordinates with,
        so both dimensions are part of the contract, not just the row count."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (640, 480))

        self.assertEqual(len(intrinsics), 3)
        for row in intrinsics:
            self.assertEqual(len(row), 3)

    async def test_intrinsics_on_a_prim_that_is_no_camera_raises(self):
        """A wrong path used to surface as a TypeError from the arithmetic,
        which said nothing about the path being wrong."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, "/World/NotACamera")

        with self.assertRaises(NoCameraAtPathError):
            self.service.get_camera_intrinsics("/World/NotACamera", (640, 480))

    async def test_pointcloud_without_labeled_objects_raises(self):
        with _capture_returning({"data": np.empty(0), "info": {}}):
            with self.assertRaises(NoLabeledObjectsError):
                await self.service.get_pointcloud("/World/Camera", (2, 2))

    async def test_pointcloud_scales_stage_units_to_millimeters(self):
        # SceneUtils reads the usd context stage, so the unit has to be set
        # there rather than on an in-memory stage.
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(
            omni.usd.get_context().get_stage(), 0.01
        )  # centimeter stage
        UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), "/World/Camera")
        capture = {
            "data": np.array([[1.0, 2.0, 3.0]]),
            "info": {
                "pointRgb": np.array([[255, 0, 0, 255]]),
                "pointNormals": np.array([[0.0, 0.0, 1.0, 0.0]]),
            },
        }
        identity = mock.AsyncMock(return_value=np.eye(4))
        with _capture_returning(capture):
            with mock.patch.object(SyntheticDataUtils, "get_camera_tfm", identity):
                pointcloud = await self.service.get_pointcloud("/World/Camera", (1, 1))
        # 1 cm = 10 mm
        self.assertEqual(pointcloud.points, [[10.0, 20.0, 30.0]])

    async def test_pointcloud_carries_the_intrinsics_of_its_camera(self):
        """The matrix belongs to the capture resolution, not the camera's own."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        capture = {
            "data": np.array([[1.0, 2.0, 3.0]]),
            "info": {
                "pointRgb": np.array([[255, 0, 0, 255]]),
                "pointNormals": np.array([[0.0, 0.0, 1.0, 0.0]]),
            },
        }
        identity = mock.AsyncMock(return_value=np.eye(4))
        with _capture_returning(capture):
            with mock.patch.object(SyntheticDataUtils, "get_camera_tfm", identity):
                pointcloud = await self.service.get_pointcloud(
                    "/World/Camera", (1280, 720)
                )

        self.assertEqual(
            pointcloud.camera_intrinsics,
            self.service.get_camera_intrinsics("/World/Camera", (1280, 720)),
        )
        self.assertEqual(pointcloud.camera_intrinsics[0][2], 640.0)
        self.assertEqual(pointcloud.camera_distortion.model, "none")

    @staticmethod
    def _a_captured_3d_box(extent, translation):
        """One annotator row for a box with the given extent and translation."""
        transform = np.eye(4, dtype=np.float32)
        transform[3, :3] = translation
        row = (1, *extent, transform, 0.0)
        return {
            "data": np.array([row], dtype=BOUNDING_BOX_3D_DTYPE),
            "info": {
                "idToLabels": {"1": {"class": "robot"}},
                "primPaths": ["/World/robot"],
            },
        }

    @staticmethod
    def _two_captured_3d_boxes(labels):
        """Two annotator rows whose ids the given label map describes."""
        transform = np.eye(4, dtype=np.float32)
        rows = [
            (1, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, transform, 0.0),
            (4, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, transform, 0.0),
        ]
        return {
            "data": np.array(rows, dtype=BOUNDING_BOX_3D_DTYPE),
            "info": {
                "idToLabels": labels,
                "primPaths": ["/World/robot", "/World/unlabelled"],
            },
        }

    async def test_a_prim_without_a_class_does_not_sink_the_capture(self):
        """A semantic entry can carry no class at all - SimReady assets ship
        them - and the annotator still reports a box for it. That one prim
        must not cost the caller every other box in view."""
        capture = self._two_captured_3d_boxes({"1": {"class": "robot"}, "4": {"": ""}})

        with _capture_returning(capture):
            boxes = await self.service.get_bounding_boxes(
                "/World/Camera", (1, 1), "3D", []
            )

        self.assertEqual([box.label for box in boxes], ["robot"])

    async def test_an_id_the_label_map_does_not_describe_is_skipped(self):
        capture = self._two_captured_3d_boxes({"1": {"class": "robot"}})

        with _capture_returning(capture):
            boxes = await self.service.get_bounding_boxes(
                "/World/Camera", (1, 1), "2D", []
            )

        self.assertEqual([box.label for box in boxes], ["robot"])

    async def test_a_3d_box_answers_in_millimetres_all_through(self):
        """The extent is a length like the translation, so it scales like one.

        Read from a UR10e whose world bounds USD puts at
        min (-1231.2, -290.7, 688.0) mm: leaving the extent in stage units
        while the translation is in millimetres puts a 1.3 m robot on the
        wire as a 1.3 mm one standing at 688 mm.
        """
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 1.0)
        capture = self._a_captured_3d_box(
            extent=(-1.231, -0.291, 0.0, 0.095, 0.095, 0.275),
            translation=(0.0, 0.0, 0.688),
        )

        with _capture_returning(capture):
            boxes = await self.service.get_bounding_boxes(
                "/World/Camera", (1, 1), "3D", ["robot"]
            )

        self.assertEqual(len(boxes), 1)
        for got, want in zip(boxes[0].bbox, (-1231.0, -291.0, 0.0, 95.0, 95.0, 275.0)):
            self.assertAlmostEqual(got, want, delta=1.0)
        self.assertAlmostEqual(boxes[0].transform[3][2], 688.0, delta=1.0)

    async def test_a_3d_box_scales_by_the_stage_unit_not_by_a_constant(self):
        """A centimetre stage scales by ten, so the factor cannot be hardcoded."""
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 0.01)
        capture = self._a_captured_3d_box(
            extent=(-1.0, -2.0, -3.0, 1.0, 2.0, 3.0), translation=(4.0, 0.0, 0.0)
        )

        with _capture_returning(capture):
            boxes = await self.service.get_bounding_boxes(
                "/World/Camera", (1, 1), "3D", ["robot"]
            )

        for got, want in zip(boxes[0].bbox, (-10.0, -20.0, -30.0, 10.0, 20.0, 30.0)):
            self.assertAlmostEqual(got, want, delta=0.01)
        self.assertAlmostEqual(boxes[0].transform[3][0], 40.0, delta=0.01)

    async def test_normals_json_replaces_non_finite_values_with_zero(self):
        """Same trap as depth: a camera looking past the scene broke the
        request, because a pixel without geometry carries NaN normals."""
        capture = np.array(
            [[[0.0, 0.0, 1.0], [np.nan, np.nan, np.nan]]], dtype=np.float32
        )
        with _capture_returning(capture):
            normals = await self.service.get_normals("/World/Camera", (2, 1))
        self.assertEqual(normals, [[[0.0, 0.0, 1.0], [0.0, 0.0, 0.0]]])

    async def test_normal_vectors_drop_the_fourth_component(self):
        capture = np.array(
            [[[0.0, 0.0, 1.0, 0.0], [np.nan, np.nan, np.nan, np.nan]]],
            dtype=np.float32,
        )
        with _capture_returning(capture):
            normals = await self.service.get_normal_vectors("/World/Camera", (2, 1))
        np.testing.assert_array_equal(normals, [[[0.0, 0.0, 1.0], [0.0, 0.0, 0.0]]])

    async def test_the_json_normals_keep_the_fourth_component(self):
        capture = np.array([[[0.0, 1.0, 0.0, 0.0]]], dtype=np.float32)
        with _capture_returning(capture):
            normals = await self.service.get_normals("/World/Camera", (1, 1))
        self.assertEqual(normals, [[[0.0, 1.0, 0.0, 0.0]]])

    async def test_distance_values_match_the_json_depth(self):
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 0.01)
        capture = np.array([[1.0, np.inf]], dtype=np.float32)
        with _capture_returning(capture):
            values = await self.service.get_distance_values(
                "/World/Camera", (2, 1), "m"
            )
            depth = await self.service.get_distance("/World/Camera", (2, 1), "m")
        self.assertEqual(values.tolist(), depth)
        self.assertEqual(depth, [[0.01, 0.0]])

    async def test_pointcloud_json_replaces_non_finite_values_with_zero(self):
        """Only the non-finite component is zeroed, and no numpy warning fires.

        Sanitizing before the camera transform matters: a matmul turns one inf
        into NaN across the whole row (inf * 0 is NaN), which both loses the
        neighbouring components and prints a RuntimeWarning per capture.
        """
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 1.0)
        UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), "/World/Camera")
        capture = {
            "data": np.array([[1.0, np.inf, 3.0], [1.0, 2.0, 3.0]]),
            "info": {
                "pointRgb": np.array([[255, 0, 0, 255], [0, 255, 0, 255]]),
                "pointNormals": np.array(
                    [[np.nan, 0.0, 1.0, 0.0], [0.0, 0.0, 1.0, 0.0]]
                ),
            },
        }
        identity = mock.AsyncMock(return_value=np.eye(4))
        with _capture_returning(capture):
            with mock.patch.object(SyntheticDataUtils, "get_camera_tfm", identity):
                pointcloud = await self.service.get_pointcloud("/World/Camera", (2, 1))

        self.assertEqual(
            pointcloud.points, [[1000.0, 0.0, 3000.0], [1000.0, 2000.0, 3000.0]]
        )
        self.assertEqual(pointcloud.normals, [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]])


def _replicator_with_annotator(annotator, render_product, status="STARTED"):
    replicator = mock.Mock()
    replicator.create.render_product.return_value = render_product
    replicator.AnnotatorRegistry.get_annotator.return_value = annotator
    replicator.orchestrator.get_status.return_value = getattr(
        replicator.orchestrator.Status, status
    )
    return replicator


# cam_top of omniverse://nucleus.wb.wandelbots.io/Projects/embodied-ai/scenes/novaclaw/Collected_scene/scene.usd
TOP_CAMERA_LENS = {
    "imageSize": Gf.Vec2i(640, 480),
    "fx": 600.4098510742188,
    "fy": 600.4417114257812,
    "cx": 320.054931640625,
    "cy": 235.6875,
    "k1": 0.1345842182636261,
    "k2": -0.37378376722335815,
    "k3": 0.23276548087596893,
    "p1": 0.0003616782487370074,
    "p2": 0.0016948443371802568,
}

LENS_SCHEMAS = {
    "opencvPinhole": "OmniLensDistortionOpenCvPinholeAPI",
    "opencvFisheye": "OmniLensDistortionOpenCvFisheyeAPI",
    "ftheta": "OmniLensDistortionFthetaAPI",
}


class TestLensModelIntrinsics(omni.kit.test.AsyncTestCase):
    """A camera with an OpenCV lens model is rendered through that model.

    K then has to come from the model's fx, fy, cx, cy, scaled from its own
    imageSize to the capture, and the coefficients ride along so a caller can
    project points the way the renderer does.
    """

    def setUp(self):
        self.service = CameraCaptureService()

    async def _lens_camera(self, model: str, values: dict) -> UsdGeom.Camera:
        schema = LENS_SCHEMAS[model]
        if not Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(schema):
            self.skipTest(f"{schema} is not registered in this Isaac Sim")
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        prim = camera.GetPrim()
        prim.AddAppliedSchema(schema)
        prim.GetAttribute("omni:lensdistortion:model").Set(model)
        for name, value in values.items():
            prim.GetAttribute(f"omni:lensdistortion:{model}:{name}").Set(value)
        return camera

    async def test_k_is_the_lens_models_at_its_own_size(self):
        await self._lens_camera("opencvPinhole", TOP_CAMERA_LENS)

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (640, 480))

        self.assertAlmostEqual(intrinsics[0][0], 600.4098510742188, places=4)
        self.assertAlmostEqual(intrinsics[1][1], 600.4417114257812, places=4)
        self.assertAlmostEqual(intrinsics[0][2], 320.054931640625, places=4)
        self.assertAlmostEqual(intrinsics[1][2], 235.6875, places=4)
        self.assertEqual(intrinsics[2], [0.0, 0.0, 1.0])

    async def test_a_wider_capture_loses_rows_equally_at_top_and_bottom(self):
        """The renderer scales the lens by the capture width, not the height."""
        await self._lens_camera("opencvPinhole", TOP_CAMERA_LENS)

        small = self.service.get_camera_intrinsics("/World/Camera", (640, 360))
        large = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))

        self.assertAlmostEqual(small[0][0], 600.4098510742188, places=4)
        self.assertAlmostEqual(small[0][2], 320.054931640625, places=4)
        self.assertAlmostEqual(small[1][2], 235.6875 - 60.0, places=4)
        for row in range(2):
            for column in range(3):
                self.assertAlmostEqual(
                    large[row][column], 2.0 * small[row][column], places=4
                )

    async def test_the_aperture_does_not_reach_k(self):
        camera = await self._lens_camera("opencvPinhole", TOP_CAMERA_LENS)
        before = self.service.get_camera_intrinsics("/World/Camera", (640, 360))

        camera.GetFocalLengthAttr().Set(50.0)
        camera.GetHorizontalApertureOffsetAttr().Set(0.4)
        after = self.service.get_camera_intrinsics("/World/Camera", (640, 360))

        for row in range(3):
            for column in range(3):
                self.assertAlmostEqual(before[row][column], after[row][column])

    async def test_pinhole_coefficients_come_in_opencv_order(self):
        """cv2.projectPoints takes k1, k2, p1, p2, k3, k4, k5, k6, s1..s4."""
        await self._lens_camera("opencvPinhole", TOP_CAMERA_LENS)

        distortion = self.service.get_camera_distortion("/World/Camera")

        self.assertEqual(distortion.model, "opencvPinhole")
        expected = [
            TOP_CAMERA_LENS["k1"],
            TOP_CAMERA_LENS["k2"],
            TOP_CAMERA_LENS["p1"],
            TOP_CAMERA_LENS["p2"],
            TOP_CAMERA_LENS["k3"],
        ] + [0.0] * 7
        self.assertEqual(len(distortion.coefficients), len(expected))
        for actual, wanted in zip(distortion.coefficients, expected):
            self.assertAlmostEqual(actual, wanted, places=6)

    async def test_a_fisheye_lens_gives_its_k_and_four_coefficients(self):
        await self._lens_camera(
            "opencvFisheye",
            {
                "imageSize": Gf.Vec2i(1280, 960),
                "fx": 500.0,
                "fy": 501.0,
                "cx": 650.0,
                "cy": 470.0,
                "k1": 0.1,
                "k2": -0.02,
                "k3": 0.003,
                "k4": -0.0004,
            },
        )

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (640, 360))
        distortion = self.service.get_camera_distortion("/World/Camera")

        self.assertAlmostEqual(intrinsics[0][0], 250.0, places=4)
        self.assertAlmostEqual(intrinsics[1][1], 250.5, places=4)
        self.assertAlmostEqual(intrinsics[0][2], 325.0, places=4)
        self.assertAlmostEqual(intrinsics[1][2], 180.0 - 5.0, places=4)
        self.assertEqual(distortion.model, "opencvFisheye")
        for actual, wanted in zip(
            distortion.coefficients, [0.1, -0.02, 0.003, -0.0004], strict=True
        ):
            self.assertAlmostEqual(actual, wanted, places=6)

    async def test_a_model_without_a_pinhole_k_is_named_and_k_uses_the_aperture(self):
        await self._lens_camera("ftheta", {})

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))
        distortion = self.service.get_camera_distortion("/World/Camera")

        self.assertEqual(distortion.model, "ftheta")
        self.assertEqual(distortion.coefficients, [])
        self.assertAlmostEqual(intrinsics[0][0], 1280 * 24.0 / 20.955, places=3)
        self.assertAlmostEqual(intrinsics[0][2], 640.0)

    async def test_a_camera_without_a_lens_schema_has_no_distortion(self):
        await omni.usd.get_context().new_stage_async()
        UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), "/World/Camera")

        distortion = self.service.get_camera_distortion("/World/Camera")

        self.assertEqual(distortion.model, "none")
        self.assertEqual(distortion.coefficients, [])

    async def test_a_removed_lens_schema_no_longer_counts(self):
        """Its authored attributes stay behind after RemoveAPI."""
        camera = await self._lens_camera("opencvPinhole", TOP_CAMERA_LENS)
        camera.GetPrim().RemoveAppliedSchema(LENS_SCHEMAS["opencvPinhole"])

        intrinsics = self.service.get_camera_intrinsics("/World/Camera", (1280, 720))
        distortion = self.service.get_camera_distortion("/World/Camera")

        self.assertTrue(
            camera.GetPrim().GetAttribute("omni:lensdistortion:model").IsAuthored()
        )
        self.assertEqual(distortion.model, "none")
        self.assertAlmostEqual(intrinsics[0][0], 1280 * 24.0 / 20.955, places=3)

    async def test_distortion_on_a_prim_that_is_no_camera_raises(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, "/World/NotACamera")

        with self.assertRaises(NoCameraAtPathError):
            self.service.get_camera_distortion("/World/NotACamera")


class _Gate:
    """Stands in for replicator's DispatchSync node and its enabled input."""

    def __init__(self, enabled=True):
        self.enabled = enabled
        self.attribute = mock.Mock()
        self.attribute.get.side_effect = lambda: self.enabled
        self.attribute.set.side_effect = self._set
        self.node = mock.Mock()
        self.node.get_attribute.return_value = self.attribute

    def _set(self, value):
        self.enabled = value

    def patch(self):
        graph = mock.Mock()
        graph.get_node_by_path.return_value = self.node
        return mock.patch.object(capture_service_module, "og", graph)


class TestCameraCaptureRetry(omni.kit.test.AsyncTestCase):
    async def test_capture_retries_until_annotator_has_data(self):
        annotator = mock.Mock()
        annotator.get_data.side_effect = [np.empty(0), np.ones((2, 2))]
        render_product = mock.Mock()
        replicator = _replicator_with_annotator(annotator, render_product)

        with mock.patch.object(capture_service_module, "rep", replicator):
            data = await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "distance_to_camera", (2, 2)
            )

        self.assertEqual(data.shape, (2, 2))
        self.assertEqual(annotator.get_data.call_count, 2)
        annotator.detach.assert_called_once_with(render_product)
        render_product.destroy.assert_called_once()

    async def test_capture_leaves_the_replicator_orchestrator_alone(self):
        annotator = mock.Mock()
        annotator.get_data.return_value = np.ones((2, 2))
        replicator = _replicator_with_annotator(annotator, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "distance_to_camera", (2, 2)
            )

        replicator.orchestrator.step_async.assert_not_called()
        replicator.orchestrator.step.assert_not_called()

    async def test_capture_without_data_raises_and_cleans_up(self):
        annotator = mock.Mock()
        annotator.get_data.return_value = np.empty(0)
        render_product = mock.Mock()
        replicator = _replicator_with_annotator(annotator, render_product)

        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 0.01
            ):
                with self.assertRaises(RuntimeError):
                    await CameraCaptureService()._capture_synthetic_data(
                        "/World/Camera", "distance_to_camera", (2, 2)
                    )

        self.assertGreaterEqual(annotator.get_data.call_count, 1)
        annotator.detach.assert_called_once_with(render_product)
        render_product.destroy.assert_called_once()


def _annotators_by_type(**data_by_type):
    """One mock annotator per capture type, answering the given data in turn."""
    annotators = {}
    for capture_type, answers in data_by_type.items():
        annotator = mock.Mock()
        annotator.get_data.side_effect = answers
        annotators[capture_type] = annotator
    return annotators


class TestCaptureOutputs(omni.kit.test.AsyncTestCase):
    """Several outputs of one camera from one render product."""

    def _replicator(self, annotators, render_product):
        replicator = _replicator_with_annotator(None, render_product)
        replicator.AnnotatorRegistry.get_annotator.side_effect = annotators.__getitem__
        return replicator

    async def test_one_render_product_serves_every_output(self):
        render_product = mock.Mock()
        annotators = _annotators_by_type(
            LdrColor=[np.zeros((1, 1, 4), dtype=np.uint8)],
            distance_to_camera=[np.ones((1, 1))],
        )
        replicator = self._replicator(annotators, render_product)

        with mock.patch.object(capture_service_module, "rep", replicator):
            await CameraCaptureService().get_outputs(
                "/World/Camera", (1, 1), ["color", "depth"]
            )

        replicator.create.render_product.assert_called_once()
        for annotator in annotators.values():
            annotator.attach.assert_called_once_with(render_product)
            annotator.detach.assert_called_once_with(render_product)
        render_product.destroy.assert_called_once()

    async def test_the_outputs_are_read_in_the_same_update(self):
        """Depth has data one update later; color must come from that update too."""
        annotators = _annotators_by_type(
            LdrColor=[
                np.full((1, 1, 4), 10, dtype=np.uint8),
                np.full((1, 1, 4), 20, dtype=np.uint8),
            ],
            distance_to_camera=[np.empty(0), np.ones((1, 1))],
        )
        replicator = self._replicator(annotators, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            outputs = await CameraCaptureService().get_outputs(
                "/World/Camera", (1, 1), ["color", "depth"]
            )

        self.assertEqual(outputs["color"].tolist(), [[[20, 20, 20]]])

    async def test_an_output_that_never_answers_is_named(self):
        annotators = _annotators_by_type(
            LdrColor=lambda: np.zeros((1, 1, 4), dtype=np.uint8),
            normals=lambda: np.empty(0),
        )
        replicator = self._replicator(annotators, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 0.01
            ):
                with self.assertRaisesRegex(RuntimeError, "normals"):
                    await CameraCaptureService().get_outputs(
                        "/World/Camera", (1, 1), ["color", "normals"]
                    )

    async def test_each_output_has_the_shape_of_its_binary_capture(self):
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 1.0)
        annotators = _annotators_by_type(
            LdrColor=[np.array([[[1, 2, 3, 255]]], dtype=np.uint8)],
            distance_to_camera=[np.array([[2.0]], dtype=np.float32)],
            normals=[np.array([[[0.0, 0.0, 1.0, 0.0]]], dtype=np.float32)],
        )
        replicator = self._replicator(annotators, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            outputs = await CameraCaptureService().get_outputs(
                "/World/Camera", (1, 1), ["color", "depth", "normals"], "m"
            )

        self.assertEqual(outputs["color"].tolist(), [[[1, 2, 3]]])
        self.assertEqual(outputs["color"].dtype, np.uint8)
        self.assertEqual(outputs["depth"].tolist(), [[2.0]])
        self.assertEqual(outputs["normals"].tolist(), [[[0.0, 0.0, 1.0]]])

    async def test_a_color_frame_that_is_no_uint8_is_refused(self):
        annotators = _annotators_by_type(
            LdrColor=[np.full((1, 1, 4), 0.5, dtype=np.float32)]
        )
        replicator = self._replicator(annotators, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            with self.assertRaisesRegex(RuntimeError, "float32"):
                await CameraCaptureService().get_outputs(
                    "/World/Camera", (1, 1), ["color"]
                )

    async def test_an_output_asked_for_twice_is_captured_once(self):
        annotators = _annotators_by_type(distance_to_camera=[np.ones((1, 1))])
        replicator = self._replicator(annotators, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            outputs = await CameraCaptureService().get_outputs(
                "/World/Camera", (1, 1), ["depth", "depth"]
            )

        self.assertEqual(list(outputs), ["depth"])
        replicator.AnnotatorRegistry.get_annotator.assert_called_once_with(
            "distance_to_camera"
        )


class TestCameraFrames(omni.kit.test.AsyncTestCase):
    """A camera at the origin with the identity transform, so it looks down
    world -Z with +Y up, the USD camera convention."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Camera.Define(self.stage, "/World/Camera")
        self.service = CameraCaptureService()

    def _rotation(self, camera_axes):
        pose = PrimUtils.get_prim_pose(
            "/World/Camera", coordinate_system="world", camera_axes=camera_axes
        )
        return pose_to_matrix(pose.pose)[:3, :3]

    async def test_usd_axes_are_the_prims_own_transform(self):
        np.testing.assert_allclose(self._rotation("usd"), np.eye(3), atol=1e-5)

    async def test_opencv_axes_look_along_plus_z_with_y_down(self):
        rotation = self._rotation("opencv")
        np.testing.assert_allclose(rotation[:, 2], [0.0, 0.0, -1.0], atol=1e-5)
        np.testing.assert_allclose(rotation[:, 1], [0.0, -1.0, 0.0], atol=1e-5)

    async def test_isaac_axes_look_along_plus_x_with_z_up(self):
        rotation = self._rotation("isaac")
        np.testing.assert_allclose(rotation[:, 0], [0.0, 0.0, -1.0], atol=1e-5)
        np.testing.assert_allclose(rotation[:, 2], [0.0, 1.0, 0.0], atol=1e-5)

    async def test_the_default_stays_isaacs(self):
        default = PrimUtils.get_prim_pose("/World/Camera", coordinate_system="world")
        isaac = PrimUtils.get_prim_pose(
            "/World/Camera", coordinate_system="world", camera_axes="isaac"
        )
        np.testing.assert_allclose(default.pose, isaac.pose, atol=1e-6)

    async def _normal_towards_the_camera(self, frame):
        """A surface facing the camera has the world normal +Z."""
        capture = np.array([[[0.0, 0.0, 1.0, 0.0]]], dtype=np.float32)
        with _capture_returning(capture):
            return await self.service.get_normal_vectors("/World/Camera", (1, 1), frame)

    async def test_world_normals_are_left_as_rendered(self):
        normals = await self._normal_towards_the_camera("world")
        np.testing.assert_allclose(normals, [[[0.0, 0.0, 1.0]]], atol=1e-5)

    async def test_a_normal_facing_the_camera_points_back_along_opencv_z(self):
        normals = await self._normal_towards_the_camera("opencv")
        np.testing.assert_allclose(normals, [[[0.0, 0.0, -1.0]]], atol=1e-5)

    async def test_a_normal_facing_the_camera_points_back_along_isaac_x(self):
        normals = await self._normal_towards_the_camera("isaac")
        np.testing.assert_allclose(normals, [[[-1.0, 0.0, 0.0]]], atol=1e-5)

    async def test_the_json_normals_turn_too_and_keep_the_fourth_component(self):
        capture = np.array([[[0.0, 0.0, 1.0, 0.5]]], dtype=np.float32)
        with _capture_returning(capture):
            normals = await self.service.get_normals("/World/Camera", (1, 1), "opencv")
        np.testing.assert_allclose(normals, [[[0.0, 0.0, -1.0, 0.5]]], atol=1e-5)


class TestRenderGate(omni.kit.test.AsyncTestCase):
    """Replicator drops every frame it did not schedule, and on a stopped
    timeline it schedules none, so a capture there never got data."""

    async def test_a_capture_on_a_stopped_timeline_gets_frames_through(self):
        gate = _Gate()
        enabled_while_waiting = []

        def data_once_the_gate_is_open():
            enabled_while_waiting.append(gate.enabled)
            return np.ones((2, 2))

        annotator = mock.Mock()
        annotator.get_data.side_effect = data_once_the_gate_is_open
        replicator = _replicator_with_annotator(
            annotator, mock.Mock(), status="STOPPED"
        )

        with mock.patch.object(capture_service_module, "rep", replicator), gate.patch():
            await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "LdrColor", (2, 2)
            )

        self.assertEqual(enabled_while_waiting, [False])
        self.assertTrue(gate.enabled)

    async def test_a_capture_while_replicator_captures_leaves_the_gate_alone(self):
        gate = _Gate()
        replicator = _replicator_with_annotator(
            mock.Mock(), mock.Mock(), status="STARTED"
        )

        with mock.patch.object(capture_service_module, "rep", replicator), gate.patch():
            with open_render_gate_while_idle():
                self.assertTrue(gate.enabled)

        gate.attribute.set.assert_not_called()

    async def test_a_paused_timeline_gets_frames_through_too(self):
        """Paused, the orchestrator schedules no frames either."""
        gate = _Gate()
        replicator = _replicator_with_annotator(
            mock.Mock(), mock.Mock(), status="PAUSED"
        )

        with mock.patch.object(capture_service_module, "rep", replicator), gate.patch():
            with open_render_gate_while_idle():
                self.assertFalse(gate.enabled)

        self.assertTrue(gate.enabled)

    async def test_a_starting_orchestrator_keeps_its_gate(self):
        gate = _Gate()
        replicator = _replicator_with_annotator(
            mock.Mock(), mock.Mock(), status="STARTING"
        )

        with mock.patch.object(capture_service_module, "rep", replicator), gate.patch():
            with open_render_gate_while_idle():
                self.assertTrue(gate.enabled)

        gate.attribute.set.assert_not_called()

    async def test_a_gate_that_was_already_open_stays_open(self):
        gate = _Gate(enabled=False)
        replicator = _replicator_with_annotator(
            mock.Mock(), mock.Mock(), status="STOPPED"
        )

        with mock.patch.object(capture_service_module, "rep", replicator), gate.patch():
            with open_render_gate_while_idle():
                pass

        self.assertFalse(gate.enabled)
        gate.attribute.set.assert_not_called()

    async def test_the_gate_closes_when_the_capture_fails(self):
        gate = _Gate()
        replicator = _replicator_with_annotator(
            mock.Mock(), mock.Mock(), status="STOPPED"
        )

        with mock.patch.object(capture_service_module, "rep", replicator), gate.patch():
            with self.assertRaises(ValueError):
                with open_render_gate_while_idle():
                    raise ValueError

        self.assertTrue(gate.enabled)


def _bounding_boxes(count):
    """A bounding-box capture carrying `count` rows, in the annotator's shape."""
    return {
        "data": np.zeros(count, dtype=[("semanticId", "<u4")]),
        "info": {"idToLabels": {}, "primPaths": []},
    }


class _SuspendingApp:
    """An app whose frame update really yields, so captures can interleave."""

    async def next_update_async(self):
        await asyncio.sleep(0)


class TestOverlappingCaptures(omni.kit.test.AsyncTestCase):
    """Two captures at once broke every later capture of the session."""

    def _patch_app(self):
        return mock.patch.object(
            capture_service_module.omni.kit.app,
            "get_app",
            return_value=_SuspendingApp(),
        )

    async def test_the_second_capture_attaches_after_the_first_detached(self):
        attached = []
        overlaps = []

        def attach(render_product):
            overlaps.append(bool(attached))
            attached.append(render_product)

        def data_after_a_few_frames():
            return np.ones((2, 2)) if annotator.get_data.call_count % 3 == 0 else None

        annotator = mock.Mock()
        annotator.attach.side_effect = attach
        annotator.detach.side_effect = attached.remove
        annotator.get_data.side_effect = data_after_a_few_frames
        replicator = _replicator_with_annotator(annotator, mock.Mock())
        service = CameraCaptureService()

        with mock.patch.object(capture_service_module, "rep", replicator):
            with self._patch_app():
                await asyncio.gather(
                    service._capture_synthetic_data("/World/A", "LdrColor", (2, 2)),
                    service._capture_synthetic_data("/World/B", "LdrColor", (2, 2)),
                )

        self.assertEqual(overlaps, [False, False])

    async def test_waiting_for_a_running_capture_counts_against_the_timeout(self):
        """The proxy gives up after 15 s, queued or not."""
        annotator = mock.Mock()
        annotator.get_data.return_value = None
        replicator = _replicator_with_annotator(annotator, mock.Mock())
        service = CameraCaptureService()

        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 1.0
            ):
                with self._patch_app():
                    started = asyncio.get_running_loop().time()
                    results = await asyncio.gather(
                        service._capture_synthetic_data("/World/A", "LdrColor"),
                        service._capture_synthetic_data("/World/B", "LdrColor"),
                        return_exceptions=True,
                    )
                    elapsed = asyncio.get_running_loop().time() - started

        self.assertTrue(all(isinstance(r, RuntimeError) for r in results))
        # One after the other, each with its own timeout, would take 2 s.
        self.assertLess(elapsed, 1.8)

    async def test_the_label_filter_belongs_to_the_capture_that_set_it(self):
        filters_while_capturing = []
        current_filter = []

        def capture_data():
            filters_while_capturing.append(current_filter[-1])
            return {"data": np.zeros(1), "info": {}}

        synthetic_data = mock.Mock()
        synthetic_data.set_instance_mapping_semantic_filter.side_effect = (
            current_filter.append
        )
        annotator = mock.Mock()
        annotator.get_data.side_effect = capture_data
        replicator = _replicator_with_annotator(annotator, mock.Mock())
        service = CameraCaptureService()

        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module.SyntheticData, "Get", return_value=synthetic_data
            ):
                with self._patch_app():
                    await asyncio.gather(
                        service._capture_synthetic_data(
                            "/World/A",
                            "bounding_box_2d_tight",
                            semantic_labels=["robot"],
                        ),
                        service._capture_synthetic_data(
                            "/World/A",
                            "bounding_box_2d_tight",
                            semantic_labels=["pallet"],
                        ),
                    )

        self.assertEqual(
            filters_while_capturing,
            [
                SyntheticDataUtils.get_semantic_predicate(["robot"]),
                SyntheticDataUtils.get_semantic_predicate(["pallet"]),
            ],
        )


class TestCaptureWaitsForRows(omni.kit.test.AsyncTestCase):
    """A fresh render product answers with the keys before it has the rows.

    Its bounding-box annotator reports {"data": <empty>, "info": ...} for the
    first few updates and only then the objects that are in frame, so the keys
    alone do not say the capture is done.
    """

    async def test_an_empty_result_is_not_taken_for_the_answer(self):
        annotator = mock.Mock()
        annotator.get_data.side_effect = [
            _bounding_boxes(0),
            _bounding_boxes(0),
            _bounding_boxes(0),
            _bounding_boxes(21),
        ]
        replicator = _replicator_with_annotator(annotator, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            data = await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "bounding_box_2d_tight", (2, 2)
            )

        self.assertEqual(len(data["data"]), 21)
        self.assertEqual(annotator.get_data.call_count, 4)

    async def test_a_camera_seeing_no_labels_answers_with_no_boxes(self):
        annotator = mock.Mock()
        annotator.get_data.return_value = _bounding_boxes(0)
        render_product = mock.Mock()
        replicator = _replicator_with_annotator(annotator, render_product)

        with mock.patch.object(capture_service_module, "rep", replicator):
            data = await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "bounding_box_3d", (2, 2)
            )

        self.assertEqual(len(data["data"]), 0)
        self.assertEqual(
            annotator.get_data.call_count,
            capture_service_module.EMPTY_RESULT_SETTLE_FRAMES,
        )
        annotator.detach.assert_called_once_with(render_product)
        render_product.destroy.assert_called_once()

    async def test_a_first_empty_answer_after_a_queue_wait_is_not_reported(self):
        """The time spent waiting for a running capture leaves less to settle."""
        late = mock.Mock()
        late.get_data.return_value = _bounding_boxes(0)
        slow = mock.Mock()
        slow.get_data.return_value = None
        replicator = _replicator_with_annotator(slow, mock.Mock())
        replicator.AnnotatorRegistry.get_annotator.side_effect = [slow, late]
        service = CameraCaptureService()

        async def a_slow_frame():
            await asyncio.sleep(0.05)

        app = mock.Mock()
        app.next_update_async.side_effect = a_slow_frame
        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 0.3
            ):
                with mock.patch.object(
                    capture_service_module.omni.kit.app, "get_app", return_value=app
                ):
                    first = asyncio.ensure_future(
                        service._capture_synthetic_data("/World/A", "LdrColor", (2, 2))
                    )
                    await asyncio.sleep(0.2)
                    second = service._capture_synthetic_data(
                        "/World/B", "bounding_box_2d_tight", (2, 2)
                    )
                    results = await asyncio.gather(
                        first, second, return_exceptions=True
                    )

        self.assertIsInstance(results[0], RuntimeError)
        self.assertIsInstance(results[1], RuntimeError)
        self.assertGreater(late.get_data.call_count, 0)

    async def test_a_picture_is_still_answered_on_its_first_frame(self):
        annotator = mock.Mock()
        annotator.get_data.return_value = np.ones((2, 2))
        replicator = _replicator_with_annotator(annotator, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            data = await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "LdrColor", (2, 2)
            )

        self.assertEqual(data.shape, (2, 2))
        self.assertEqual(annotator.get_data.call_count, 1)


class TestDepthColourRamp(omni.kit.test.AsyncTestCase):
    """The PNG ramp fits the frame unless a range was asked for.

    near/far are stage units, so the old fixed 1e-5/100.0 rendered a
    millimetre stage almost entirely saturated and a metre stage almost
    entirely black.
    """

    def setUp(self):
        self.service = CameraCaptureService()

    async def test_an_unset_range_is_taken_from_the_frame(self):
        distance = np.array([[100.0, 200.0], [300.0, 400.0]])
        near, far = self.service._colour_ramp(distance, None, None)
        self.assertEqual((near, far), (100.0, 400.0))

    async def test_an_explicit_range_is_kept(self):
        distance = np.array([[100.0, 200.0]])
        self.assertEqual(
            self.service._colour_ramp(distance, 0.0, 1000.0), (0.0, 1000.0)
        )

    async def test_non_finite_pixels_do_not_stretch_the_ramp(self):
        distance = np.array([[100.0, np.inf], [np.nan, 400.0]])
        near, far = self.service._colour_ramp(distance, None, None)
        self.assertEqual((near, far), (100.0, 400.0))

    async def test_a_single_depth_frame_does_not_divide_by_zero(self):
        near, far = self.service._colour_ramp(np.array([[5.0, 5.0]]), None, None)
        self.assertGreater(far, near)

    async def test_an_all_non_finite_frame_still_yields_a_usable_ramp(self):
        near, far = self.service._colour_ramp(np.array([[np.inf, np.inf]]), None, None)
        self.assertGreater(far, near)


class TestColorize3DBoundingBoxes(omni.kit.test.AsyncTestCase):
    """Drawing the 3D wireframes onto a captured frame.

    The projection arithmetic is covered without Kit in
    test_project_box_corners; what needs a stage is the camera lookup and the
    USD matrices it feeds, which no other test exercises.
    """

    RESOLUTION = (200, 100)

    async def a_camera_looking_down_minus_z(self, path="/World/Camera"):
        from PIL import Image

        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        camera = UsdGeom.Camera.Define(stage, path)
        camera.GetFocalLengthAttr().Set(24.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(11.787)
        return Image.new("RGB", self.RESOLUTION, (0, 0, 0))

    def a_box_in_front(self, distance_mm=5000.0):
        from wandelbots.omni.periphery.camera_configuration import BoundingBox3D

        transform = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, -distance_mm, 1.0],
        ]
        return BoundingBox3D(
            label="box",
            bbox=(-500.0, -500.0, -500.0, 500.0, 500.0, 500.0),
            prim_path="/World/box",
            semantic_id="0",
            transform=transform,
        )

    async def test_the_wireframe_reaches_the_frame(self):
        image = await self.a_camera_looking_down_minus_z()

        drawn = SyntheticDataUtils.colorize_3d_bounding_boxes(
            "/World/Camera", self.RESOLUTION, image, [self.a_box_in_front()]
        )

        self.assertIsNotNone(drawn.getbbox())

    async def test_a_path_without_a_camera_says_so(self):
        image = await self.a_camera_looking_down_minus_z()

        with self.assertRaises(NoCameraAtPathError):
            SyntheticDataUtils.colorize_3d_bounding_boxes(
                "/World/not_a_camera", self.RESOLUTION, image, [self.a_box_in_front()]
            )

    async def test_a_box_behind_the_camera_leaves_the_frame_untouched(self):
        image = await self.a_camera_looking_down_minus_z()
        behind = self.a_box_in_front(distance_mm=-5000.0)

        drawn = SyntheticDataUtils.colorize_3d_bounding_boxes(
            "/World/Camera", self.RESOLUTION, image, [behind]
        )

        self.assertIsNone(drawn.getbbox())


class TestAsyncRenderingDuringCapture(omni.kit.test.AsyncTestCase):
    """With async rendering on, RTX keeps the GPU memory of every destroyed
    render product, so a capture renders synchronously while its own lives."""

    def setUp(self):
        self.settings = carb.settings.get_settings()
        self.async_rendering = self.settings.get(ASYNC_RENDERING_SETTING)

    def tearDown(self):
        omni.timeline.get_timeline_interface().stop()
        self.settings.set(ASYNC_RENDERING_SETTING, bool(self.async_rendering))

    def _async_rendering(self):
        return bool(self.settings.get(ASYNC_RENDERING_SETTING))

    def _capture_recording_async_rendering(self, data):
        seen = {}
        annotator = mock.Mock()

        def answer():
            seen["while waiting"] = self._async_rendering()
            return data

        annotator.get_data.side_effect = answer
        render_product = mock.Mock()
        render_product.destroy.side_effect = lambda: seen.update(
            {"at destroy": self._async_rendering()}
        )
        replicator = _replicator_with_annotator(annotator, render_product)
        replicator.create.render_product.side_effect = lambda *args, **kwargs: (
            seen.update({"at create": self._async_rendering()}) or render_product
        )
        return seen, replicator

    async def test_async_rendering_is_off_from_create_to_destroy(self):
        self.settings.set(ASYNC_RENDERING_SETTING, True)
        seen, replicator = self._capture_recording_async_rendering(np.ones((2, 2)))

        with mock.patch.object(capture_service_module, "rep", replicator):
            await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "distance_to_camera", (2, 2)
            )

        self.assertEqual(
            seen, {"at create": False, "while waiting": False, "at destroy": False}
        )
        self.assertTrue(self._async_rendering())

    async def test_a_capture_that_times_out_turns_async_rendering_back_on(self):
        self.settings.set(ASYNC_RENDERING_SETTING, True)
        _, replicator = self._capture_recording_async_rendering(np.empty(0))

        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 0.01
            ):
                with self.assertRaises(RuntimeError):
                    await CameraCaptureService()._capture_synthetic_data(
                        "/World/Camera", "distance_to_camera", (2, 2)
                    )

        self.assertTrue(self._async_rendering())

    async def test_async_rendering_that_was_off_stays_off(self):
        self.settings.set(ASYNC_RENDERING_SETTING, False)
        seen, replicator = self._capture_recording_async_rendering(np.ones((2, 2)))

        with mock.patch.object(capture_service_module, "rep", replicator):
            await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "distance_to_camera", (2, 2)
            )

        self.assertFalse(seen["while waiting"])
        self.assertFalse(self._async_rendering())

    async def test_a_timeline_started_during_the_capture_keeps_rendering_synchronously(
        self,
    ):
        self.settings.set(ASYNC_RENDERING_SETTING, True)
        timeline = omni.timeline.get_timeline_interface()
        annotator = mock.Mock()

        def play_then_answer():
            # The timeline starts playing with the next app update.
            if not timeline.is_playing():
                timeline.play()
                return np.empty(0)
            return np.ones((2, 2))

        annotator.get_data.side_effect = play_then_answer
        replicator = _replicator_with_annotator(annotator, mock.Mock())

        with mock.patch.object(capture_service_module, "rep", replicator):
            await CameraCaptureService()._capture_synthetic_data(
                "/World/Camera", "distance_to_camera", (2, 2)
            )

        self.assertTrue(timeline.is_playing())
        self.assertFalse(self._async_rendering())
