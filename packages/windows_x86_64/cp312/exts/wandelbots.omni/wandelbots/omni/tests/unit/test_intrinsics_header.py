"""The intrinsics and lens distortion that ride along with every camera capture.

A capture may answer with PNG or JPEG bytes, and `capture_color_image` has no
json form at all, so the matrix cannot live in a response model. It travels in
a header instead, which every capture can carry whatever its content type.
"""

import json

import omni.kit.test

from wandelbots.omni.periphery.camera_configuration import (
    CAMERA_DISTORTION_HEADER,
    CAMERA_INTRINSICS_HEADER,
    LensDistortion,
    distortion_header_value,
    intrinsics_header_value,
)

K = [[1108.5, 0.0, 640.0], [0.0, 1108.5, 360.0], [0.0, 0.0, 1.0]]
DISTORTION = LensDistortion(
    model="opencvPinhole",
    coefficients=[0.13, -0.37, 0.0004, 0.0017, 0.23, 0, 0, 0, 0, 0, 0, 0],
)


class TestIntrinsicsHeader(omni.kit.test.AsyncTestCase):
    async def test_the_value_parses_back_to_the_matrix(self):
        self.assertEqual(json.loads(intrinsics_header_value(K)), K)

    async def test_the_value_is_a_single_line(self):
        """A header carrying a newline truncates the response or is rejected."""
        value = intrinsics_header_value(K)
        self.assertNotIn("\n", value)
        self.assertNotIn("\r", value)

    async def test_the_value_carries_no_padding(self):
        """Headers are not a place to spend bytes on whitespace."""
        self.assertNotIn(" ", intrinsics_header_value(K))

    async def test_the_header_name_is_the_shared_constant(self):
        self.assertEqual(CAMERA_INTRINSICS_HEADER, "X-Camera-Intrinsics")


class TestDistortionHeader(omni.kit.test.AsyncTestCase):
    async def test_the_value_parses_back_to_the_distortion(self):
        value = distortion_header_value(DISTORTION)

        self.assertEqual(LensDistortion.model_validate_json(value), DISTORTION)
        self.assertEqual(json.loads(value)["model"], "opencvPinhole")

    async def test_the_value_is_a_single_line_without_padding(self):
        value = distortion_header_value(DISTORTION)

        self.assertNotIn("\n", value)
        self.assertNotIn("\r", value)
        self.assertNotIn(" ", value)

    async def test_the_header_name_is_the_shared_constant(self):
        self.assertEqual(CAMERA_DISTORTION_HEADER, "X-Camera-Distortion")


class TestIntrinsicsReachTheBrowser(omni.kit.test.AsyncTestCase):
    """A header a cross-origin caller cannot read is a header it does not have."""

    async def test_the_app_exposes_the_header_to_cross_origin_callers(self):
        from fastapi.middleware.cors import CORSMiddleware

        from wandelbots.omni.router.v2.base import omniservice_app

        cors = [m for m in omniservice_app.user_middleware if m.cls is CORSMiddleware]
        self.assertEqual(len(cors), 1, "expected exactly one CORS middleware")
        exposed = cors[0].kwargs.get("expose_headers") or []
        self.assertIn(CAMERA_INTRINSICS_HEADER, exposed)
        self.assertIn(CAMERA_DISTORTION_HEADER, exposed)


class TestCaptureResultsCarryIntrinsics(omni.kit.test.AsyncTestCase):
    """Every json capture answers with the matrix under the same name.

    A consumer that unprojects depth, sizes an ArUco detection or projects a
    box reads `camera_intrinsics` whichever capture it asked for, instead of
    fetching a depth frame it throws away just to learn K.
    """

    MODELS = (
        "DepthCaptureResult",
        "NormalsCaptureResult",
        "BoundingBox2DCaptureResult",
        "BoundingBox3DCaptureResult",
        "PointCloud",
        "InstanceSegmentationData",
        "SemanticSegmentationData",
    )

    async def test_every_json_capture_result_has_the_field(self):
        from wandelbots.omni.periphery import camera_configuration as cc

        for name in self.MODELS:
            with self.subTest(model=name):
                self.assertIn("camera_intrinsics", getattr(cc, name).model_fields)
                self.assertIn("camera_distortion", getattr(cc, name).model_fields)

    async def test_the_matrix_must_be_three_rows(self):
        """A two-row K is a bug upstream, not something to pass on."""
        from pydantic import ValidationError

        from wandelbots.omni.periphery.camera_configuration import NormalsCaptureResult

        with self.assertRaises(ValidationError):
            NormalsCaptureResult(
                normals=[],
                camera_intrinsics=[[1, 0, 0], [0, 1, 0]],
                camera_distortion=DISTORTION,
            )

    async def test_the_boxes_keep_their_own_key(self):
        """The envelope names its payload, so the matrix cannot be mistaken for it."""
        from wandelbots.omni.periphery.camera_configuration import (
            BoundingBox2DCaptureResult,
        )

        self.assertIn("bounding_boxes", BoundingBox2DCaptureResult.model_fields)
