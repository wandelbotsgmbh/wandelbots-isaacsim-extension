"""Capture failures carry a code a camera app can branch on."""

import inspect
import json
from unittest import mock

import numpy as np
import omni.kit.test

import wandelbots.omni.periphery.camera_capture_service as capture_service_module
from wandelbots.omni.periphery.camera_capture_service import (
    CameraCaptureService,
    CaptureBusyError,
    CaptureTimeoutError,
    NoCameraAtPathError,
    NoLabeledObjectsError,
)
from fastapi.exceptions import RequestValidationError

from wandelbots.omni.periphery.capture_errors import (
    MAX_IMAGE_SIDE_PX,
    CaptureFailure,
    answers_capture_failures,
    capture_failure,
)
import wandelbots.omni.router.v2.base as base_module
from wandelbots.omni.router.v2.base import (
    capture_failure_handler,
    request_validation_handler,
)
from wandelbots.omni.router.v2.periphery.cameras import ImageResolution


class TestCaptureFailureCodes(omni.kit.test.AsyncTestCase):
    def _answer(self, error):
        failure = capture_failure(error, "Unable to capture normals")
        return failure.status_code, failure.code

    async def test_a_missing_camera_is_not_found(self):
        self.assertEqual(
            self._answer(NoCameraAtPathError("no camera")), (404, "camera_not_found")
        )

    async def test_no_labels_in_view_is_the_requests_problem(self):
        self.assertEqual(
            self._answer(NoLabeledObjectsError("none")), (422, "no_labeled_objects")
        )

    async def test_a_busy_renderer_asks_for_a_retry(self):
        self.assertEqual(self._answer(CaptureBusyError("busy")), (503, "capture_busy"))

    async def test_a_renderer_without_data_asks_for_a_retry(self):
        self.assertEqual(
            self._answer(CaptureTimeoutError("no data")), (503, "capture_timeout")
        )

    async def test_anything_else_fails_and_says_what_was_attempted(self):
        failure = capture_failure(ValueError("broken"), "Unable to capture normals")
        self.assertEqual((failure.status_code, failure.code), (500, "capture_failed"))
        self.assertEqual(failure.detail, "Unable to capture normals: broken")

    async def test_a_failure_with_a_code_keeps_it(self):
        original = CaptureFailure(422, "invalid_resolution", "0 x 0")
        self.assertIs(capture_failure(original, "Unable to capture normals"), original)

    async def test_a_resolution_below_one_pixel_is_refused(self):
        with self.assertRaises(CaptureFailure) as raised:
            ImageResolution(width=0, height=480)
        self.assertEqual(raised.exception.code, "invalid_resolution")
        self.assertEqual(raised.exception.status_code, 422)

    async def test_a_resolution_above_the_limit_is_refused(self):
        for width, height in (
            (MAX_IMAGE_SIDE_PX + 1, 480),
            (640, MAX_IMAGE_SIDE_PX + 1),
        ):
            with self.assertRaises(CaptureFailure) as raised:
                ImageResolution(width=width, height=height)
            self.assertEqual(raised.exception.code, "invalid_resolution")

    async def test_the_largest_resolution_is_accepted(self):
        resolution = ImageResolution(width=MAX_IMAGE_SIDE_PX, height=1)
        self.assertEqual(resolution.tuple, (MAX_IMAGE_SIDE_PX, 1))


class TestAnswersCaptureFailures(omni.kit.test.AsyncTestCase):
    async def test_an_error_becomes_a_failure_that_says_what_was_attempted(self):
        @answers_capture_failures("Unable to capture normals")
        async def route():
            raise ValueError("broken")

        with self.assertRaises(CaptureFailure) as raised:
            await route()
        self.assertEqual(raised.exception.code, "capture_failed")
        self.assertEqual(raised.exception.detail, "Unable to capture normals: broken")

    async def test_a_failure_with_a_code_passes_unchanged(self):
        original = CaptureFailure(404, "camera_not_found", "/World/Nope")

        @answers_capture_failures("Unable to capture normals")
        async def route():
            raise original

        with self.assertRaises(CaptureFailure) as raised:
            await route()
        self.assertIs(raised.exception, original)

    async def test_the_route_keeps_the_signature_fastapi_reads(self):
        async def route(camera_prim_path: str, width: int = 640) -> bytes:
            return b""

        self.assertEqual(
            inspect.signature(answers_capture_failures("Unable to capture")(route)),
            inspect.signature(route),
        )


class TestRequestValidationResponse(omni.kit.test.AsyncTestCase):
    def _request(self, path):
        request = mock.Mock()
        request.method = "GET"
        request.url.path = path
        return request

    def _error(self):
        return RequestValidationError(
            [{"loc": ("query", "outputs", 0), "msg": "unknown output", "type": "x"}]
        )

    async def test_a_bad_capture_query_answers_with_a_code(self):
        response = await request_validation_handler(
            self._request("/periphery/cameras/capture"), self._error()
        )
        self.assertEqual(response.status_code, 422)
        self.assertEqual(
            json.loads(response.body),
            {"code": "invalid_request", "detail": "outputs.0: unknown output"},
        )

    async def test_other_routes_keep_the_default_answer(self):
        default = mock.AsyncMock(return_value="default answer")
        with mock.patch.object(
            base_module, "request_validation_exception_handler", default
        ):
            response = await request_validation_handler(
                self._request("/stage/open"), self._error()
            )
        self.assertEqual(response, "default answer")


class TestCaptureFailureResponse(omni.kit.test.AsyncTestCase):
    async def _respond(self, failure):
        request = mock.Mock()
        request.method = "GET"
        request.url.path = "/periphery/cameras/capture/normals"
        return await capture_failure_handler(request, failure)

    async def test_the_body_carries_code_and_detail(self):
        response = await self._respond(
            CaptureFailure(404, "camera_not_found", "/World/Cam not found in stage")
        )
        self.assertEqual(response.status_code, 404)
        self.assertEqual(
            json.loads(response.body),
            {"code": "camera_not_found", "detail": "/World/Cam not found in stage"},
        )

    async def test_a_retryable_failure_says_when_to_retry(self):
        response = await self._respond(CaptureFailure(503, "capture_timeout", "late"))
        self.assertEqual(response.status_code, 503)
        self.assertEqual(response.headers["retry-after"], "1")

    async def test_a_final_failure_has_no_retry_hint(self):
        # The test run fails on any logged error, and this one logs one.
        with mock.patch.object(base_module.carb, "log_error") as log_error:
            response = await self._respond(
                CaptureFailure(500, "capture_failed", "broken")
            )
        self.assertNotIn("retry-after", response.headers)
        log_error.assert_called_once()


class TestCaptureServiceErrors(omni.kit.test.AsyncTestCase):
    async def test_no_data_in_time_is_a_timeout(self):
        annotator = mock.Mock()
        annotator.get_data.return_value = np.empty(0)
        replicator = mock.Mock()
        replicator.AnnotatorRegistry.get_annotator.return_value = annotator

        with mock.patch.object(capture_service_module, "rep", replicator):
            with mock.patch.object(
                capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 0.01
            ):
                with self.assertRaises(CaptureTimeoutError):
                    await CameraCaptureService().get_normal_vectors(
                        "/World/Camera", (1, 1)
                    )

    async def test_waiting_out_another_capture_is_busy(self):
        with mock.patch.object(capture_service_module, "CAPTURE_TIMEOUT_SECONDS", 0.01):
            await capture_service_module.capture_lock.acquire()
            try:
                with self.assertRaises(CaptureBusyError):
                    await CameraCaptureService().get_normal_vectors(
                        "/World/Camera", (1, 1)
                    )
            finally:
                capture_service_module.capture_lock.release()
