import asyncio
import time
from contextlib import contextmanager
from typing import Any, Iterator, Literal, Optional, Sequence, Union, overload

import carb
import carb.settings
import numpy as np

import omni.graph.core as og
import omni.kit.app
import omni.replicator.core as rep
import omni.timeline
from PIL import Image

from omni.syntheticdata import SyntheticData
from pxr import Usd, UsdGeom

import isaacsim.core.utils.stage as stage_utils

from pydantic import confloat
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.utils.synthetic_data import SyntheticDataUtils

from wandelbots.omni.periphery.camera_configuration import (
    CAPTURE_OUTPUT_ANNOTATORS,
    InstanceSegmentationInfo,
    SemanticSegmentationInfo,
    SYNTHETIC_DATA_CAPTURE_TYPES,
    CaptureOutput,
    NormalsFrame,
    DEPTH_UNIT_FROM_MILLIMETRES,
    DepthCaptureResult,
    DepthUnit,
    LENS_MODEL_NONE,
    OPENCV_LENS_COEFFICIENTS,
    LensDistortion,
    lens_model_intrinsics,
    PointCloud,
    BoundingBox2D,
    BoundingBox3D,
    SemanticSegmentationData,
    InstanceSegmentationData,
)
from omni.replicator.core.scripts.writers_default.tools import (
    colorize_distance,
    colorize_normals,
)
from omni.replicator.core.scripts.utils.viewport_manager import HydraTexture


class NoLabeledObjectsError(Exception):
    """Raised when a capture requires semantic labels but none are in view."""


class NoCameraAtPathError(Exception):
    """Raised when the requested prim path holds no USD camera."""


class CaptureBusyError(RuntimeError):
    """Another capture was still running when this one's time ran out."""


class CaptureTimeoutError(RuntimeError):
    """The renderer delivered no data within CAPTURE_TIMEOUT_SECONDS."""


def _finite_or_zero(data: np.ndarray) -> np.ndarray:
    """Replace inf / -inf / NaN with 0.0 so the result survives JSON encoding.

    Annotators mark "nothing here" with a non-finite float - depth is inf for
    a pixel that sees no geometry, and normals are NaN there. JSON has no
    representation for either, so encoding the raw array fails the whole
    request with "Out of range float values are not JSON compliant" the
    moment the camera looks past the scene.
    """
    array = np.asarray(data, dtype=np.float64)
    return np.where(np.isfinite(array), array, 0.0)


# Wall time, not frames: a fresh render product needs about 3 s until its
# annotator has data, which is 10 frames on a stopped timeline and 30 on a
# playing one with async rendering. It covers the wait for a capture that is
# still running too, and stays below the 15 s the session proxy waits, so the
# caller gets this error and not a gateway timeout.
CAPTURE_TIMEOUT_SECONDS = 10.0

# Frames an annotator that already answers in the right shape is given before
# an empty result is believed. A fresh render product's bounding box and
# segmentation annotators report {"data": <empty>, "info": ...} for the first
# few updates and only then the objects in frame, so the keys alone do not say
# the capture is done. Counted from the first answer, not from the first
# frame, because with async rendering that answer comes about 30 frames late.
EMPTY_RESULT_SETTLE_FRAMES = 6

RENDER_GATE_PATH = "/Render/PostProcess/SDGPipeline/DispatchSync"

LENS_MODEL_ATTRIBUTE = "omni:lensdistortion:model"

ASYNC_RENDERING_SETTING = "/app/asyncRendering"


@contextmanager
def open_render_gate_while_idle() -> Iterator[None]:
    """Let every frame through to the annotators while the orchestrator is idle.

    Replicator's gate in front of the SDG pipeline only passes frames the
    orchestrator scheduled for capture. A stopped or paused orchestrator,
    which is the case whenever the timeline is stopped or paused, schedules
    none and a new annotator never gets data. While it starts or runs it
    schedules frames itself, so the gate is left alone there.
    """
    idle = (rep.orchestrator.Status.STOPPED, rep.orchestrator.Status.PAUSED)
    gate = _render_gate_enabled_attribute()
    if rep.orchestrator.get_status() not in idle or gate is None or not gate.get():
        yield
        return
    gate.set(False)
    try:
        yield
    finally:
        # Looked up again: replicator removes the pipeline with the last
        # render product and builds a new one with the next.
        gate = _render_gate_enabled_attribute()
        if gate is not None:
            gate.set(True)


@contextmanager
def async_rendering_off() -> Iterator[None]:
    """Render synchronously for as long as a capture's render product lives.

    With async rendering on, RTX never frees the render graph textures of a
    destroyed render product (isaac-sim/IsaacSim#964), which is 0.5 to 1 GB of
    GPU memory per 5 MP capture. Isaac Sim turns it on whenever the timeline
    stops, and Replicator's orchestrator turns it off for its own captures,
    which these captures do not go through.
    """
    settings = carb.settings.get_settings()
    if not settings.get(ASYNC_RENDERING_SETTING):
        yield
        return
    settings.set(ASYNC_RENDERING_SETTING, False)
    try:
        yield
    finally:
        # A timeline started during the capture renders synchronously, as
        # Isaac Sim keeps it while playing.
        if not omni.timeline.get_timeline_interface().is_playing():
            settings.set(ASYNC_RENDERING_SETTING, True)


def _render_gate_enabled_attribute() -> Optional[og.Attribute]:
    gate = og.get_node_by_path(RENDER_GATE_PATH)
    if gate is None:
        return None
    return gate.get_attribute("inputs:enabled")


# Overlapping captures break replicator for the rest of the session: once one
# detaches its annotator, attaching any annotator fails.
capture_lock = asyncio.Lock()


class CameraCaptureService:
    async def _capture_synthetic_data(
        self,
        camera_path: str,
        capture_type: SYNTHETIC_DATA_CAPTURE_TYPES,
        resolution: tuple[int, int] = (512, 512),
        semantic_labels: Optional[list[str]] = None,
    ) -> Any:
        captures = await self._capture_synthetic_outputs(
            camera_path, (capture_type,), resolution, semantic_labels
        )
        return captures[capture_type]

    async def _capture_synthetic_outputs(
        self,
        camera_path: str,
        capture_types: Sequence[SYNTHETIC_DATA_CAPTURE_TYPES],
        resolution: tuple[int, int] = (512, 512),
        semantic_labels: Optional[list[str]] = None,
    ) -> dict[str, Any]:
        """One capture at a time, done within CAPTURE_TIMEOUT_SECONDS.

        semantic_labels sets the shared semantic filter, inside the lock so a
        waiting capture cannot change it under the running one.
        """
        names = ", ".join(capture_types)
        carb.log_info(f"Capturing {names} data from camera {camera_path}")
        deadline = time.monotonic() + CAPTURE_TIMEOUT_SECONDS
        try:
            await asyncio.wait_for(capture_lock.acquire(), CAPTURE_TIMEOUT_SECONDS)
        except asyncio.TimeoutError as error:
            raise CaptureBusyError(
                f"No {names} data from camera {camera_path}: another "
                f"capture was still running after {CAPTURE_TIMEOUT_SECONDS} s"
            ) from error
        try:
            if semantic_labels is not None:
                SyntheticData.Get().set_instance_mapping_semantic_filter(
                    SyntheticDataUtils.get_semantic_predicate(semantic_labels)
                )
            return await self._capture_with_new_render_product(
                camera_path, capture_types, resolution, deadline
            )
        finally:
            capture_lock.release()

    async def _capture_with_new_render_product(
        self,
        camera_path: str,
        capture_types: Sequence[SYNTHETIC_DATA_CAPTURE_TYPES],
        resolution: tuple[int, int],
        deadline: float,
    ) -> dict[str, Any]:
        with async_rendering_off():
            captures = await self._capture_once(
                camera_path, capture_types, resolution, deadline
            )
        missing = [
            name for name, data in captures.items() if self._is_capture_pending(data)
        ]
        if missing:
            raise CaptureTimeoutError(
                f"No {', '.join(missing)} data from camera {camera_path} "
                f"after {CAPTURE_TIMEOUT_SECONDS} s"
            )
        return captures

    async def _capture_once(
        self,
        camera_path: str,
        capture_types: Sequence[SYNTHETIC_DATA_CAPTURE_TYPES],
        resolution: tuple[int, int],
        deadline: float,
    ) -> dict[str, Any]:
        render_product: HydraTexture = rep.create.render_product(
            camera_path, resolution=resolution
        )
        annotators: dict[str, Any] = {
            capture_type: rep.AnnotatorRegistry.get_annotator(capture_type)
            for capture_type in capture_types
        }
        for annotator in annotators.values():
            annotator.attach(render_product)
        try:
            # Plain app updates rather than rep.orchestrator.step_async: stepping
            # leaves the orchestrator gating the shared SDG pipeline, and every
            # lidar on the stage gets no frames until the timeline stops.
            with open_render_gate_while_idle():
                return await self._wait_for_data(annotators, deadline)
        finally:
            for annotator in annotators.values():
                annotator.detach(render_product)
            render_product.destroy()

    async def _wait_for_data(
        self, annotators: dict[str, Any], deadline: float
    ) -> dict[str, Any]:
        """Every annotator's settled data, read in one update, or None each
        once the deadline passed.

        Reading them all in the same update is what makes the outputs of one
        render product belong to the same frame. An empty answer that has not
        settled yet counts as no answer: the annotator may still be starting
        up, and returning it would report an empty scene.
        """
        answers = 0
        while True:
            await omni.kit.app.get_app().next_update_async()
            captures = {
                name: annotator.get_data() for name, annotator in annotators.items()
            }
            if not any(self._is_capture_pending(data) for data in captures.values()):
                answers += 1
                settled = answers >= EMPTY_RESULT_SETTLE_FRAMES
                if settled or not any(
                    self._is_capture_empty(data) for data in captures.values()
                ):
                    return captures
            if time.monotonic() > deadline:
                return {name: None for name in annotators}

    @staticmethod
    def _is_capture_pending(data: object) -> bool:
        """Detect the not-rendered-yet result shapes of annotator.get_data()."""
        if isinstance(data, np.ndarray):
            return data.size == 0
        if isinstance(data, dict):
            return "data" not in data
        return data is None

    @staticmethod
    def _is_capture_empty(data: object) -> bool:
        """Whether a capture that answered in the right shape carries no rows.

        A camera that sees none of the labelled objects answers this way for
        good, which is why the wait is bounded rather than treated as pending:
        no boxes is an answer, not a failure.
        """
        if not isinstance(data, dict):
            return False
        return np.size(data["data"]) == 0

    def list_camera_prims(self) -> list[str]:
        """
        Returns all camera prim paths defined in the current scene stage.
        """
        stage = stage_utils.get_current_stage()
        return [
            x.GetPrimPath().pathString
            for x in stage.Traverse()
            if x.GetTypeName() == "Camera"
        ]

    async def get_color_image(
        self, camera_path: str, resolution: tuple[int, int]
    ) -> Image:
        color = await self._capture_synthetic_data(
            camera_path, capture_type="LdrColor", resolution=resolution
        )
        return Image.fromarray(color).convert("RGB")

    async def get_distance_values(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        unit: DepthUnit = "mm",
    ) -> np.ndarray:
        """Per-pixel range in `unit`, 0.0 where the camera sees no geometry."""
        distance = await self._capture_synthetic_data(
            camera_path, capture_type="distance_to_camera", resolution=resolution
        )
        return self._distance_in_unit(distance, unit)

    @staticmethod
    def _distance_in_unit(distance: np.ndarray, unit: DepthUnit) -> np.ndarray:
        # Annotator data is in stage units. Millimetres are the house
        # convention get_pointcloud already uses, so the conversion goes through
        # there and then on to whatever the caller asked for.
        millimetres = SceneUtils.value_to_millimeters(_finite_or_zero(distance))
        return millimetres * DEPTH_UNIT_FROM_MILLIMETRES[unit]

    async def get_distance(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        unit: DepthUnit = "mm",
    ) -> list[list[float]]:
        values = await self.get_distance_values(camera_path, resolution, unit)
        depth: list[list[float]] = values.tolist()
        return depth

    def get_camera_intrinsics(
        self, camera_path: str, resolution: tuple[int, int]
    ) -> list[list[float]]:
        """The 3x3 camera intrinsics (K) matrix for the requested resolution.

        The renderer projects through a camera's OpenCV lens model when it has
        one, so K then comes from the model's values, not from the focal length
        and aperture.
        """
        camera_prim = self._camera_prim(camera_path)
        model = self._lens_model(camera_prim.GetPrim())
        if model in OPENCV_LENS_COEFFICIENTS:
            return self._read_lens_model_intrinsics(
                camera_prim.GetPrim(), model, resolution
            )
        return self._aperture_intrinsics(camera_prim, resolution)

    def get_camera_distortion(self, camera_path: str) -> LensDistortion:
        prim = self._camera_prim(camera_path).GetPrim()
        model = self._lens_model(prim)
        if model is None:
            return LensDistortion(model=LENS_MODEL_NONE, coefficients=[])
        coefficients = [
            float(prim.GetAttribute(f"omni:lensdistortion:{model}:{name}").Get())
            for name in OPENCV_LENS_COEFFICIENTS.get(model, ())
        ]
        return LensDistortion(model=model, coefficients=coefficients)

    @staticmethod
    def _camera_prim(camera_path: str) -> UsdGeom.Camera:
        stage = stage_utils.get_current_stage()
        camera_prim = UsdGeom.Camera(stage.GetPrimAtPath(camera_path))
        if not camera_prim:
            # Without this the attribute reads return None and the caller
            # sees a TypeError from the arithmetic rather than the path it
            # got wrong.
            raise NoCameraAtPathError(f"No camera prim at {camera_path}")
        return camera_prim

    @staticmethod
    def _lens_model(prim: Usd.Prim) -> str | None:
        """The camera's lens distortion model, None without a lens schema.

        Removing a lens schema leaves its authored attributes behind, so the
        model attribute counts only while a lens schema is applied.
        """
        has_lens_schema = any(
            schema.startswith("OmniLensDistortion")
            for schema in prim.GetAppliedSchemas()
        )
        if not has_lens_schema:
            return None
        model = prim.GetAttribute(LENS_MODEL_ATTRIBUTE).Get()
        return str(model) if model else None

    @staticmethod
    def _read_lens_model_intrinsics(
        prim: Usd.Prim, model: str, resolution: tuple[int, int]
    ) -> list[list[float]]:
        def lens_value(name: str) -> Any:
            return prim.GetAttribute(f"omni:lensdistortion:{model}:{name}").Get()

        image_size = lens_value("imageSize")
        return lens_model_intrinsics(
            focal_lengths=(lens_value("fx"), lens_value("fy")),
            principal_point=(lens_value("cx"), lens_value("cy")),
            image_size=(int(image_size[0]), int(image_size[1])),
            resolution=resolution,
        )

    @staticmethod
    def _aperture_intrinsics(
        camera_prim: UsdGeom.Camera, resolution: tuple[int, int]
    ) -> list[list[float]]:
        """K from the focal length and aperture, for a camera without a lens model.

        fx/fy and cx/cy scale with the resolution because the USD camera prim
        only stores focal length and sensor aperture, both of which are
        resolution independent; the pixel-space intrinsics depend on how many
        pixels that aperture is rendered into.

        fy is the horizontal focal length, not one derived from the authored
        ``verticalAperture``. Isaac Sim renders square pixels - its own Camera
        helper says so at get_horizontal_aperture ("Only square pixels are
        supported; vertical aperture should match aspect ratio") and keeps the
        two apertures in sync whenever either is set. The authored vertical
        aperture belongs to the camera's NATIVE resolution, so pairing it with
        a different requested height produced an anamorphic fy: a ZED authored
        at 1920x1080 asked for 1280x720 reported fy off by the ratio of the two
        aspect ratios. Every consumer that unprojects the depth - which is what
        the intrinsics are returned for - then got a skewed result.
        """
        focal_length = camera_prim.GetFocalLengthAttr().Get()
        horizontal_aperture = camera_prim.GetHorizontalApertureAttr().Get()
        horizontal_offset = camera_prim.GetHorizontalApertureOffsetAttr().Get()
        vertical_offset = camera_prim.GetVerticalApertureOffsetAttr().Get()

        width, height = resolution
        pixels_per_aperture_unit = width / horizontal_aperture
        fx = focal_length * pixels_per_aperture_unit
        # The aperture offset (lens shift) moves the film window, not the lens:
        # shifted right, the optical axis lands left of the image centre. Film y
        # points up and image rows run down, so a shift up lands it lower.
        cx = width / 2.0 - horizontal_offset * pixels_per_aperture_unit
        cy = height / 2.0 + vertical_offset * pixels_per_aperture_unit
        return [[fx, 0.0, cx], [0.0, fx, cy], [0.0, 0.0, 1.0]]

    async def get_depth_capture(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        unit: DepthUnit = "mm",
    ) -> DepthCaptureResult:
        """Range data plus the intrinsics that belong to the same resolution.

        Both together, because turning the Euclidean range this annotator
        reports into planar depth needs the intrinsics, and a caller that has
        to fetch them separately can end up pairing them with a different
        resolution. The unit is echoed back so the numbers are never read
        against the wrong assumption.
        """
        return DepthCaptureResult(
            depth=await self.get_distance(camera_path, resolution, unit),
            camera_intrinsics=self.get_camera_intrinsics(camera_path, resolution),
            camera_distortion=self.get_camera_distortion(camera_path),
            unit=unit,
        )

    async def get_distance_image(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        near: float | None = None,
        far: float | None = None,
    ) -> Image:
        """A colorized depth PNG, by default ramped over what is in the frame.

        near/far are stage units, so no fixed pair suits every scene: 100 is
        10 cm in a millimetre stage and 100 m in a metre one, and the wrong
        one renders the whole image flat. Fitting the ramp to the finite
        values in the frame gives a readable picture in either, and an
        explicit range still overrides it.
        """
        distance = await self._capture_synthetic_data(
            camera_path, capture_type="distance_to_camera", resolution=resolution
        )
        near, far = self._colour_ramp(distance, near, far)
        distance_data = colorize_distance(distance, near=near, far=far)
        return Image.fromarray(distance_data).convert("RGB")

    @staticmethod
    def _colour_ramp(
        distance: np.ndarray, near: float | None, far: float | None
    ) -> tuple[float, float]:
        """The range to colorize over, filled in from the data where unset."""
        finite = np.asarray(distance)[np.isfinite(distance)]
        if near is None:
            near = float(finite.min()) if finite.size else 0.0
        if far is None:
            far = float(finite.max()) if finite.size else near + 1.0
        # colorize_distance divides by (far - near); a single-depth frame or a
        # reversed pair would otherwise produce inf.
        if far <= near:
            far = near + 1e-6
        return near, far

    async def _capture_normals(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        frame: NormalsFrame = "world",
    ) -> np.ndarray:
        normals = await self._capture_synthetic_data(
            camera_path, capture_type="normals", resolution=resolution
        )
        return await self._normals_in_frame(normals, camera_path, frame)

    @staticmethod
    async def _normals_in_frame(
        normals: np.ndarray, camera_path: str, frame: NormalsFrame
    ) -> np.ndarray:
        """World-frame annotator normals, turned into `frame`.

        Only x, y, z are turned; a fourth component is kept as it is.
        """
        # Same trap as depth: pixels without geometry carry no normal, and a
        # non-finite float is not JSON serializable - the request would fail
        # with "Out of range float values are not JSON compliant" as soon as
        # the camera sees past the geometry.
        normals = _finite_or_zero(normals)
        if frame == "world":
            return normals
        world_to_camera = await SyntheticDataUtils.get_camera_tfm(
            camera_path, camera_axes=frame
        )
        normals[..., :3] = SyntheticDataUtils.transform_normals(
            normals[..., :3], world_to_camera
        )
        return normals

    async def get_normals(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        frame: NormalsFrame = "world",
    ) -> list[list[list[float]]]:
        normals = await self._capture_normals(camera_path, resolution, frame)
        normals_values: list[list[list[float]]] = normals.tolist()
        return normals_values

    async def get_normal_vectors(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        frame: NormalsFrame = "world",
    ) -> np.ndarray:
        """Per-pixel normals as x, y, z, 0.0 where no geometry is seen.

        The annotator renders a fourth component that carries nothing a client
        reads. The json form keeps it, because existing callers index into it.
        """
        normals = await self._capture_normals(camera_path, resolution, frame)
        return normals[..., :3]

    async def get_outputs(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        outputs: Sequence[CaptureOutput],
        unit: DepthUnit = "mm",
        normals_frame: NormalsFrame = "world",
    ) -> dict[str, np.ndarray]:
        """Several outputs of one camera from one render product.

        One render pays the per-capture start-up once, and the outputs belong
        to the same frame. Each output has the shape and unit of its own
        binary capture: color is RGB uint8, depth is in `unit`, normals are
        x, y, z.
        """
        capture_types = {
            output: CAPTURE_OUTPUT_ANNOTATORS[output]
            for output in dict.fromkeys(outputs)
        }
        captures = await self._capture_synthetic_outputs(
            camera_path, tuple(capture_types.values()), resolution
        )
        return {
            output: await self._output_values(
                output, captures[capture_type], camera_path, unit, normals_frame
            )
            for output, capture_type in capture_types.items()
        }

    @classmethod
    async def _output_values(
        cls,
        output: CaptureOutput,
        data: np.ndarray,
        camera_path: str,
        unit: DepthUnit,
        normals_frame: NormalsFrame,
    ) -> np.ndarray:
        if output == "color":
            # The annotator renders RGBA uint8; the alpha channel is always
            # opaque. A cast would quietly turn a float frame into 0s and 1s.
            if data.dtype != np.uint8:
                raise RuntimeError(f"Color came as {data.dtype}, not uint8")
            return data[..., :3]
        if output == "depth":
            return cls._distance_in_unit(data, unit)
        normals = await cls._normals_in_frame(data, camera_path, normals_frame)
        return normals[..., :3]

    async def get_normals_image(
        self, camera_path: str, resolution: tuple[int, int]
    ) -> Image:
        normals = await self._capture_synthetic_data(
            camera_path, capture_type="normals", resolution=resolution
        )
        normals_data = colorize_normals(normals)
        return Image.fromarray(normals_data)

    async def get_pointcloud(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        downscale_factor: confloat(ge=0.001, le=1) = 1,  # type: ignore
    ) -> PointCloud:
        pointcloud_data = await self._capture_synthetic_data(
            camera_path=camera_path, capture_type="pointcloud", resolution=resolution
        )
        if (
            "data" not in pointcloud_data
            or "info" not in pointcloud_data
            or pointcloud_data["data"].size == 0
        ):
            raise NoLabeledObjectsError(
                "No objects have semantic labels set in the camera field of view. "
                "Set semantic label for atleast one object of interest to capture point cloud data"
            )

        # Annotator data is in stage units, NOVA expects millimeters.
        # Sanitize here and not on the way out: the camera transform is a matmul,
        # where one inf becomes NaN across the whole row (inf * 0 is NaN) and
        # numpy warns about it. Cleaning the input keeps the good components of
        # a point whose neighbour was non-finite.
        points = _finite_or_zero(
            SceneUtils.value_to_millimeters(pointcloud_data["data"])
        )
        colors = pointcloud_data["info"]["pointRgb"].reshape(-1, 4)[:, :3]
        normals = _finite_or_zero(
            pointcloud_data["info"]["pointNormals"].reshape(-1, 4)[:, :3]
        )

        if downscale_factor != 1:
            points, colors, normals = SyntheticDataUtils.downscale_point_cloud(
                points, colors, normals, downscale_factor
            )

        world_to_cam = await SyntheticDataUtils.get_camera_tfm(camera_path)
        points = SyntheticDataUtils.transform_points(points, world_to_cam)
        normals = SyntheticDataUtils.transform_normals(normals, world_to_cam)
        point_cloud_data = PointCloud(
            points=points.tolist(),
            colors=colors.tolist(),
            normals=normals.tolist(),
            camera_intrinsics=self.get_camera_intrinsics(camera_path, resolution),
            camera_distortion=self.get_camera_distortion(camera_path),
        )
        return point_cloud_data

    @overload
    async def get_bounding_boxes(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        box_type: Literal["2D"],
        labels: list[str],
    ) -> list[BoundingBox2D]: ...

    @overload
    async def get_bounding_boxes(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        box_type: Literal["3D"],
        labels: list[str],
    ) -> list[BoundingBox3D]: ...

    async def get_bounding_boxes(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        box_type: Literal["2D", "3D"],
        labels: list[str],
    ) -> Union[list[BoundingBox2D], list[BoundingBox3D]]:
        bbox_capture_types: dict[str, SYNTHETIC_DATA_CAPTURE_TYPES] = {
            "2D": "bounding_box_2d_tight",
            "3D": "bounding_box_3d",
        }
        bbox_capture_type = bbox_capture_types[box_type]
        bbox_data = await self._capture_synthetic_data(
            camera_path=camera_path,
            capture_type=bbox_capture_type,
            resolution=resolution,
            semantic_labels=labels,
        )

        if bbox_data is None or "data" not in bbox_data or bbox_data["data"].size == 0:
            return []

        id_to_labels = bbox_data["info"]["idToLabels"]
        prim_paths = bbox_data["info"]["primPaths"]
        bounding_boxes_2d: list[BoundingBox2D] = []
        bounding_boxes_3d: list[BoundingBox3D] = []

        for bbox, prim_path in zip(bbox_data["data"], prim_paths):
            # The annotator reports the id as a numpy integer; the label map is
            # keyed by its string form and the bounding box models expect an int.
            semantic_id = int(bbox["semanticId"])
            label = (id_to_labels.get(str(semantic_id)) or {}).get("class")
            if not label:
                # SimReady assets ship semantic entries without a class ({"": ""});
                # skip them so one such prim does not fail the whole capture.
                carb.log_info(
                    f"Skipping bounding box for {prim_path}: semantic id "
                    f"{semantic_id} carries no class"
                )
                continue

            if box_type == "2D":
                bounding_boxes_2d.append(
                    BoundingBox2D(
                        label=label,
                        bbox=[
                            bbox["x_min"],
                            bbox["y_min"],
                            bbox["x_max"],
                            bbox["y_max"],
                        ],
                        prim_path=prim_path,
                        semantic_id=semantic_id,
                    )
                )
            else:
                # The extent and the translation are both lengths in stage
                # units, and NOVA answers in millimetres, so both scale. The
                # rotation and scale in the rest of the matrix are ratios and
                # stay as they are.
                bbox["transform"][3, :3] = SceneUtils.value_to_millimeters(
                    bbox["transform"][3, :3]
                )

                bounding_boxes_3d.append(
                    BoundingBox3D(
                        label=label,
                        bbox=[
                            SceneUtils.value_to_millimeters(bbox[f])
                            for f in [
                                "x_min",
                                "y_min",
                                "z_min",
                                "x_max",
                                "y_max",
                                "z_max",
                            ]
                        ],
                        prim_path=prim_path,
                        semantic_id=semantic_id,
                        transform=bbox["transform"].tolist(),
                    )
                )

        return bounding_boxes_2d if box_type == "2D" else bounding_boxes_3d

    async def get_bounding_boxes_image(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        box_type: Literal["2D", "3D"],
        labels: list[str],
    ) -> Image:
        """The captured frame with the boxes drawn on it.

        2D boxes are pixel rectangles; 3D boxes are wireframes projected
        through the camera, so the two need different drawing.
        """
        if box_type == "3D":
            bbox_3ds = await self.get_bounding_boxes(
                camera_path, labels=labels, resolution=resolution, box_type="3D"
            )
            image = await self.get_color_image(camera_path, resolution)
            return SyntheticDataUtils.colorize_3d_bounding_boxes(
                camera_path, resolution, image, bbox_3ds
            )
        bbox_2ds = await self.get_bounding_boxes(
            camera_path, labels=labels, resolution=resolution, box_type="2D"
        )
        image = await self.get_color_image(camera_path, resolution)
        return SyntheticDataUtils.colorize_2d_bounding_boxes(image, bbox_2ds)

    @overload
    async def get_segmentation_data(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        segmentation_type: Literal["semantic"],
        labels: Optional[list[str]],
    ) -> SemanticSegmentationData: ...

    @overload
    async def get_segmentation_data(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        segmentation_type: Literal["instance"],
        labels: Optional[list[str]],
    ) -> InstanceSegmentationData: ...

    async def get_segmentation_data(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        segmentation_type: Literal["semantic", "instance"],
        labels: Optional[list[str]],
    ) -> Union[SemanticSegmentationData, InstanceSegmentationData]:
        segmentation_capture_types: dict[str, SYNTHETIC_DATA_CAPTURE_TYPES] = {
            "semantic": "semantic_segmentation",
            "instance": "instance_segmentation",
        }
        segmentation_capture_type = segmentation_capture_types[segmentation_type]
        segmented_data = await self._capture_synthetic_data(
            camera_path,
            capture_type=segmentation_capture_type,
            resolution=resolution,
            # No labels given means no filter, the predicate for every class.
            semantic_labels=labels or ["all"],
        )
        if not segmented_data or "data" not in segmented_data:
            raise Exception(
                "Unable to capture segmentation data. No labels found in the scene"
            )

        if "data" in segmented_data:
            segmented_data["data"] = (
                segmented_data["data"].tolist()
                if isinstance(segmented_data["data"], np.ndarray)
                else segmented_data["data"]
            )

        if "info" in segmented_data:
            segmented_data["info"] = {
                key: (val.tolist() if isinstance(val, np.ndarray) else val)
                for key, val in segmented_data["info"].items()
            }

        if segmentation_type == "instance":
            return InstanceSegmentationData(
                data=segmented_data["data"],
                info=InstanceSegmentationInfo(
                    id_to_labels=segmented_data["info"]["idToSemantics"]
                ),
                camera_intrinsics=self.get_camera_intrinsics(camera_path, resolution),
                camera_distortion=self.get_camera_distortion(camera_path),
            )

        return SemanticSegmentationData(
            data=segmented_data["data"],
            info=SemanticSegmentationInfo(
                id_to_labels=segmented_data["info"]["idToLabels"]
            ),
            camera_intrinsics=self.get_camera_intrinsics(camera_path, resolution),
            camera_distortion=self.get_camera_distortion(camera_path),
        )

    async def get_segmentation_image(
        self,
        camera_path: str,
        resolution: tuple[int, int],
        segmentation_type: Literal["semantic", "instance"],
        labels: Optional[list[str]] = None,
    ) -> Image:
        segmented_data = await self.get_segmentation_data(
            camera_path=camera_path,
            resolution=resolution,
            segmentation_type=segmentation_type,
            labels=labels,
        )
        return Image.fromarray(
            SyntheticDataUtils.colorize_segmented_data(segmented_data.data)
        )


_camera_capture_service = CameraCaptureService()


def get_camera_capture_service():
    return _camera_capture_service
