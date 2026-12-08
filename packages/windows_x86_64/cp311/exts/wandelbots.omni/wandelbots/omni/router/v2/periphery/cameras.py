import json
from typing import Annotated, Literal

from fastapi.exceptions import HTTPException
from fastapi import Response, status, Query, Body, Depends

from pydantic import RootModel
from wandelbots.omni.periphery.camera_configuration import (
    DepthCaptureResult,
    DepthUnit,
    PointCloud,
    SemanticSegmentationData,
    InstanceSegmentationData,
    ImageResultType,
    NormalsCaptureResult,
    BoundingBox2DCaptureResult,
    BoundingBox3DCaptureResult,
    CAMERA_DISTORTION_HEADER,
    CAMERA_INTRINSICS_HEADER,
    CameraIntrinsicsResult,
    CaptureOutput,
    DEPTH_UNIT_HEADER,
    DISTORTION_DESCRIPTION,
    INTRINSICS_DESCRIPTION,
    LensDistortion,
    NORMALS_FRAME_DESCRIPTION,
    NPY_MEDIA_TYPE,
    NPZ_MEDIA_TYPE,
    NormalsFrame,
    distortion_header_value,
    encode_image,
    encode_npy,
    encode_npz,
    intrinsics_header_value,
)

from fastapi import APIRouter
from wandelbots.omni.periphery import (
    CameraCaptureService,
    get_camera_capture_service,
)
from wandelbots.omni.periphery.capture_errors import (
    MAX_IMAGE_SIDE_PX,
    CAPTURE_ERROR_RESPONSES,
    CaptureFailure,
    answers_capture_failures,
)
import omni.kit.viewport.utility
from PIL import Image

import isaacsim.core.utils.stage as stage_utils
from pxr import UsdGeom

cameras_router = APIRouter(prefix="/periphery/cameras", tags=["Periphery (Camera)"])

CameraCaptureServiceDep = Annotated[
    CameraCaptureService, Depends(get_camera_capture_service)
]

ImageCaptureResultOption = Annotated[
    Literal["json", "rgb_png", "jpeg"],
    Query(
        ...,
        description=(
            "Format which will be used to represent the captured data. "
            "'json' carries the measurements; 'rgb_png' and 'jpeg' are "
            "renderings to look at, and jpeg is lossy."
        ),
    ),
]

#: Depth and normals also come as a .npy file: the same measurements without
#: the text encoding, which at 2472 x 2064 is 61 MB of normals instead of 285 MB
#: of json, and no parsing on either side.
MeasurementResultOption = Annotated[
    Literal["json", "npy", "rgb_png", "jpeg"],
    Query(
        ...,
        description=(
            "Format which will be used to represent the captured data. "
            "'json' carries the measurements; 'npy' carries the same "
            "measurements as a NumPy .npy file of little-endian float32; "
            "'rgb_png' and 'jpeg' are renderings to look at, and jpeg is lossy."
        ),
    ),
]

NPY_CONTENT = {NPY_MEDIA_TYPE: {"schema": {"type": "string", "format": "binary"}}}

#: Added to a route that already answered json, so it defaults to json: an
#: existing caller must not have to learn a new query parameter.
OptionalImageCaptureResultOption = Annotated[
    Literal["json", "rgb_png", "jpeg"],
    Query(
        description=(
            "Format which will be used to represent the captured data. "
            "'json' carries the measurements; 'rgb_png' and 'jpeg' draw them "
            "onto the captured frame."
        ),
    ),
]

#: For captures that have no json form: a colour frame as JSON would be a
#: megabytes-long array of pixels with no consumer.
ImageOnlyResultOption = Annotated[
    ImageResultType,
    Query(description="Image format the frame is returned in."),
]


class ImageResolution:
    def __init__(
        self,
        width: int = Query(
            640, description=f"Image width in px, 1 to {MAX_IMAGE_SIDE_PX}"
        ),
        height: int = Query(
            480, description=f"Image height in px, 1 to {MAX_IMAGE_SIDE_PX}"
        ),
    ):
        if not (1 <= width <= MAX_IMAGE_SIDE_PX and 1 <= height <= MAX_IMAGE_SIDE_PX):
            raise CaptureFailure(
                422,
                "invalid_resolution",
                f"{width} x {height} px is no image size; both must be from 1 "
                f"to {MAX_IMAGE_SIDE_PX}",
            )
        self.width = width
        self.height = height

    @property
    def tuple(self) -> tuple[int, int]:
        return self.width, self.height


def to_image_response(
    image: Image,
    result_type: str = "rgb_png",
    headers: dict[str, str] | None = None,
) -> Response:
    # Kit supplies fastapi at runtime and the type check treats it as untyped,
    # so this Response is an untyped value: the endpoints that hand it straight
    # back have to silence no-any-return.
    payload, media_type = encode_image(image, result_type)
    return Response(content=payload, media_type=media_type, headers=headers)


async def find_camera_or_raise(
    camera_prim_path: str | None = Query(
        None,
        description=(
            "Path of camera prim. Leave it out to capture through the active "
            "viewport camera."
        ),
    ),
) -> str:
    """The camera to capture through, defaulting to the active viewport one.

    A caller that just wants a picture of what the scene is showing should not
    have to look up a prim path first - the viewport already knows which camera
    that is. An explicit path still wins, and is still checked against the
    stage.
    """
    if not camera_prim_path:
        viewport = omni.kit.viewport.utility.get_active_viewport()
        if viewport is None:
            raise CaptureFailure(
                404,
                "camera_not_found",
                "No camera_prim_path given and no active viewport to take one from",
            )
        camera_prim_path = viewport.camera_path.pathString

    stage = stage_utils.get_current_stage()
    prim = stage.GetPrimAtPath(camera_prim_path)
    if not prim.IsValid():
        raise CaptureFailure(
            404, "camera_not_found", f"{camera_prim_path} not found in stage"
        )
    # Existing but not a camera is its own mistake: the capture would otherwise
    # fail much later, inside the renderer, naming neither the path nor what
    # was wrong with it.
    if not UsdGeom.Camera(prim):
        raise CaptureFailure(
            404, "camera_not_found", f"{camera_prim_path} is not a camera prim"
        )
    return camera_prim_path


CameraPath = Annotated[str, Depends(find_camera_or_raise)]


async def camera_intrinsics_headers(
    response: Response,
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    resolution: "ImageResolution" = Depends(),
) -> dict[str, str]:
    """The intrinsics and distortion headers that every capture answers with.

    Callers that only need K - unprojecting depth, sizing an ArUco detection -
    had to ask for a depth capture to get it, because the depth result was the
    only response model carrying the matrix. A header reaches them from every
    capture, including the colour one, which has no json form to put it in.
    """
    headers = {
        CAMERA_INTRINSICS_HEADER: intrinsics_header_value(
            camera_service.get_camera_intrinsics(camera_path, resolution.tuple)
        ),
        CAMERA_DISTORTION_HEADER: distortion_header_value(
            camera_service.get_camera_distortion(camera_path)
        ),
    }
    # Covers the captures that answer with a model. The ones that hand back an
    # image build their own Response, which replaces this one, so they pass the
    # same dict to to_image_response.
    response.headers.update(headers)
    return headers


IntrinsicsHeaders = Annotated[dict[str, str], Depends(camera_intrinsics_headers)]


#: OpenAPI declaration for the header above, so a generated client sees it.
def intrinsics_matrix(intrinsics: dict[str, str]) -> list[list[float]]:
    """The matrix back out of the header dict the dependency built."""
    return json.loads(intrinsics[CAMERA_INTRINSICS_HEADER])  # type: ignore[no-any-return]


def lens_distortion(intrinsics: dict[str, str]) -> LensDistortion:
    """The distortion back out of the header dict the dependency built."""
    return LensDistortion.model_validate_json(intrinsics[CAMERA_DISTORTION_HEADER])


INTRINSICS_RESPONSE_HEADER = {
    CAMERA_INTRINSICS_HEADER: {
        "description": f"{INTRINSICS_DESCRIPTION} Sent as a JSON array.",
        "schema": {"type": "string"},
    },
    CAMERA_DISTORTION_HEADER: {
        "description": (
            f"{DISTORTION_DESCRIPTION} Sent as a JSON object "
            '{"model": ..., "coefficients": [...]}.'
        ),
        "schema": {"type": "string"},
    },
}


DEPTH_RESPONSE_HEADERS = {
    **INTRINSICS_RESPONSE_HEADER,
    DEPTH_UNIT_HEADER: {
        "description": "Length unit of the depth values. Sent with the npy format.",
        "schema": {"type": "string"},
    },
}


class CamerasPrimsResponse(RootModel):
    root: list[str]


@cameras_router.get(
    path="/prims",
    response_model=CamerasPrimsResponse,
    operation_id="list_camera_prims",
    responses={
        200: {
            "description": "List of camera prim paths in the scene",
            "content": {
                "application/json": {
                    "example": ["/World/Camera1", "/World/Robot/Camera2"]
                }
            },
        },
        500: {"description": "Failed to retrieve camera prim paths from the stage"},
    },
)
async def list_camera_prims(
    camera_service: CameraCaptureServiceDep,
) -> CamerasPrimsResponse:
    """
    Returns all camera prim paths defined in the current scene stage.
    """
    try:
        return CamerasPrimsResponse(camera_service.list_camera_prims())
    except Exception as e:
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Unable to fetch camera prims: {e}",
        )


@cameras_router.get(
    path="/active",
    operation_id="get_active_camera",
    response_model=str,
    responses={
        200: {"description": "Active camera prim path"},
        500: {"description": "Could not fetch active camera viewport"},
    },
)
async def get_active_camera() -> str:
    """
    Returns the active camera prim path from the active viewport.
    """
    try:
        viewport = omni.kit.viewport.utility.get_active_viewport()
        camera_path: str = viewport.camera_path.pathString
        return camera_path
    except Exception as e:
        raise HTTPException(
            status_code=500, detail=f"Unable to fetch active camera viewport: {e}"
        )


@cameras_router.put(
    path="/active",
    operation_id="set_active_camera",
    status_code=status.HTTP_204_NO_CONTENT,
    responses={
        204: {"description": "Successfully set active camera"},
        404: {"description": "Camera prim not found or invalid"},
    },
)
async def set_active_camera(
    camera_path: str = Body(
        ..., description="Prim path of the camera to be set as active"
    ),
) -> None:
    """
    Sets the given camera prim path as the active viewport camera.
    """
    try:
        viewport = omni.kit.viewport.utility.get_active_viewport()
        viewport.camera_path = camera_path
    except ValueError:
        raise HTTPException(
            status_code=404, detail=f"Unable to set active camera to {camera_path}"
        )


@cameras_router.get(
    path="/intrinsics",
    operation_id="get_camera_intrinsics",
    response_model=CameraIntrinsicsResult,
    responses={
        200: {"description": "Intrinsics of the camera at the given resolution"},
        404: {"description": "Camera not configured"},
    },
)
async def get_camera_intrinsics(
    intrinsics: IntrinsicsHeaders,
    resolution: ImageResolution = Depends(),
) -> CameraIntrinsicsResult:
    """
    Returns the intrinsics and lens distortion a capture at this resolution is
    rendered with, read from the camera prim without rendering.
    """
    return CameraIntrinsicsResult(
        camera_intrinsics=intrinsics_matrix(intrinsics),
        camera_distortion=lens_distortion(intrinsics),
        width=resolution.width,
        height=resolution.height,
    )


@cameras_router.get(
    path="/capture/color",
    operation_id="capture_color_image",
    response_class=Response,
    responses={
        200: {
            "headers": INTRINSICS_RESPONSE_HEADER,
            "description": "Successfully fetched color image from camera",
            "content": {
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture color image")
async def capture_color_image(
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    resolution: ImageResolution = Depends(),
    result_type: ImageOnlyResultOption = "rgb_png",
) -> Response:
    """
    Retrieves the raw RGB color image from the camera's point of view.

    - Returns the frame as PNG (lossless, the default) or as jpeg, which is a
      fraction of the size when the camera is polled rather than sampled once.
    - There is no json form: a colour frame as an array of pixels would be
      megabytes with nothing to read it.
    """
    return to_image_response(
        await camera_service.get_color_image(camera_path, resolution.tuple),
        result_type,
        headers=intrinsics,
    )


@cameras_router.get(
    path="/capture",
    operation_id="capture_outputs",
    response_class=Response,
    responses={
        200: {
            "headers": DEPTH_RESPONSE_HEADERS,
            "description": "Successfully captured the requested outputs",
            "content": {
                NPZ_MEDIA_TYPE: {"schema": {"type": "string", "format": "binary"}}
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture outputs")
async def capture_outputs(
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    outputs: list[CaptureOutput] = Query(
        ...,
        description=(
            "Outputs to capture, repeated per output: "
            "outputs=color&outputs=depth&outputs=normals."
        ),
    ),
    resolution: ImageResolution = Depends(),
    unit: DepthUnit = Query(
        "mm", description="Length unit for the returned depth values."
    ),
    normals_frame: NormalsFrame = Query("world", description=NORMALS_FRAME_DESCRIPTION),
) -> Response:
    """
    Captures several outputs of one camera from the same rendered frame.

    - Returns a NumPy .npz archive with one array per requested output:
      `color` as (height, width, 3) RGB uint8, `depth` as (height, width)
      float32 range in `unit`, `normals` as (height, width, 3) float32. Depth
      and normals are the same arrays as their capture with result_type=npy.
    - All outputs come from one render, so they belong to the same frame and
      the start-up of a capture is paid once instead of once per output.
    - The intrinsics come in X-Camera-Intrinsics, and with depth the unit in
      X-Depth-Unit.
    """
    arrays = await camera_service.get_outputs(
        camera_path, resolution.tuple, outputs, unit, normals_frame
    )
    headers = dict(intrinsics)
    if "depth" in arrays:
        headers[DEPTH_UNIT_HEADER] = unit
    return Response(
        content=encode_npz(arrays), media_type=NPZ_MEDIA_TYPE, headers=headers
    )


@cameras_router.get(
    path="/capture/normals",
    operation_id="capture_normals_image",
    responses={
        200: {
            "headers": INTRINSICS_RESPONSE_HEADER,
            "description": "Successfully fetched normals data",
            "content": {
                **NPY_CONTENT,
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture normals")
async def capture_normals_image(
    result_type: MeasurementResultOption,
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    resolution: ImageResolution = Depends(),
    frame: NormalsFrame = Query(
        "world",
        description=f"{NORMALS_FRAME_DESCRIPTION} Applies to json and npy; rgb_png and jpeg "
        "show the world frame.",
    ),
) -> NormalsCaptureResult:
    """
    Retrieves surface normal data from the camera's captured image.

    - Pixels without geometry carry no normal and are returned as 0.0, since
      JSON cannot represent the non-finite value the annotator puts there.
    - The npy format is an array of shape (height, width, 3) with x, y, z per
      pixel. The json format also carries the annotator's fourth component.
    """
    if result_type == "npy":
        return Response(  # type: ignore[no-any-return]
            content=encode_npy(
                await camera_service.get_normal_vectors(
                    camera_path, resolution.tuple, frame
                )
            ),
            media_type=NPY_MEDIA_TYPE,
            headers=intrinsics,
        )
    if result_type == "json":
        return NormalsCaptureResult(
            normals=await camera_service.get_normals(
                camera_path, resolution.tuple, frame
            ),
            camera_intrinsics=intrinsics_matrix(intrinsics),
            camera_distortion=lens_distortion(intrinsics),
        )
    return to_image_response(  # type: ignore[no-any-return]
        await camera_service.get_normals_image(camera_path, resolution.tuple),
        result_type,
        headers=intrinsics,
    )


@cameras_router.get(
    path="/capture/depth",
    operation_id="capture_depth_image",
    responses={
        200: {
            "headers": DEPTH_RESPONSE_HEADERS,
            "description": "Successfully fetched depth data",
            "content": {
                "application/json": {},
                **NPY_CONTENT,
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture depth image")
async def capture_depth_image(
    result_type: MeasurementResultOption,
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    resolution: ImageResolution = Depends(),
    near: float | None = Query(
        None,
        description=(
            "Near end of the PNG colour ramp, in stage units. Leave it out to "
            "fit the ramp to the frame."
        ),
    ),
    far: float | None = Query(
        None,
        description=(
            "Far end of the PNG colour ramp, in stage units. Leave it out to "
            "fit the ramp to the frame."
        ),
    ),
    unit: DepthUnit = Query(
        "mm", description="Length unit for the returned depth values."
    ),
) -> DepthCaptureResult:
    """
    Retrieves depth (distance) data from the captured image.

    - In the json format, returns the per-pixel Euclidean range in the
      requested `unit` (pixels without geometry are returned as 0.0), the unit
      it is expressed in, and the camera intrinsics in pixels for the requested
      resolution, so callers can convert the range to planar depth themselves.
    - In the npy format, returns the same range as an array of shape
      (height, width). The unit comes in the X-Depth-Unit header and the
      intrinsics in X-Camera-Intrinsics.
    - In the rgb_png format, returns a colorized visualization instead; a PNG
      carries neither intrinsics nor a unit.
    """
    if result_type == "json":
        return await camera_service.get_depth_capture(
            camera_path, resolution.tuple, unit
        )
    if result_type == "npy":
        return Response(  # type: ignore[no-any-return]
            content=encode_npy(
                await camera_service.get_distance_values(
                    camera_path, resolution.tuple, unit
                )
            ),
            media_type=NPY_MEDIA_TYPE,
            headers={**intrinsics, DEPTH_UNIT_HEADER: unit},
        )

    return to_image_response(  # type: ignore[no-any-return]
        await camera_service.get_distance_image(
            camera_path, resolution.tuple, near, far
        ),
        result_type,
        headers=intrinsics,
    )


@cameras_router.get(
    path="/capture/pointcloud",
    response_model=PointCloud,
    operation_id="capture_pointcloud",
    responses={
        200: {
            "description": "Successfully fetched point cloud data",
            "headers": INTRINSICS_RESPONSE_HEADER,
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture point cloud data")
async def capture_pointcloud(
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    downscale_factor: float = Query(
        1.0,
        description="Downscale factor for the point cloud. "
        "1.0 = no compression, 0.1 = heavy compression",
    ),
    resolution: ImageResolution = Depends(),
) -> PointCloud:
    """
    Retrieves a point cloud from the camera's captured image.

    - Resulting data format depends on stage units (e.g., mm, cm, m).
    - `downscale_factor` determines compression level: 1.0 = full data, <1.0 = compressed.
    - Points and normals that came out non-finite are returned as zero vectors,
      since JSON cannot represent them.
    """
    return await camera_service.get_pointcloud(
        camera_path, resolution.tuple, downscale_factor
    )


@cameras_router.get(
    path="/capture/bounding-box-2d",
    operation_id="capture_boundingbox_2d",
    responses={
        200: {
            "headers": INTRINSICS_RESPONSE_HEADER,
            "description": "Successfully fetched 2D bounding box data",
            "content": {
                "application/json": {},
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture 2D bounding boxes")
async def capture_boundingbox_2d(
    result_type: ImageCaptureResultOption,
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    object_class: list[str] = Query(
        None,
        description="Classes of objects to include in the 2D bounding box output. "
        "If not specified, returns all labeled instances.",
    ),
    resolution: ImageResolution = Depends(),
) -> BoundingBox2DCaptureResult:
    """
    Retrieves 2D bounding box data for specified object classes from the scene.
    Use the `set_semantic_label` endpoint to assign labels to scene entities.
    """
    object_class = object_class or ["all"]
    if result_type == "json":
        return BoundingBox2DCaptureResult(
            bounding_boxes=await camera_service.get_bounding_boxes(
                camera_path,
                box_type="2D",
                labels=object_class,
                resolution=resolution.tuple,
            ),
            camera_intrinsics=intrinsics_matrix(intrinsics),
            camera_distortion=lens_distortion(intrinsics),
        )

    return to_image_response(  # type: ignore[no-any-return]
        await camera_service.get_bounding_boxes_image(
            camera_path,
            box_type="2D",
            labels=object_class,
            resolution=resolution.tuple,
        ),
        result_type,
        headers=intrinsics,
    )


@cameras_router.get(
    path="/capture/bounding-box-3d",
    operation_id="capture_boundingbox_3d",
    response_model=BoundingBox3DCaptureResult,
    responses={
        200: {
            "headers": INTRINSICS_RESPONSE_HEADER,
            "description": "Successfully fetched 3D bounding box data",
            "content": {
                "application/json": {},
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture 3D bounding boxes")
async def capture_boundingbox_3d(
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    object_class: list[str] = Query(
        None,
        description="Classes of objects to include in the 3D bounding box output. If not specified, returns all labeled instances.",
    ),
    resolution: ImageResolution = Depends(),
    result_type: OptionalImageCaptureResultOption = "json",
) -> BoundingBox3DCaptureResult:
    """
    Retrieves 3D bounding box data for specified object classes from the scene.
    Use the `set_semantic_label` endpoint to assign labels to scene entities.

    - The json format carries the box extents and the transform that places
      them; the image formats draw the wireframes onto the captured frame.
    """
    object_class = object_class or ["all"]
    bbox_3ds = await camera_service.get_bounding_boxes(
        camera_path,
        box_type="3D",
        labels=object_class,
        resolution=resolution.tuple,
    )
    if result_type != "json":
        return to_image_response(  # type: ignore[no-any-return]
            await camera_service.get_bounding_boxes_image(
                camera_path,
                box_type="3D",
                labels=object_class,
                resolution=resolution.tuple,
            ),
            result_type,
            headers=intrinsics,
        )
    return BoundingBox3DCaptureResult(
        bounding_boxes=bbox_3ds,
        camera_intrinsics=intrinsics_matrix(intrinsics),
        camera_distortion=lens_distortion(intrinsics),
    )


@cameras_router.get(
    path="/capture/instance-segmentation",
    operation_id="capture_instance_segmentation",
    responses={
        200: {
            "headers": INTRINSICS_RESPONSE_HEADER,
            "description": "Successfully fetched instance segmentation data",
            "content": {
                "application/json": {},
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture instance segmentation data")
async def capture_instance_segmentation(
    result_type: ImageCaptureResultOption,
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    object_class: list[str] = Query(
        None,
        description="Classes of objects to include in segmentation. If not specified, returns all labeled instances.",
    ),
    resolution: ImageResolution = Depends(),
) -> InstanceSegmentationData:
    """
    Retrieves instance segmentation data for specified object classes, with each detected object uniquely identified.
    Use the `set_semantic_label` endpoint to assign labels to scene entities.
    """
    object_class = object_class or ["all"]
    if result_type == "json":
        return await camera_service.get_segmentation_data(
            camera_path,
            resolution.tuple,
            segmentation_type="instance",
            labels=object_class,
        )

    return to_image_response(  # type: ignore[no-any-return]
        await camera_service.get_segmentation_image(
            camera_path,
            resolution.tuple,
            segmentation_type="instance",
            labels=object_class,
        ),
        result_type,
        headers=intrinsics,
    )


@cameras_router.get(
    path="/capture/semantic-segmentation",
    operation_id="capture_semantic_segmentation",
    responses={
        200: {
            "headers": INTRINSICS_RESPONSE_HEADER,
            "description": "Successfully fetched semantic segmentation data",
            "content": {
                "image/png": {"schema": {"type": "string", "format": "binary"}},
                "image/jpeg": {"schema": {"type": "string", "format": "binary"}},
            },
        },
        **CAPTURE_ERROR_RESPONSES,
    },
)
@answers_capture_failures("Unable to capture semantic segmentation data")
async def capture_semantic_segmentation(
    result_type: ImageCaptureResultOption,
    camera_path: CameraPath,
    camera_service: CameraCaptureServiceDep,
    intrinsics: IntrinsicsHeaders,
    object_class: list[str] = Query(
        None,
        description="The class of the object for which the data is to be fetched. If no labels are set in the scene, all bounding boxes could be returned.",
    ),
    resolution: ImageResolution = Depends(),
) -> SemanticSegmentationData:
    """
    Retrieves semantic segmentation data for specified object classes, with each detected entity uniquely labeled.
    If no class is specified, data for all labeled objects in the scene is returned.

    Use the `set_semantic_label` endpoint to assign labels to scene entities.
    """
    object_class = object_class or ["all"]

    if result_type == "json":
        return await camera_service.get_segmentation_data(
            camera_path,
            resolution.tuple,
            segmentation_type="semantic",
            labels=object_class,
        )

    return to_image_response(  # type: ignore[no-any-return]
        await camera_service.get_segmentation_image(
            camera_path,
            resolution.tuple,
            segmentation_type="semantic",
            labels=object_class,
        ),
        result_type,
        headers=intrinsics,
    )
