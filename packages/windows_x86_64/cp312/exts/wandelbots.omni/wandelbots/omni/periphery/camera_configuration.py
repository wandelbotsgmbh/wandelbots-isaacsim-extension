import io
import json
from typing import Literal, Optional, Annotated

import numpy as np
from PIL import Image, ImageDraw
from pydantic import BaseModel, Field, ConfigDict, model_validator

#: The twelve edges of a box, as index pairs into the eight corners produced
#: by `project_box_corners` (x minor, then y, then z).
BOX_EDGES = (
    (0, 1),
    (0, 2),
    (0, 4),
    (1, 3),
    (1, 5),
    (2, 3),
    (2, 6),
    (3, 7),
    (4, 5),
    (4, 6),
    (5, 7),
    (6, 7),
)


def draw_wireframe(
    draw: ImageDraw.ImageDraw,
    corners: list[tuple[float, float]],
    colour: tuple[int, ...],
) -> None:
    """Draw the twelve edges of a projected box, or nothing.

    `project_box_corners` answers an empty list for a box the camera cannot
    see properly. Drawing has to accept that rather than index into it: an
    IndexError here turns one awkward box into a 500 for the whole capture.
    """
    if not corners:
        return
    for first, second in BOX_EDGES:
        draw.line([corners[first], corners[second]], fill=colour, width=2)


def project_box_corners(
    bbox: tuple[float, float, float, float, float, float],
    local_to_world: np.ndarray,
    view: np.ndarray,
    projection: np.ndarray,
    resolution: tuple[int, int],
) -> list[tuple[float, float]]:
    """The eight corners of a 3D box, as pixel coordinates.

    `bbox` is the axis-aligned extent in the object's own frame and
    `local_to_world` places it, both in stage units - the same units the view
    matrix works in. Returns an empty list when any corner falls behind the
    camera: dividing by a negative w mirrors the box back into frame, which
    draws a convincing but wrong wireframe.

    Kept here rather than beside the drawing code so the arithmetic can be
    tested without Kit.
    """
    x_min, y_min, z_min, x_max, y_max, z_max = bbox
    corners = [
        np.array([x, y, z, 1.0])
        for x in (x_min, x_max)
        for y in (y_min, y_max)
        for z in (z_min, z_max)
    ]
    # Row-vector convention: USD puts the translation in the last ROW, so a
    # point multiplies from the left.
    world = [corner @ np.asarray(local_to_world) for corner in corners]
    camera = [point @ np.asarray(view) for point in world]
    clip = [point @ np.asarray(projection) for point in camera]

    if any(point[3] <= 0 for point in clip):
        return []

    width, height = resolution
    points = []
    for point in clip:
        ndc = point[:3] / point[3]
        points.append(((ndc[0] + 1) * width / 2, (1 - ndc[1]) * height / 2))
    return points


#: The formats a capture can be returned in, besides "json". PNG is lossless
#: and is what every existing caller gets; jpeg is a fraction of the size on a
#: rendered frame, which matters when the capture is polled rather than taken
#: once.
#: Said once: every capture result carries the matrix under the same name with
#: the same meaning, and a reader of one has read them all.
INTRINSICS_DESCRIPTION = (
    "3x3 camera intrinsics (K) matrix [[fx, 0, cx], [0, fy, cy], [0, 0, 1]] in "
    "pixels, computed for the requested capture resolution. Pixel (u, v) covers "
    "[u, u + 1) x [v, v + 1), so the centre of the top left pixel is at "
    "(0.5, 0.5); tools that put it at (0, 0), such as OpenCV, need cx - 0.5 and "
    "cy - 0.5. For a camera with an OpenCV lens model, K is that model's, scaled "
    "to the capture width, and the image is distorted as `camera_distortion` "
    "describes."
)

DISTORTION_DESCRIPTION = (
    "Lens distortion the image is rendered with. `model` is the camera's "
    "`omni:lensdistortion:model`, or 'none' for a camera without a lens "
    "distortion schema. 'opencvPinhole' carries OpenCV's coefficients "
    "[k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4], 'opencvFisheye' those of "
    "cv2.fisheye [k1, k2, k3, k4]; both apply to normalized image coordinates "
    "and do not change with the resolution. Any other model comes with no "
    "coefficients, and K is then computed from the camera's aperture and does "
    "not describe the image."
)

LENS_MODEL_NONE = "none"

#: The lens models that carry a pinhole K (fx, fy, cx, cy for an imageSize),
#: each with its coefficient attributes in the order OpenCV takes them.
OPENCV_LENS_COEFFICIENTS: dict[str, tuple[str, ...]] = {
    "opencvPinhole": (
        "k1",
        "k2",
        "p1",
        "p2",
        "k3",
        "k4",
        "k5",
        "k6",
        "s1",
        "s2",
        "s3",
        "s4",
    ),
    "opencvFisheye": ("k1", "k2", "k3", "k4"),
}


class LensDistortion(BaseModel):
    model: str = Field(
        ...,
        description="The camera's lens distortion model, or 'none'.",
    )
    coefficients: list[float] = Field(
        ...,
        description="Distortion coefficients in OpenCV's order for the model.",
    )

    model_config = ConfigDict(title="Lens Distortion")


def lens_model_intrinsics(
    focal_lengths: tuple[float, float],
    principal_point: tuple[float, float],
    image_size: tuple[int, int],
    resolution: tuple[int, int],
) -> list[list[float]]:
    """K of an OpenCV lens model for a capture of `resolution`.

    The lens model's values belong to its own `image_size`. The renderer scales
    them by the capture width and cuts or adds rows equally at top and bottom,
    so a 640x480 lens captured at 640x360 keeps fx and moves cy up by 60.
    """
    width, height = resolution
    lens_width, lens_height = image_size
    scale = width / lens_width
    fx = focal_lengths[0] * scale
    fy = focal_lengths[1] * scale
    cx = width / 2.0 + (principal_point[0] - lens_width / 2.0) * scale
    cy = height / 2.0 + (principal_point[1] - lens_height / 2.0) * scale
    return [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]]


#: Name of the response header every camera capture answers with. A capture may
#: return PNG or JPEG bytes, and the colour capture has no json form at all, so
#: the matrix cannot live in a response model the way it does on the depth
#: capture. A header carries it whatever the content type is.
CAMERA_INTRINSICS_HEADER = "X-Camera-Intrinsics"

#: Sent next to the intrinsics header, for the same reason.
CAMERA_DISTORTION_HEADER = "X-Camera-Distortion"


def intrinsics_header_value(matrix: list[list[float]]) -> str:
    """The 3x3 K matrix as the header value, compact and on one line.

    A header value carrying a newline truncates the response, so the separators
    are explicit rather than left to json's defaults.
    """
    return json.dumps(matrix, separators=(",", ":"))


def distortion_header_value(distortion: LensDistortion) -> str:
    """The distortion as the header value: compact JSON on one line."""
    return distortion.model_dump_json()


IMAGE_RESULT_TYPES = ("rgb_png", "jpeg")

ImageResultType = Literal["rgb_png", "jpeg"]

_MEDIA_TYPES = {"rgb_png": "image/png", "jpeg": "image/jpeg"}


def encode_image(image: Image.Image, result_type: str) -> tuple[bytes, str]:
    """Encode a captured frame, returning the bytes and their media type.

    Kept here rather than in the router so it can be tested without Kit.
    """
    if result_type not in _MEDIA_TYPES:
        raise ValueError(
            f"{result_type!r} is not an image format; expected one of {IMAGE_RESULT_TYPES}"
        )
    buffer = io.BytesIO()
    if result_type == "jpeg":
        # The annotators hand back RGBA and jpeg has nowhere to put the alpha
        # channel, so it is dropped rather than letting PIL raise.
        image.convert("RGB").save(buffer, format="JPEG", quality=90)
    else:
        image.save(buffer, format="PNG")
    return buffer.getvalue(), _MEDIA_TYPES[result_type]


#: Media type of the binary depth and normals capture: a NumPy .npy file. It
#: names its own dtype and shape, so numpy.load reads it with no other input.
NPY_MEDIA_TYPE = "application/x-npy"

#: Sent with a binary depth capture. The json form names its unit in the body;
#: a .npy file has nowhere to put it.
DEPTH_UNIT_HEADER = "X-Depth-Unit"


def encode_npy(values: np.ndarray) -> bytes:
    """The array as a .npy file of little-endian float32.

    float32 is the precision the annotators render at, and half the bytes of
    the float64 the json path computes in.
    """
    buffer = io.BytesIO()
    np.save(buffer, np.ascontiguousarray(values, dtype="<f4"), allow_pickle=False)
    return buffer.getvalue()


#: Frame normals are returned in: the world, or the camera with the axes of
#: that name (see CAMERA_AXES in datatypes).
NormalsFrame = Literal["world", "isaac", "usd", "opencv"]

NORMALS_FRAME_DESCRIPTION = (
    "Frame the normals are expressed in. 'world' is the stage's world frame. "
    "'isaac', 'usd' and 'opencv' are the camera's frame with those axes: isaac "
    "+X forward and +Z up, usd -Z forward and +Y up, opencv +Z forward, +Y down "
    "and +X right."
)

#: The outputs one capture can return together, and the annotator behind each.
CaptureOutput = Literal["color", "depth", "normals"]
CAPTURE_OUTPUT_ANNOTATORS: dict[str, "SYNTHETIC_DATA_CAPTURE_TYPES"] = {
    "color": "LdrColor",
    "depth": "distance_to_camera",
    "normals": "normals",
}

#: Media type of a capture with several outputs: a NumPy .npz archive, one
#: array per output, which numpy.load opens like a dict.
NPZ_MEDIA_TYPE = "application/x-npz"


def encode_npz(arrays: dict[str, np.ndarray]) -> bytes:
    """The arrays as an uncompressed .npz archive, one entry per name.

    Floating point arrays are written as little-endian float32, the same as
    encode_npy; integer arrays such as colour keep their dtype. Uncompressed,
    because compressing 60 MB of float noise costs seconds and saves little.
    """
    entries = {name: _wire_array(np.asarray(values)) for name, values in arrays.items()}
    buffer = io.BytesIO()
    np.savez(buffer, **entries)
    return buffer.getvalue()


def _wire_array(values: np.ndarray) -> np.ndarray:
    if np.issubdtype(values.dtype, np.floating):
        return np.ascontiguousarray(values, dtype="<f4")
    return np.ascontiguousarray(values)


# ------------------------- datatypes for camera -------------------------
class BaseCameraParams(BaseModel):
    camera_model: Literal["pinhole", "fisheyePolynomial"] = Field(
        "pinhole",
        description="Camera model type, such as 'pinhole' or 'fisheyePolynomial'",
    )
    resolution: Annotated[list[int], Field(min_length=2, max_length=2)] = Field(
        [1280, 720], description="Resolution of the rendered product [width, height]"
    )
    focal_length: Optional[float] = Field(
        None, description="Focal length of the camera in scene units"
    )
    horizontal_aperture: Optional[float] = Field(
        None, description="Horizontal aperture of the camera"
    )
    vertical_aperture: Optional[float] = Field(
        None, description="Vertical aperture of the camera"
    )
    focus_distance: Optional[float] = Field(
        None, description="Focus distance of the camera in scene units"
    )
    f_stop: Optional[float] = Field(
        None, description="F-Stop value of the camera, affecting depth of field"
    )
    clipping_range: Optional[
        Annotated[list[float], Field(min_length=2, max_length=2)]
    ] = Field(
        None,
        description="Near and far clipping plane distances [near, far]",
    )


class BaseFisheyeParams(BaseModel):
    nominal_width: Optional[float] = Field(
        None, description="Nominal width of the fisheye lens"
    )
    nominal_height: Optional[float] = Field(
        None, description="Nominal height of the fisheye lens"
    )
    optical_centre_x: Optional[float] = Field(
        None, description="Optical centre x of the fisheye lens"
    )
    optical_centre_y: Optional[float] = Field(
        None, description="Optical centre y of the fisheye lens"
    )
    fisheye_max_fov: float = Field(
        170,
        description="Maximum field of view for the fisheye lens (in degrees)",
        alias="diagonal_fov",
    )
    fisheye_polynomial: Annotated[list[float], Field(min_length=5, max_length=5)] = (
        Field(
            [0.005, 0, 0, 0, 0],
            description="Polynomial coefficients for fisheye distortion correction",
            alias="distortion_coefficients",
        )
    )


class CameraParams(BaseCameraParams):
    fisheye_properties: Optional[BaseFisheyeParams] = Field(
        None,
        description="Fisheye specific parameters, required if camera_model is 'fisheyePolynomial'",
    )

    camera_intrinsics: list[list[float]] = Field(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        description="Matrix with camera intrinsics",
    )
    camera_projection: list[list[float]] = Field(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        description="Projection matrix",
    )
    camera_view_transform: list[list[float]] = Field(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        description="View transfrom matrix",
    )

    @model_validator(mode="after")
    def validate_fisheye_properties(self):
        if self.camera_model == "fisheyePolynomial" and self.fisheye_properties is None:
            raise ValueError(
                "fisheye_properties is required when camera_model is 'fisheyePolynomial'"
            )
        return self


class VirtualCameraConfiguration(BaseModel):
    identifier: str = Field(
        ..., description="Unique identifier for the camera", frozen=True
    )
    prim_path: str = Field(
        ..., description="Path to the USD prim representing the camera"
    )
    camera_params: CameraParams = Field(
        ...,
        description="Camera parameters for the configurable camera. If None is given, then default parameters from the scene are used",
    )


# Depth is the only value here that carries a length unit; the intrinsics are
# pixels either way. Naming the unit in the request and echoing it in the answer
# keeps the next caller who wants metres from needing a new contract.
DepthUnit = Literal["mm", "m"]
DEPTH_UNIT_FROM_MILLIMETRES: dict[str, float] = {"mm": 1.0, "m": 0.001}


# Both dimensions are pinned, so a generated client gets a 3x3 matrix rather
# than three rows of arbitrary length.
IntrinsicsRow = Annotated[list[float], Field(min_length=3, max_length=3)]
IntrinsicsMatrix = Annotated[list[IntrinsicsRow], Field(min_length=3, max_length=3)]


class DepthCaptureResult(BaseModel):
    depth: list[list[float]] = Field(
        ...,
        description="Per-pixel Euclidean range (distance from the camera to the "
        "surface along the viewing ray), in the unit named by `unit`. Pixels "
        "without geometry (infinite range) are returned as 0.0.",
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)
    unit: DepthUnit = Field(
        "mm",
        description="Length unit the depth values are expressed in.",
    )

    model_config = ConfigDict(title="Depth Capture Result")


class PointCloud(BaseModel):
    points: list[list[float]] = Field(
        ..., description="List of 3D points in world coordinates"
    )
    colors: list[list[float]] = Field(
        ..., description="List of RGB colors for each point"
    )
    normals: list[list[float]] = Field(
        ..., description="List of surface normals for each point"
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)

    model_config = ConfigDict(title="Point Cloud")


class BoundingBox2D(BaseModel):
    label: str = Field(..., description="Class label for the detected object")
    bbox: Annotated[list[float], Field(min_length=4, max_length=4)] = Field(
        ..., description="Bounding box coordinates [x_min, y_min, x_max, y_max]"
    )
    prim_path: str = Field(
        ..., description="Path to the USD prim of the detected object"
    )
    semantic_id: int = Field(..., description="Semantic ID of the detected object")

    model_config = ConfigDict(title="2D Bounding Box")


class BoundingBox3D(BaseModel):
    label: str = Field(..., description="Class label for the detected object")
    bbox: Annotated[list[float], Field(min_length=6, max_length=6)] = Field(
        ...,
        description="Bounding box coordinates [x_min, y_min, z_min, x_max, y_max, z_max]",
    )
    prim_path: str = Field(
        ..., description="Path to the USD prim of the detected object"
    )
    semantic_id: int = Field(..., description="Semantic ID of the detected object")
    transform: Annotated[list[list[float]], Field(min_length=4, max_length=4)] = Field(
        ..., description="4x4 transformation matrix. Translation always uses mm"
    )

    model_config = ConfigDict(title="3D Bounding Box")


class InstanceSegmentationInfo(BaseModel):
    id_to_labels: dict[str, dict[str, str]] = Field(
        ..., description="Mapping of instance IDs to their class labels"
    )


class SemanticSegmentationInfo(BaseModel):
    id_to_labels: dict[str, dict[str, str]] = Field(
        ..., description="Mapping of semantic IDs to their class labels and attributes"
    )


class InstanceSegmentationData(BaseModel):
    data: list[list[int]] = Field(..., description="Pixel-to-label array")
    info: InstanceSegmentationInfo = Field(
        ..., description="Instance segmentation metadata"
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)


class SemanticSegmentationData(BaseModel):
    data: list[list[int]] = Field(..., description="Pixel-to-label array")
    info: SemanticSegmentationInfo = Field(
        ..., description="Semantic segmentation metadata"
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)


class NormalsCaptureResult(BaseModel):
    """Surface normals and the matrix needed to interpret them."""

    normals: list[list[list[float]]] = Field(
        ...,
        description="Per-pixel surface normal. Pixels without geometry carry no "
        "normal and are returned as 0.0, since JSON cannot represent the "
        "non-finite value the annotator puts there.",
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)


class CameraIntrinsicsResult(BaseModel):
    """What a capture at this resolution would be rendered with."""

    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)
    width: int = Field(..., description="Width in px the intrinsics are for")
    height: int = Field(..., description="Height in px the intrinsics are for")


class BoundingBox2DCaptureResult(BaseModel):
    """Pixel-space boxes and the matrix they were measured with."""

    bounding_boxes: list[BoundingBox2D] = Field(
        ..., description="One entry per labelled object in view."
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)


class BoundingBox3DCaptureResult(BaseModel):
    """Oriented boxes and the matrix that projects them."""

    bounding_boxes: list[BoundingBox3D] = Field(
        ..., description="One entry per labelled object in view."
    )
    camera_intrinsics: IntrinsicsMatrix = Field(..., description=INTRINSICS_DESCRIPTION)
    camera_distortion: LensDistortion = Field(..., description=DISTORTION_DESCRIPTION)


SYNTHETIC_DATA_CAPTURE_TYPES = Literal[
    "LdrColor",
    "normals",
    "distance_to_camera",
    "pointcloud",
    "bounding_box_2d_tight",
    "bounding_box_3d",
    "instance_segmentation",
    "semantic_segmentation",
]
