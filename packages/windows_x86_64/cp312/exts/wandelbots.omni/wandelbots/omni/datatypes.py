import pathlib
from enum import Enum
from typing import Literal, Union
from pydantic import BaseModel, Field
from wandelbots.omni.nova_sdk import DEFAULT_PROVIDER_ID
import wandelbots_api_client.v2.models as nova_models


class UsdStageModel(BaseModel):
    uri: str = Field(..., title="USD stage to open", description="USD Stage to open")


class JointPositions(BaseModel):
    positions: list[float] = Field(
        [0, 0, 0, 0, 0, 0], description="Positions of each joint"
    )


class WSPose(BaseModel):
    pose: list[float] = Field(
        [0, 0, 0, 0, 0, 0],
        min_length=6,
        max_length=6,
        description="Pose in rotation vector format (WS)",
    )

    def to_nova_pose(self) -> nova_models.Pose:
        return nova_models.Pose(
            position=self.pose[:3],
            orientation=self.pose[3:],
        )

    @classmethod
    def from_nova_pose(cls, pose: nova_models.Pose) -> "WSPose":
        """Exact inverse of :meth:`to_nova_pose`.

        Both representations are millimetres plus a rotation vector in radians, so no
        scaling happens in either direction. ``position`` and ``orientation`` are
        optional on the NOVA model, so an absent component becomes zero.
        """
        return cls(
            pose=list(pose.position or [0.0, 0.0, 0.0])
            + list(pose.orientation or [0.0, 0.0, 0.0])
        )

    def __str__(self):
        return "(" + ", ".join([f"{round(x, 3)}" for x in self.pose]) + ")"


class QuatPose(BaseModel):
    pose: list[float] = Field(
        [0, 0, 0, 1, 0, 0, 0],
        min_length=7,
        max_length=7,
        description="Pose in quaternion vector format (WS)",
    )

    def __str__(self):
        return "(" + ", ".join([f"{round(x, 3)}" for x in self.pose]) + ")"


class Auth0Credentials(BaseModel):
    id: str = Field(
        DEFAULT_PROVIDER_ID,
        description="Provide the id to find the matching Auth0 auth configuration.",
    )
    access_token: str = Field(
        ...,
        description="Provide the access token obtained for authentication",
    )


class EntraIDCredentials(BaseModel):
    id: str = Field(
        description="Provide the id to find the matching Entra ID auth configuration.",
    )
    access_token: str = Field(
        ...,
        description="Provide the access token obtained for authentication",
    )


class CustomPrimData(BaseModel):
    category: str
    type: str


class RelativePoseMode(str, Enum):
    NORMAL = "normal"
    INVERSE_FIRST = "inverse_first"
    INVERSE_SECOND = "inverse_second"
    INVERSE_BOTH = "inverse_both"


class GhostObjectSource(BaseModel):
    name: str
    prim_path: str


class TCPSource(BaseModel):
    name: str
    prim_path: str
    value: WSPose


class PosePrimKind(str, Enum):
    GHOST_OBJECT = "ghost_object"
    MARKER = "marker"


class PosePrim(BaseModel):
    """A prim the robot can be taught to reach: a ghost object or a pose marker.

    ``pose`` is relative to the robot the prim belongs to unless the reader asked
    for another reference prim, and is the world pose when no robot is linked.
    """

    name: str
    prim_path: str
    kind: PosePrimKind
    robot_prim_path: str | None
    pose: WSPose
    tcp_name: str | None = None
    preferred_joint_values: list[float] | None = None
    # Serialized NOVA KinematicConfiguration (branch and axis turn windows).
    preferred_kinematic_configuration: dict | None = None


class GhostObject(PosePrim):
    kind: PosePrimKind = PosePrimKind.GHOST_OBJECT


Pose = Union[WSPose, QuatPose]

STAGE_UNITS = Literal["mm", "cm", "m"]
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

COORDINATE_SYSTEM = Literal["world", "local"]
ROTATION_TYPES = Literal["cartesian", "quaternions"]

#: Axes a camera's pose is expressed in. isaac: +X forward, +Z up, the way
#: Isaac Sim's Camera reports it. usd: -Z forward, +Y up, the camera prim's own
#: transform. opencv: +Z forward, +Y down, +X right.
CAMERA_AXES = Literal["isaac", "usd", "opencv"]

#: Isaac Sim's Camera names the same axes world, usd and ros.
ISAAC_CAMERA_AXES: dict[str, str] = {"isaac": "world", "usd": "usd", "opencv": "ros"}

PROJECT_MDL_DIR = pathlib.Path(".wandelbots", "mdl")

GHOST_MATERIAL_MDL_EXT_FILE = pathlib.Path(__file__).parent.joinpath(
    "assets", "wb_ghost.mdl"
)
GHOST_MATERIAL_MDL_PROJECT_FILE = pathlib.Path(PROJECT_MDL_DIR, "wb_ghost.mdl")


SHADER_IDENTIFIER = "GhostTeaching"

GIZMO_USD_FILE = str(pathlib.Path(__file__).parent.joinpath("assets", "gizmo.usd"))
