"""Shared fixtures and test doubles for the NOVA dataset tests.

The payloads are golden fixtures shaped after the deployed API (NOVA 26.9.0-45 with the
dataset service 2.0.0, ``/api/v2/experimental/cells/{cell}/datasets``). Every pose states
its frame, its TCP and its posture; nothing is implied by a missing value. The
discriminator quirks they encode - a blending variant needs ``type`` *and*
``blending_name`` - are what the server actually enforces.

Kept as Python literals rather than data files, following ``test_fixtures.py``, so nothing
depends on non-``.py`` files being packaged with the extension.
"""

from __future__ import annotations

import copy
from typing import Optional

# Cell and host used by every fixture.
CELL = "cell"
HOST = "nova.example"
DATASET = "welding-cell"

MOTION_GROUP = "0@ur10e"
FRAME_ID = "mg-0-ur10e-base"
MOTION_GROUP_MODEL = "UniversalRobots_UR10e"

MOTION_GROUP_SETUP = {"motion_group_model": MOTION_GROUP_MODEL, "cycle_time": 4}

UNSPECIFIED = {"type": "unspecified"}


def frame_ref(frame_id):
    """The wire form of the frame a pose names: a dataset frame, or the world."""
    if frame_id:
        return {"type": "dataset_frame", "frame": frame_id}
    return {"type": "world"}


def specified(configuration):
    """*configuration* as the posture a pose states; ``unspecified`` without one."""
    if configuration is None:
        return dict(UNSPECIFIED)
    return {**configuration, "type": "specified"}


# -- frames ------------------------------------------------------------------
# Frames live inside the dataset and are written in the same request as the poses.

FRAME_ROBOT_BASE = {
    "frame": FRAME_ID,
    "name": "ur10e base (link_0) - 0@ur10e",
    "pose": {"position": [1000.0, 0.0, 500.0], "orientation": [0.0, 0.0, 0.0]},
    "dataset": DATASET,
}

FRAME_FIXTURE = {
    "frame": "fixture-a",
    "name": "Fixture A",
    "reference_frame": FRAME_ID,
    "pose": {"position": [100.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0]},
    "dataset": DATASET,
}

# -- poses -------------------------------------------------------------------
# Positions are millimetres and orientations rotation vectors in radians, matching
# `WSPose`. A four-digit position is the tell-tale that no metre conversion crept back in.

POSE_WORLD_FRAME = {
    "dataset_pose": "home",
    "dataset": DATASET,
    "name": "Home",
    "pose": {"position": [1200.0, 0.0, 850.0], "orientation": [0.0, 3.14, 0.0]},
    "frame": frame_ref(None),
    "tcp": "Flange",
    "kinematic_configuration": UNSPECIFIED,
}

POSE_IN_ROBOT_FRAME = {
    "dataset_pose": "approach",
    "dataset": DATASET,
    "name": "Approach",
    "description": "Above the fixture",
    "pose": {"position": [500.0, 200.0, 300.0], "orientation": [0.0, 1.57, 0.0]},
    "frame": frame_ref(FRAME_ID),
    "tcp": "torch",
    "kinematic_configuration": specified(
        {
            "kinematic_branch": {
                "shoulder_branch": "FRONT",
                "elbow_branch": "UP",
                "wrist_branch": "NO_FLIP",
            },
            "axis_ranges": [
                {"axis": 0, "range": {"lower_limit": -3.14, "upper_limit": 3.14}}
            ],
        }
    ),
}

POSE_WELD = {
    "dataset_pose": "weld",
    "dataset": DATASET,
    "name": "Weld",
    "pose": {"position": [600.0, 200.0, 300.0], "orientation": [0.0, 1.57, 0.0]},
    "frame": frame_ref(FRAME_ID),
    "tcp": "torch",
    "kinematic_configuration": UNSPECIFIED,
}

POSE_VIA = {
    "dataset_pose": "via",
    "dataset": DATASET,
    "name": "Via",
    "pose": {"position": [550.0, 250.0, 300.0], "orientation": [0.0, 1.57, 0.0]},
    "frame": frame_ref(FRAME_ID),
    "tcp": "torch",
    "kinematic_configuration": UNSPECIFIED,
}

# A pose authored by another tool: its metadata carries no `isaacsim/*` keys and has to
# survive a round trip untouched.
POSE_FOREIGN = {
    "dataset_pose": "authored-elsewhere",
    "dataset": DATASET,
    "name": "Authored elsewhere",
    "pose": {"position": [10.0, 20.0, 30.0], "orientation": [0.0, 0.0, 0.0]},
    "frame": frame_ref(None),
    "tcp": "Flange",
    "kinematic_configuration": UNSPECIFIED,
    "metadata": {"authored_by": "wandelbots-ui"},
}

# -- blending ----------------------------------------------------------------
# The server discriminates the union on `type` but each variant also carries its own
# `blending_name`. Both are required; sending only `blending_name` - which is all the
# generated model emits on its own - is rejected with a 422.

BLENDING_AUTO = {
    "type": "blending_auto",
    "blending_name": "BlendingAuto",
    "min_velocity_in_percent": 50,
}

# -- command routines --------------------------------------------------------

COMMAND_ROUTINE_SINGLE_TCP = {
    "command_routine": "weld-seam",
    "dataset": DATASET,
    "name": "Weld seam",
    "motion_group": {"type": "id", "id": MOTION_GROUP},
    "motion_group_setup": MOTION_GROUP_SETUP,
    "tcp": "tcp_torch",
    "start_joint_position": [0.0, -1.57, 1.57, 0.0, 1.57, 0.0],
    "default_motion_settings": {"blending": BLENDING_AUTO},
    "commands": [
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "approach"},
            "path_type": {"path_definition_name": "PathCartesianPTP"},
        },
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "weld"},
            "path_type": {"path_definition_name": "PathLine"},
            # An explicit null suppresses the inherited default rather than meaning
            # "unspecified"; the round trip has to preserve the difference.
            "motion_settings": {"blending": None},
        },
    ],
}

COMMAND_ROUTINE_ALL_PATH_TYPES = {
    "command_routine": "every-path-type",
    "dataset": DATASET,
    "name": "Every path type",
    "motion_group_setup": MOTION_GROUP_SETUP,
    "start_joint_position": [0.0] * 6,
    "commands": [
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "approach"},
            "path_type": {"path_definition_name": "PathCartesianPTP"},
        },
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "weld"},
            "path_type": {"path_definition_name": "PathLine"},
        },
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "weld"},
            "path_type": {
                "path_definition_name": "PathCircle",
                "via_pose": {"type": "local_pose", "dataset_pose": "via"},
            },
        },
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "weld"},
            "path_type": {
                "path_definition_name": "PathCubicSpline",
                "via_points": [
                    {
                        "pose": {"type": "local_pose", "dataset_pose": "via"},
                        "path_parameter": 0.5,
                    }
                ],
            },
        },
        {
            "type": "motion_command",
            "target": {"type": "joint_position", "joints": [0.1] * 6},
            "path_type": {"path_definition_name": "PathJointPTP"},
        },
        {
            "type": "motion_command",
            "target": {
                "type": "inline_pose",
                "pose": {"position": [1.0, 2.0, 3.0], "orientation": [0.0, 0.0, 0.0]},
                "frame": frame_ref(None),
                "tcp": "Flange",
                "kinematic_configuration": UNSPECIFIED,
            },
            "path_type": {
                "path_definition_name": "PathDirectionConstrainedCartesianPTP",
                "constraint": {
                    "constraint_name": "DirectionConstraint",
                    "world": [0.0, 0.0, 1.0],
                    "tcp": [0.0, 0.0, -1.0],
                    "tolerance": 1e-05,
                },
            },
        },
        {
            "type": "motion_command",
            "target": {
                "type": "dataset_pose",
                "cell": CELL,
                "dataset": "other-dataset",
                "dataset_pose": "pose-elsewhere",
            },
            "path_type": {
                "path_definition_name": "PathDirectionConstrainedJointPTP",
                "constraint": {
                    "constraint_name": "DirectionConstraint",
                    "world": [0.0, 0.0, 1.0],
                    "tcp": [0.0, 0.0, -1.0],
                    "tolerance": 1e-05,
                },
            },
        },
    ],
}

COMMAND_ROUTINE_COLLISION_FREE = {
    "command_routine": "collision-free-approach",
    "dataset": DATASET,
    "name": "Collision free approach",
    "motion_group_setup": MOTION_GROUP_SETUP,
    "start_joint_position": [0.0] * 6,
    "commands": [
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "approach"},
            "generator": {
                "algorithm": {
                    "type": "rrt_connect",
                    "algorithm_name": "RRTConnectAlgorithm",
                    "max_iterations": 10000,
                }
            },
        },
        {
            "type": "motion_command",
            "target": {"type": "local_pose", "dataset_pose": "weld"},
            "generator": {
                "algorithm": {
                    "type": "midpoint_insertion",
                    "algorithm_name": "MidpointInsertionAlgorithm",
                    "max_iterations": 1000,
                }
            },
        },
    ],
}

# Never produced by the extension. It exists to prove that an I/O-only routine - the one
# case where `motion_group_setup` is legitimately null - survives the import path.
COMMAND_ROUTINE_IO_ONLY = {
    "command_routine": "gripper-handshake",
    "dataset": DATASET,
    "name": "Gripper handshake",
    "motion_group_setup": None,
    "commands": [
        {
            "type": "set_io",
            "io_value": {"value_type": "boolean", "io": "gripper", "value": True},
            "io_origin": "CONTROLLER",
        },
        {
            "type": "wait_for_io",
            "condition": {
                "type": "condition",
                "io": {"value_type": "boolean", "io": "gripper_closed", "value": True},
                "comparator": "COMPARATOR_EQUALS",
            },
            "timeout_ms": 2000,
        },
        {
            "type": "pause_on_io",
            "condition": {
                "type": "condition",
                "io": {"value_type": "boolean", "io": "estop", "value": True},
                "comparator": "COMPARATOR_EQUALS",
            },
        },
        {"type": "wait_for_time", "duration_ms": 500},
        {
            "type": "marker",
            "name": "handshake_done",
            "payload": {"stage": 1},
            "at": {"type": "path_fraction", "value": 0.5},
        },
    ],
}

# -- datasets ----------------------------------------------------------------
# The list endpoint returns dataset metadata only; `revision` is server-assigned and is
# what replaces the client-side version bookkeeping the earlier draft carried.

DATASET_LIST = [
    {
        "dataset": DATASET,
        "name": "Welding cell",
        "revision": 2,
        "created_at": "2026-03-01T10:00:00Z",
        "updated_at": "2026-03-01T10:00:00Z",
    },
    {
        "dataset": "scratch-poses",
        "name": "Scratch poses",
        "revision": 1,
        "created_at": "2026-01-15T10:00:00Z",
        "updated_at": "2026-01-15T10:00:00Z",
    },
]

DATASET_REVISION_1 = {
    "dataset": DATASET,
    "name": "Welding cell",
    "revision": 1,
    "created_at": "2026-02-01T10:00:00Z",
    "updated_at": "2026-02-01T10:00:00Z",
}

DATASET_REVISION_2 = {
    "dataset": DATASET,
    "name": "Welding cell",
    "revision": 2,
    "created_at": "2026-03-01T10:00:00Z",
    "updated_at": "2026-03-01T10:00:00Z",
}

DATASET_REVISIONS = [DATASET_REVISION_1, DATASET_REVISION_2]

DATASET_FULL = {
    **DATASET_REVISION_2,
    "description": "Taught in Isaac Sim",
    "poses": [
        POSE_WORLD_FRAME,
        POSE_IN_ROBOT_FRAME,
        POSE_WELD,
        POSE_VIA,
        POSE_FOREIGN,
    ],
    "frames": [FRAME_ROBOT_BASE, FRAME_FIXTURE],
    "command_routines": [COMMAND_ROUTINE_SINGLE_TCP],
}

CREATE_DATASET_REQUEST = {
    "dataset": DATASET,
    "name": "Welding cell",
    "poses": [POSE_IN_ROBOT_FRAME, POSE_WELD],
    "frames": [FRAME_ROBOT_BASE],
    "command_routines": [COMMAND_ROUTINE_SINGLE_TCP],
}


def fixture(payload):
    """A deep copy, so a test mutating a fixture cannot leak into another test."""
    return copy.deepcopy(payload)


# -- planner configuration doubles -------------------------------------------
# `CommandRoutinePlannerConfig` / `PoseConfig` are taken duck-typed by the routine builder,
# so these stand in for them without importing the UI layer (which needs a running Kit).

DEFAULT_JOINTS = [0.0, -1.57, 1.57, 0.0, 1.57, 0.0]


class FakePoseConfig:
    """Stands in for ``ui.tool.command_routine_planner.command_routine_planner_store.PoseConfig``."""

    def __init__(
        self,
        prim_path: str,
        *,
        tcp_name: Optional[str] = None,
        motion_type: Optional[str] = None,
        selected_joint_config: Optional[list] = None,
        joint_configs: Optional[list] = None,
        selected_config_idx: int = 0,
        blending: Optional[dict] = None,
        limits_override: Optional[dict] = None,
        path_options=None,
        collision_setup: Optional[str] = None,
        collision_check: bool = True,
        payload_name: Optional[str] = None,
    ) -> None:
        self.prim_path = prim_path
        self.tcp_name = tcp_name
        self.motion_type = motion_type
        self.selected_joint_config = selected_joint_config
        self.joint_configs = joint_configs or []
        self.selected_config_idx = selected_config_idx
        self.blending = blending
        self.limits_override = limits_override
        self.path_options = path_options
        self.collision_setup = collision_setup
        self.collision_check = collision_check
        self.payload_name = payload_name


class FakePlannerConfig:
    """Stands in for ``CommandRoutinePlannerConfig``, with the planner's defaults."""

    def __init__(
        self,
        *,
        name: str = "Weld seam",
        tcp_name: Optional[str] = "tcp_torch",
        poses: Optional[list] = None,
        robot_prim_path: Optional[str] = "/World/ur10e",
        collision_setup: Optional[str] = None,
        global_blending: Optional[dict] = None,
        global_limits_override: Optional[dict] = None,
        auto_blending: bool = False,
        blending_min_velocity_percent: int = 50,
        plan_collision_free: bool = False,
        cf_step_size: float | None = None,
        cf_max_iterations: int = 10000,
    ) -> None:
        self.name = name
        self.tcp_name = tcp_name
        self.poses = list(poses or [])
        self.robot_prim_path = robot_prim_path
        self.collision_setup = collision_setup
        self.global_blending = global_blending
        self.global_limits_override = global_limits_override
        self.auto_blending = auto_blending
        self.blending_min_velocity_percent = blending_min_velocity_percent
        self.plan_collision_free = plan_collision_free
        self.cf_step_size = cf_step_size
        self.cf_max_iterations = cf_max_iterations
        self.tcp_velocity = 500.0
        self.tcp_acceleration = 2000.0
        self.payload_name = ""
        self.payload_mass = 0.0


def taught_poses(*specs) -> list:
    """Build a pose list where every pose has a joint configuration.

    Each spec is either a prim name or ``(prim_name, kwargs)``.
    """
    poses = []
    for spec in specs:
        name, kwargs = spec if isinstance(spec, tuple) else (spec, {})
        kwargs.setdefault("selected_joint_config", list(DEFAULT_JOINTS))
        poses.append(FakePoseConfig(f"/World/poses/{name}", **kwargs))
    return poses
