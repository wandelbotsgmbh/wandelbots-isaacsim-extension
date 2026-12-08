"""The properties of a command routine prim and its command prims, by name.

A routine is a prim with plain typed properties in the ``wandelbots:nova:`` namespace
and one child prim per command. Structured values, such as an IO condition tree or a
collision setup, sit in the prim's customData as nested USD dictionaries under a key
of the same namespace. The properties are not part of a compiled schema yet, so USD
knows them only as authored properties. Kept apart from the planner, so the Property
window can recognise a routine without loading it.

How a value is written:
- A routine value is always authored. For a limit, a cycle time or a step size,
  0 stands for "not set": none of them can be 0 in use.
- An optional value that may be 0 (a blending percentage), a per-command override
  and a direction constraint are authored only when set. An override that is not
  authored means the command uses the routine default.
- A structured value in customData is authored only when set.
"""

from __future__ import annotations

from pxr import Sdf, Usd

from wandelbots.omni.usd.nova_scope import NOVA_SCOPE_PATH

NAMESPACE = "wandelbots:nova:"

#: The prim type of a routine and of a command. A typed WandelbotsNOVACommandRoutine
#: schema comes later with the wandelbots.usd schema extension; switch it here.
ROUTINE_TYPE_NAME = "Scope"
COMMAND_TYPE_NAME = "Scope"
ROUTINE_KIND = "commandRoutine"
#: The stored form this build writes. A routine with a higher version is read-only.
SCHEMA_VERSION = 1
#: Where new routines go, from the stage root.
ROUTINES_ROOT_PATH = NOVA_SCOPE_PATH.AppendChild("CommandRoutines")
#: Where version 2.90 put new routines; a stage that has them gets them moved.
LEGACY_ROUTINES_ROOT_PATH = Sdf.Path("/WandelbotsNova/CommandRoutines")
#: Command prims are named Command_0010, Command_0020, ...; the name is a label only,
#: the order is the order of the commands relationship.
COMMAND_NAME_PREFIX = "Command_"
COMMAND_NAME_STEP = 10

# Routine attributes. The free-text name is the prim's displayName metadata.
KIND_ATTRIBUTE = NAMESPACE + "kind"
SCHEMA_VERSION_ATTRIBUTE = NAMESPACE + "schemaVersion"
ROUTINE_ID_ATTRIBUTE = NAMESPACE + "routineId"
DESCRIPTION_ATTRIBUTE = NAMESPACE + "description"
COLLISION_SETUP_ATTRIBUTE = NAMESPACE + "collisionSetup"
PAYLOAD_ATTRIBUTE = NAMESPACE + "payload"
START_JOINT_POSITION_ATTRIBUTE = NAMESPACE + "startJointPositionRadians"
TORQUE_LIMITS_ATTRIBUTE = NAMESPACE + "torqueLimitsNewtonMeters"
SINGULARITY_HANDLING_ATTRIBUTE = NAMESPACE + "singularityHandling"
CYCLE_TIME_ATTRIBUTE = NAMESPACE + "cycleTimeMilliseconds"
COLLISION_FREE_MAX_ITERATIONS_ATTRIBUTE = NAMESPACE + "collisionFreeMaxIterations"
#: In joint space; the unit is whatever NOVA's RRT-Connect step size uses.
COLLISION_FREE_STEP_SIZE_ATTRIBUTE = NAMESPACE + "collisionFreeStepSize"
MOUNTING_OFFSET_ATTRIBUTE = NAMESPACE + "mountingOffsetMillimeters"
#: Extrinsic XYZ.
MOUNTING_ROTATION_ATTRIBUTE = NAMESPACE + "mountingRotationDegrees"
FORMER_NAMES_ATTRIBUTE = NAMESPACE + "formerNames"
DEFAULT_PATH_TYPE_ATTRIBUTE = NAMESPACE + "defaults:pathType"
DEFAULT_BLENDING_ATTRIBUTE = NAMESPACE + "defaults:blending"
DEFAULT_BLENDING_RADIUS_ATTRIBUTE = NAMESPACE + "defaults:blendingRadiusMillimeters"
DEFAULT_BLENDING_MINIMUM_VELOCITY_ATTRIBUTE = (
    NAMESPACE + "defaults:blendingMinimumVelocityPercent"
)
DEFAULT_BLENDING_ZONE_ATTRIBUTE = NAMESPACE + "defaults:blendingZonePercent"
DEFAULT_TCP_VELOCITY_ATTRIBUTE = NAMESPACE + "defaults:tcpVelocityMillimetersPerSecond"
DEFAULT_TCP_ACCELERATION_ATTRIBUTE = (
    NAMESPACE + "defaults:tcpAccelerationMillimetersPerSecondSquared"
)
DEFAULT_TCP_ORIENTATION_VELOCITY_ATTRIBUTE = (
    NAMESPACE + "defaults:tcpOrientationVelocityRadiansPerSecond"
)
DEFAULT_TCP_ORIENTATION_ACCELERATION_ATTRIBUTE = (
    NAMESPACE + "defaults:tcpOrientationAccelerationRadiansPerSecondSquared"
)
DEFAULT_JOINT_VELOCITY_SCALE_ATTRIBUTE = NAMESPACE + "defaults:jointVelocityScale"
DEFAULT_COLLISION_FREE_ATTRIBUTE = NAMESPACE + "defaults:collisionFree"

# What the routine was last published to NOVA as. Read-only in the Property window.
PUBLISHED_DATASET_ATTRIBUTE = NAMESPACE + "published:dataset"
PUBLISHED_REVISION_ATTRIBUTE = NAMESPACE + "published:revision"
PUBLISHED_ROUTINE_ID_ATTRIBUTE = NAMESPACE + "published:routineId"
PUBLISHED_FINGERPRINT_ATTRIBUTE = NAMESPACE + "published:fingerprint"
PUBLISHED_SOURCE_PATH_ATTRIBUTE = NAMESPACE + "published:sourcePath"
PUBLISHED_ATTRIBUTES = (
    PUBLISHED_DATASET_ATTRIBUTE,
    PUBLISHED_REVISION_ATTRIBUTE,
    PUBLISHED_ROUTINE_ID_ATTRIBUTE,
    PUBLISHED_FINGERPRINT_ATTRIBUTE,
    PUBLISHED_SOURCE_PATH_ATTRIBUTE,
)

# Routine relationships.
#: One robot per routine; the writer authors exactly one target.
MOTION_GROUP_RELATIONSHIP = NAMESPACE + "motionGroup"
#: On a routine, empty means the flange. On a command, an override of the routine's.
TCP_RELATIONSHIP = NAMESPACE + "tcp"
REFERENCE_FRAME_RELATIONSHIP = NAMESPACE + "referenceFrame"
#: The run order of the commands is the target order.
COMMANDS_RELATIONSHIP = NAMESPACE + "commands"

# Command attributes and relationships.
COMMAND_TYPE_ATTRIBUTE = NAMESPACE + "command:type"
INTENT_ATTRIBUTE = NAMESPACE + "intent"
ENABLED_ATTRIBUTE = NAMESPACE + "enabled"
TARGET_RELATIONSHIP = NAMESPACE + "target"
#: The via pose of a circle, the control poses of a spline in order.
VIA_RELATIONSHIP = NAMESPACE + "via"
TARGET_JOINT_POSITION_ATTRIBUTE = NAMESPACE + "targetJointPositionRadians"
SPLINE_PARAMETERS_ATTRIBUTE = NAMESPACE + "splineControlPathParameters"
#: A ptp or jointPtp that keeps the direction constraint below.
DIRECTION_CONSTRAINED_ATTRIBUTE = NAMESPACE + "directionConstrained"
DIRECTION_WORLD_ATTRIBUTE = NAMESPACE + "directionConstraint:worldDirection"
DIRECTION_TCP_ATTRIBUTE = NAMESPACE + "directionConstraint:tcpDirection"
DIRECTION_TOLERANCE_ATTRIBUTE = NAMESPACE + "directionConstraint:toleranceDegrees"
CONSTRAINED_ORIENTATION_ATTRIBUTE = NAMESPACE + "constrainedOrientationDegrees"
PIN_KINEMATIC_BRANCH_ATTRIBUTE = NAMESPACE + "pinKinematicBranch"
COMMAND_COLLISION_SETUP_ATTRIBUTE = NAMESPACE + "collisionSetup"
COMMAND_PAYLOAD_ATTRIBUTE = NAMESPACE + "payload"
BLENDING_ATTRIBUTE = NAMESPACE + "blending"
BLENDING_RADIUS_ATTRIBUTE = NAMESPACE + "blendingRadiusMillimeters"
BLENDING_MINIMUM_VELOCITY_ATTRIBUTE = NAMESPACE + "blendingMinimumVelocityPercent"
BLENDING_ZONE_ATTRIBUTE = NAMESPACE + "blendingZonePercent"
TCP_VELOCITY_ATTRIBUTE = NAMESPACE + "tcpVelocityMillimetersPerSecond"
TCP_ACCELERATION_ATTRIBUTE = NAMESPACE + "tcpAccelerationMillimetersPerSecondSquared"
TCP_JERK_ATTRIBUTE = NAMESPACE + "tcpJerkMillimetersPerSecondCubed"
TCP_ORIENTATION_VELOCITY_ATTRIBUTE = (
    NAMESPACE + "tcpOrientationVelocityRadiansPerSecond"
)
TCP_ORIENTATION_ACCELERATION_ATTRIBUTE = (
    NAMESPACE + "tcpOrientationAccelerationRadiansPerSecondSquared"
)
TCP_ORIENTATION_JERK_ATTRIBUTE = NAMESPACE + "tcpOrientationJerkRadiansPerSecondCubed"
JOINT_VELOCITY_LIMITS_ATTRIBUTE = NAMESPACE + "jointVelocityLimitsRadiansPerSecond"
JOINT_ACCELERATION_LIMITS_ATTRIBUTE = (
    NAMESPACE + "jointAccelerationLimitsRadiansPerSecondSquared"
)
JOINT_JERK_LIMITS_ATTRIBUTE = NAMESPACE + "jointJerkLimitsRadiansPerSecondCubed"
JOINT_VELOCITY_SCALE_ATTRIBUTE = NAMESPACE + "jointVelocityScale"
COLLISION_FREE_ATTRIBUTE = NAMESPACE + "collisionFree"
IO_NAME_ATTRIBUTE = NAMESPACE + "io:name"
IO_VALUE_TYPE_ATTRIBUTE = NAMESPACE + "io:valueType"
IO_BOOL_VALUE_ATTRIBUTE = NAMESPACE + "io:boolValue"
IO_INT_VALUE_ATTRIBUTE = NAMESPACE + "io:intValue"
IO_FLOAT_VALUE_ATTRIBUTE = NAMESPACE + "io:floatValue"
IO_ORIGIN_ATTRIBUTE = NAMESPACE + "io:origin"
IO_TIMEOUT_ATTRIBUTE = NAMESPACE + "io:timeoutMilliseconds"
# Where along the motion an IO command fires, as NOVA's overlay trigger.
IO_AT_KIND_ATTRIBUTE = NAMESPACE + "io:atKind"
IO_AT_REFERENCE_ATTRIBUTE = NAMESPACE + "io:atReference"
IO_AT_DISTANCE_ATTRIBUTE = NAMESPACE + "io:atDistanceMillimeters"
#: 0 <= fraction < 1.
IO_AT_PATH_FRACTION_ATTRIBUTE = NAMESPACE + "io:atPathFraction"
IO_AT_TIME_ATTRIBUTE = NAMESPACE + "io:atTimeSeconds"
WAIT_DURATION_ATTRIBUTE = NAMESPACE + "wait:durationMilliseconds"
MARKER_NAME_ATTRIBUTE = NAMESPACE + "marker:name"
IO_VALUE_ATTRIBUTES = {
    "bool": IO_BOOL_VALUE_ATTRIBUTE,
    "int": IO_INT_VALUE_ATTRIBUTE,
    "float": IO_FLOAT_VALUE_ATTRIBUTE,
}

# customData keys, each holding a nested dictionary.
#: The condition of a waitForIo or pauseOnIo: one of {"condition": {...}},
#: {"all_of": [...]}, {"any_of": [...]}, {"not": {...}}.
IO_CONDITION_KEY = NAMESPACE + "ioCondition"
MARKER_PAYLOAD_KEY = NAMESPACE + "markerPayload"
#: Free metadata of a routine or a command; kept by every write, not read yet.
METADATA_KEY = NAMESPACE + "metadata"
ROUTINE_COLLISION_SETUP_KEY = NAMESPACE + "routineCollisionSetup"
SEGMENT_COLLISION_SETUPS_KEY = NAMESPACE + "segmentCollisionSetups"
ROUTINE_PAYLOAD_KEY = NAMESPACE + "routinePayload"

#: Command properties a write removes when the command no longer has them. Any other
#: property stays, so what a newer build added survives.
COMMAND_OPTIONAL_PROPERTIES = frozenset(
    {
        BLENDING_ATTRIBUTE,
        BLENDING_RADIUS_ATTRIBUTE,
        BLENDING_MINIMUM_VELOCITY_ATTRIBUTE,
        BLENDING_ZONE_ATTRIBUTE,
        TCP_VELOCITY_ATTRIBUTE,
        TCP_ACCELERATION_ATTRIBUTE,
        TCP_JERK_ATTRIBUTE,
        TCP_ORIENTATION_VELOCITY_ATTRIBUTE,
        TCP_ORIENTATION_ACCELERATION_ATTRIBUTE,
        TCP_ORIENTATION_JERK_ATTRIBUTE,
        JOINT_VELOCITY_LIMITS_ATTRIBUTE,
        JOINT_ACCELERATION_LIMITS_ATTRIBUTE,
        JOINT_JERK_LIMITS_ATTRIBUTE,
        JOINT_VELOCITY_SCALE_ATTRIBUTE,
        COLLISION_FREE_ATTRIBUTE,
        COMMAND_COLLISION_SETUP_ATTRIBUTE,
        COMMAND_PAYLOAD_ATTRIBUTE,
        DIRECTION_CONSTRAINED_ATTRIBUTE,
        DIRECTION_WORLD_ATTRIBUTE,
        DIRECTION_TCP_ATTRIBUTE,
        DIRECTION_TOLERANCE_ATTRIBUTE,
        CONSTRAINED_ORIENTATION_ATTRIBUTE,
        PIN_KINEMATIC_BRANCH_ATTRIBUTE,
        SPLINE_PARAMETERS_ATTRIBUTE,
        TARGET_JOINT_POSITION_ATTRIBUTE,
        TARGET_RELATIONSHIP,
        VIA_RELATIONSHIP,
        TCP_RELATIONSHIP,
        *IO_VALUE_ATTRIBUTES.values(),
        IO_NAME_ATTRIBUTE,
        IO_VALUE_TYPE_ATTRIBUTE,
        IO_ORIGIN_ATTRIBUTE,
        IO_TIMEOUT_ATTRIBUTE,
        IO_AT_KIND_ATTRIBUTE,
        IO_AT_REFERENCE_ATTRIBUTE,
        IO_AT_DISTANCE_ATTRIBUTE,
        IO_AT_PATH_FRACTION_ATTRIBUTE,
        IO_AT_TIME_ATTRIBUTE,
        WAIT_DURATION_ATTRIBUTE,
        MARKER_NAME_ATTRIBUTE,
    }
)
ROUTINE_OPTIONAL_PROPERTIES = frozenset(
    {DEFAULT_BLENDING_MINIMUM_VELOCITY_ATTRIBUTE, DEFAULT_BLENDING_ZONE_ATTRIBUTE}
)

# Token values.
MOTION_COMMAND_TYPES = ("ptp", "jointPtp", "line", "circle", "spline", "collisionFree")
IO_COMMAND_TYPES = ("setIo", "waitForIo", "pauseOnIo")
COMMAND_TYPES = MOTION_COMMAND_TYPES + IO_COMMAND_TYPES + ("waitTime", "marker")
BLENDING_TYPES = ("none", "auto", "position")
IO_VALUE_TYPES = ("bool", "int", "float")
IO_AT_KINDS = ("distance", "pathFraction", "time")
IO_AT_REFERENCES = ("previous", "next")

#: The custom data key Kit's Property window reads to show a field without editing.
READ_ONLY_KEY = "omni:kit:property:usd:readonly"


def is_routine_prim(prim: Usd.Prim | None) -> bool:
    """A cheap check, fit for a traversal of the whole stage."""
    if not prim or not prim.IsValid():
        return False
    if ROUTINE_TYPE_NAME != "Scope" and prim.GetTypeName() == ROUTINE_TYPE_NAME:
        return True
    kind = prim.GetAttribute(KIND_ATTRIBUTE)
    return bool(kind) and kind.Get() == ROUTINE_KIND


#: The routine properties the Property window shows, by display name, in that order.
ROUTINE_DISPLAY_NAMES = {
    DESCRIPTION_ATTRIBUTE: "Description",
    MOTION_GROUP_RELATIONSHIP: "Motion Group",
    TCP_RELATIONSHIP: "TCP",
    REFERENCE_FRAME_RELATIONSHIP: "Reference Frame",
    COMMANDS_RELATIONSHIP: "Commands",
    COLLISION_SETUP_ATTRIBUTE: "Collision Setup",
    PAYLOAD_ATTRIBUTE: "Payload",
    START_JOINT_POSITION_ATTRIBUTE: "Start Joint Positions [rad]",
    DEFAULT_PATH_TYPE_ATTRIBUTE: "Default Path Type",
    DEFAULT_BLENDING_ATTRIBUTE: "Default Blending",
    DEFAULT_BLENDING_RADIUS_ATTRIBUTE: "Default Blending Radius [mm]",
    DEFAULT_BLENDING_MINIMUM_VELOCITY_ATTRIBUTE: "Default Blending Minimum Velocity [%]",
    DEFAULT_BLENDING_ZONE_ATTRIBUTE: "Default Blending Zone [%]",
    DEFAULT_TCP_VELOCITY_ATTRIBUTE: "Default TCP Velocity [mm/s]",
    DEFAULT_TCP_ACCELERATION_ATTRIBUTE: "Default TCP Acceleration [mm/s^2]",
    DEFAULT_TCP_ORIENTATION_VELOCITY_ATTRIBUTE: "Default TCP Orientation Velocity [rad/s]",
    DEFAULT_TCP_ORIENTATION_ACCELERATION_ATTRIBUTE: (
        "Default TCP Orientation Acceleration [rad/s^2]"
    ),
    DEFAULT_JOINT_VELOCITY_SCALE_ATTRIBUTE: "Default Joint Velocity Scale",
    DEFAULT_COLLISION_FREE_ATTRIBUTE: "Default Collision Free",
    TORQUE_LIMITS_ATTRIBUTE: "Torque Limits [Nm]",
    SINGULARITY_HANDLING_ATTRIBUTE: "Singularity Handling",
    CYCLE_TIME_ATTRIBUTE: "Cycle Time [ms]",
    COLLISION_FREE_MAX_ITERATIONS_ATTRIBUTE: "Collision Free Max Iterations",
    COLLISION_FREE_STEP_SIZE_ATTRIBUTE: "Collision Free Step Size",
    MOUNTING_OFFSET_ATTRIBUTE: "Mounting Offset [mm]",
    MOUNTING_ROTATION_ATTRIBUTE: "Mounting Rotation [deg]",
    FORMER_NAMES_ATTRIBUTE: "Former Names",
    PUBLISHED_DATASET_ATTRIBUTE: "Published Dataset",
    PUBLISHED_REVISION_ATTRIBUTE: "Published Revision",
    PUBLISHED_ROUTINE_ID_ATTRIBUTE: "Published Routine Id",
    PUBLISHED_FINGERPRINT_ATTRIBUTE: "Published Fingerprint",
    PUBLISHED_SOURCE_PATH_ATTRIBUTE: "Published Source Path",
    ROUTINE_ID_ATTRIBUTE: "Routine Id",
    SCHEMA_VERSION_ATTRIBUTE: "Format Version",
    KIND_ATTRIBUTE: "Kind",
}
