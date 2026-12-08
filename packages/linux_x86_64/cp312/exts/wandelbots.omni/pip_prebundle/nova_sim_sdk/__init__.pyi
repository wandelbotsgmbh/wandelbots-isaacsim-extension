"""Type hints of nova_sim_sdk, written by bindings/python/python/rules.py."""

from __future__ import annotations

import enum
import typing

class InternalError(Exception):
    ...

class AuthProvider(enum.Enum):
    """The kind of provider an `AuthConfig` is."""
    AUTH0 = 0
    ENTRA_ID = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class CloudInstanceStatus(object):
    """A cloud instance's status, as the portal reports it."""
    class RUNNING(CloudInstanceStatus):
        """Up: it takes connections."""
        def __init__(self, ) -> None: ...
    class STOPPED(CloudInstanceStatus):
        """Down."""
        def __init__(self, ) -> None: ...
    class STARTING(CloudInstanceStatus):
        """On its way up."""
        def __init__(self, ) -> None: ...
    class STOPPING(CloudInstanceStatus):
        """On its way down."""
        def __init__(self, ) -> None: ...
    class UNKNOWN(CloudInstanceStatus):
        """A word this SDK does not know."""
        status: str
        def __init__(self, status: str) -> None: ...
    def is_RUNNING(self) -> bool:
        ...
    def is_running(self) -> bool:
        ...
    def is_STOPPED(self) -> bool:
        ...
    def is_stopped(self) -> bool:
        ...
    def is_STARTING(self) -> bool:
        ...
    def is_starting(self) -> bool:
        ...
    def is_STOPPING(self) -> bool:
        ...
    def is_stopping(self) -> bool:
        ...
    def is_UNKNOWN(self) -> bool:
        ...
    def is_unknown(self) -> bool:
        ...
    def word(self) -> str:
        """The portal's status word, such as `running`, or the word of an
        `Unknown` status as the portal gave it."""
        ...

class CollisionFreeAlgorithm(enum.Enum):
    """Which collision-free search algorithm to request."""
    RRT_CONNECT = 0
    MIDPOINT_INSERTION = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class EventKind(enum.Enum):
    """What happened."""
    STREAM_STARTED = 0
    STREAM_STOPPED = 1
    STREAM_ENDED = 2
    INSTANCE_REACHABLE = 3
    INSTANCE_UNREACHABLE = 4
    DISCOVERY_COMPLETED = 5
    DISCOVERY_FAILED = 6
    TOKEN_REFRESHED = 7
    TOKEN_INVALIDATED = 8
    PLAN_STARTED = 9
    PLAN_PROGRESS = 10
    PLAN_COMPLETED = 11
    PLAN_FAILED = 12
    PLAN_INVALIDATED = 13
    IK_COMPLETED = 14
    EXECUTION_STARTED = 15
    EXECUTION_PROGRESS = 16
    EXECUTION_PAUSED = 17
    EXECUTION_RESUMED = 18
    EXECUTION_COMPLETED = 19
    EXECUTION_STOPPED = 20
    EXECUTION_FAILED = 21
    IO_CHANGED = 22
    IO_STREAM_FAILED = 23
    PLAN_SEGMENT_PLANNED = 24
    EXECUTION_JOINTS = 25
    STREAM_RECONNECTING = 26
    EXTERNAL_JOINTS_ERROR = 27
    EXTERNAL_JOINTS_WARNING = 28
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class StreamReason(enum.Enum):
    """Why a stream ended or could not connect.

    The reasons are a refused token, an unknown motion group, an unreachable
    host, a timeout, TLS, a close or drop while streaming, a message that is
    no state, and anything else. A `NovaError` carries no reason. The stream
    events, `stream_state` and `JointStream.end_reason()` do."""
    AUTH = 0
    NOT_FOUND = 1
    REFUSED = 2
    TIMEOUT = 3
    TLS = 4
    CLOSED = 5
    PROTOCOL = 6
    OTHER = 7
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class EventCode(enum.Enum):
    """What an `external_joints_warning` or `external_joints_error` event is
    about. The event's `message` keeps the text."""
    ALREADY_STARTED = 0
    MEASURED_DROPPED = 1
    MODE_NOT_SWITCHED = 2
    EMPTY_MESSAGE = 3
    NO_DATAPOINT = 4
    NO_POSITIONS = 5
    SEVERAL_DATAPOINTS = 6
    JOINT_COUNT_MISMATCH = 7
    NO_STATE_TO_SEND = 8
    NOVA_ERROR = 9
    OTHER = 10
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class EventSource(enum.Enum):
    """Which kind of SDK object published an event (`Event.source`)."""
    CREDENTIAL_STORE = 0
    PROVIDER_RESOLVER = 1
    DISCOVERY = 2
    IO_SERVICE = 3
    MOTION_GROUP_REGISTRY = 4
    EXTERNAL_JOINTS_RESPONDER = 5
    TRAJECTORY_PLANNER = 6
    TRAJECTORY_EXECUTION = 7
    OTHER = 8
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class ExecutionResult(enum.Enum):
    """How a run ended."""
    COMPLETED = 0
    STOPPED = 1
    FAILED = 2
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class PlanFailureReason(enum.Enum):
    """Why a plan failed."""
    UNREACHABLE = 0
    REJECTED = 1
    NO_COLLISION_FREE_PATH = 2
    MERGE_FAILED = 3
    CANCELLED = 4
    CHANGED = 5
    INVALID = 6
    UNAVAILABLE = 7
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class StorageKind(enum.Enum):
    """Why a store could not be used: the `kind` of `NovaError.Storage`."""
    CORRUPT = 0
    LOCKED = 1
    IO = 2
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class NovaConnectionError(ConnectionError):
    """An instance could not be reached, or a stream to it ended: the base of
    `NovaError.Transport`, `.Closed` and `.Timeout`, under the name the 0.11 package
    gave it."""
    ...

class NovaError(RuntimeError):
    """Why a call failed.

    Every variant has a `message` fit to show. Ctrl+C in a blocking call raises
    `KeyboardInterrupt`. A fault of the generated code itself raises
    `InternalError`, made by UniFFI."""
    message: str
    class Http(NovaError):
        """A server answered with a non-success status. A 401 is `Auth`."""
        status: int
        def __init__(self, message: str, status: int) -> None: ...
    class Transport(NovaError, NovaConnectionError):
        """No usable answer came back.
    
        Causes are a failed connection, TLS and a dropped connection."""
        def __init__(self, message: str) -> None: ...
    class Closed(NovaError, NovaConnectionError):
        """The other side closed, or the SDK was shut down."""
        def __init__(self, message: str) -> None: ...
    class Timeout(NovaError, NovaConnectionError, TimeoutError):
        """Nothing arrived in the time allowed."""
        def __init__(self, message: str) -> None: ...
    class InvalidInput(NovaError, ValueError):
        """An argument the call cannot use."""
        status: int | None
        def __init__(self, message: str, status: int | None) -> None: ...
    class InvalidState(NovaError):
        """The call does not fit the state its object is in."""
        def __init__(self, message: str) -> None: ...
    class Protocol(NovaError):
        """A server answered with something the SDK cannot read."""
        def __init__(self, message: str) -> None: ...
    class Cancelled(NovaError):
        """The call was cancelled before it finished."""
        def __init__(self, message: str) -> None: ...
    class Auth(NovaError):
        """Sign-in failed.
    
        Sign-in was denied, there is no token to refresh with, or a server
        refused the token."""
        status: int | None
        def __init__(self, message: str, status: int | None) -> None: ...
    class Plan(NovaError):
        """The planner explained why it did not plan."""
        failure: PlanFailure | None
        def __init__(self, message: str, failure: PlanFailure | None) -> None: ...
    class AlreadyActive(NovaError):
        """A stream is already running for this scene object."""
        def __init__(self, message: str) -> None: ...
    class UnknownConnectorKind(NovaError):
        """No connector is registered under this kind."""
        def __init__(self, message: str) -> None: ...
    class Storage(NovaError):
        """A file the SDK keeps, such as the credentials, or a store of the
        caller's could not be used. The file stays as it is, for you to fix
        or remove."""
        kind: StorageKind
        path: str | None
        def __init__(self, message: str, kind: StorageKind, path: str | None) -> None: ...
    class Callback(NovaError):
        """A callback of the caller's raised.
    
        In Python, the call that ran it raises that exception itself, where it
        ran on the caller's thread."""
        interrupt: bool
        def __init__(self, message: str, interrupt: bool) -> None: ...
    class Interrupted(NovaError):
        """An interrupt gave up a blocking call.
    
        In Python the interrupt is Ctrl+C, which the package raises as
        `KeyboardInterrupt` instead."""
        def __init__(self, message: str) -> None: ...

NovaAuthError = NovaError.Auth
"""Alias of `NovaError.Auth`, the name the 0.11 package gave it."""

NovaTimeoutError = NovaError.Timeout
"""Alias of `NovaError.Timeout`, the name the 0.11 package gave it."""

class IoValue(object):
    """Holds one IO value, tagged with its type: `IoValue.BOOL(True)`,
    `IoValue.INTEGER(42)` (64-bit) or `IoValue.FLOAT(0.5)`. Its `value` is
    the plain Python value, and it reads as that value (`if value:`,
    `value == 42`). A write takes the plain value too."""
    class BOOL(IoValue):
        """A `boolean` IO."""
        value: bool
        def __init__(self, value: bool) -> None: ...
        def __index__(self) -> int: ...
    class INTEGER(IoValue):
        """An `integer` IO, 64-bit."""
        value: int
        def __init__(self, value: int) -> None: ...
        def __index__(self) -> int: ...
    class FLOAT(IoValue):
        """A `float` IO."""
        value: float
        def __init__(self, value: float) -> None: ...
    def is_BOOL(self) -> bool:
        ...
    def is_bool(self) -> bool:
        ...
    def is_INTEGER(self) -> bool:
        ...
    def is_integer(self) -> bool:
        ...
    def is_FLOAT(self) -> bool:
        ...
    def is_float(self) -> bool:
        ...
    value: bool | int | float
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __format__(self, format_spec: str) -> str: ...
    def __lt__(self, other: IoValue | int | float) -> bool: ...
    def __le__(self, other: IoValue | int | float) -> bool: ...
    def __gt__(self, other: IoValue | int | float) -> bool: ...
    def __ge__(self, other: IoValue | int | float) -> bool: ...

class IoDirection(enum.Enum):
    """Says whether an IO is read (an input) or set (an output) by its owner."""
    INPUT = 0
    OUTPUT = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class IoValueType(enum.Enum):
    """Names the type of an IO's values, which is the `IoValue` it holds."""
    BOOL = 0
    INTEGER = 1
    FLOAT = 2
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class ModbusArea(object):
    """Names the memory area of a MODBUS IO: "the memory region it belongs to"."""
    class COILS(ModbusArea):
        """`MODBUS_IO_AREA_COILS`."""
        def __init__(self, ) -> None: ...
    class DISCRETE_INPUTS(ModbusArea):
        """`MODBUS_IO_AREA_DISCRETE_INPUTS`."""
        def __init__(self, ) -> None: ...
    class HOLDING_REGISTERS(ModbusArea):
        """`MODBUS_IO_AREA_HOLDING_REGISTERS`."""
        def __init__(self, ) -> None: ...
    class INPUT_REGISTERS(ModbusArea):
        """`MODBUS_IO_AREA_INPUT_REGISTERS`."""
        def __init__(self, ) -> None: ...
    class UNKNOWN(ModbusArea):
        """An area this SDK does not know, or `MODBUS_IO_AREA_UNKNOWN`."""
        name: str
        def __init__(self, name: str) -> None: ...
    def is_COILS(self) -> bool:
        ...
    def is_coils(self) -> bool:
        ...
    def is_DISCRETE_INPUTS(self) -> bool:
        ...
    def is_discrete_inputs(self) -> bool:
        ...
    def is_HOLDING_REGISTERS(self) -> bool:
        ...
    def is_holding_registers(self) -> bool:
        ...
    def is_INPUT_REGISTERS(self) -> bool:
        ...
    def is_input_registers(self) -> bool:
        ...
    def is_UNKNOWN(self) -> bool:
        ...
    def is_unknown(self) -> bool:
        ...

class ModbusByteOrder(object):
    """Names the byte order of a MODBUS IO: "the order of bytes in memory"."""
    class ABCD(ModbusByteOrder):
        """`MODBUS_IO_BYTE_ORDER_ABCD`."""
        def __init__(self, ) -> None: ...
    class BADC(ModbusByteOrder):
        """`MODBUS_IO_BYTE_ORDER_BADC`."""
        def __init__(self, ) -> None: ...
    class CDAB(ModbusByteOrder):
        """`MODBUS_IO_BYTE_ORDER_CDAB`."""
        def __init__(self, ) -> None: ...
    class DCBA(ModbusByteOrder):
        """`MODBUS_IO_BYTE_ORDER_DCBA`."""
        def __init__(self, ) -> None: ...
    class UNKNOWN(ModbusByteOrder):
        """An order this SDK does not know, or `MODBUS_IO_BYTE_ORDER_UNKNOWN`."""
        name: str
        def __init__(self, name: str) -> None: ...
    def is_ABCD(self) -> bool:
        ...
    def is_abcd(self) -> bool:
        ...
    def is_BADC(self) -> bool:
        ...
    def is_badc(self) -> bool:
        ...
    def is_CDAB(self) -> bool:
        ...
    def is_cdab(self) -> bool:
        ...
    def is_DCBA(self) -> bool:
        ...
    def is_dcba(self) -> bool:
        ...
    def is_UNKNOWN(self) -> bool:
        ...
    def is_unknown(self) -> bool:
        ...

class Snap7Area(object):
    """Names the PLC memory area of a Snap7 IO."""
    class PROCESS_INPUTS(Snap7Area):
        """The PLC's process inputs (`SNAP7_IO_AREA_PROCESS_INPUTS`)."""
        def __init__(self, ) -> None: ...
    class PROCESS_OUTPUTS(Snap7Area):
        """The PLC's process outputs (`SNAP7_IO_AREA_PROCESS_OUTPUTS`)."""
        def __init__(self, ) -> None: ...
    class MERKERS(Snap7Area):
        """The PLC's merkers, its flag memory (`SNAP7_IO_AREA_MERKERS`)."""
        def __init__(self, ) -> None: ...
    class DATA_BLOCK(Snap7Area):
        """A data block, numbered in `db_number` (`SNAP7_IO_AREA_DATA_BLOCK`)."""
        def __init__(self, ) -> None: ...
    class UNKNOWN(Snap7Area):
        """An area this SDK does not know, or `SNAP7_IO_AREA_UNKNOWN`."""
        name: str
        def __init__(self, name: str) -> None: ...
    def is_PROCESS_INPUTS(self) -> bool:
        ...
    def is_process_inputs(self) -> bool:
        ...
    def is_PROCESS_OUTPUTS(self) -> bool:
        ...
    def is_process_outputs(self) -> bool:
        ...
    def is_MERKERS(self) -> bool:
        ...
    def is_merkers(self) -> bool:
        ...
    def is_DATA_BLOCK(self) -> bool:
        ...
    def is_data_block(self) -> bool:
        ...
    def is_UNKNOWN(self) -> bool:
        ...
    def is_unknown(self) -> bool:
        ...

class BusAddress(object):
    """Places one bus IO on its bus: one variant per bus kind NOVA has."""
    class PROFINET(BusAddress):
        """The IO's place in NOVA's PROFINET frame."""
        address: ProfinetAddress
        def __init__(self, address: ProfinetAddress) -> None: ...
    class MODBUS(BusAddress):
        """The IO's place in NOVA's MODBUS device."""
        address: ModbusAddress
        def __init__(self, address: ModbusAddress) -> None: ...
    class SNAP7(BusAddress):
        """The IO's place in the PLC's memory."""
        address: Snap7Address
        def __init__(self, address: Snap7Address) -> None: ...
    def is_PROFINET(self) -> bool:
        ...
    def is_profinet(self) -> bool:
        ...
    def is_MODBUS(self) -> bool:
        ...
    def is_modbus(self) -> bool:
        ...
    def is_SNAP7(self) -> bool:
        ...
    def is_snap7(self) -> bool:
        ...

class NovaSupport(enum.Enum):
    """Whether this SDK release supports a NOVA version."""
    SUPPORTED = 0
    UNSUPPORTED = 1
    UNKNOWN = 2
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class MotionType(enum.Enum):
    """How the robot moves to a pose."""
    CARTESIAN_PTP = 0
    LINE = 1
    JOINT_PTP = 2
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class Blending(object):
    """How consecutive motions blend into each other:
    `Blending.AUTO(min_velocity_percent=50)` or
    `Blending.POSITION(position_zone_radius=5.0)`."""
    class AUTO(Blending):
        """A blend the instance chooses. It keeps at least this share of the
        velocity through the corner."""
        min_velocity_percent: int
        def __init__(self, min_velocity_percent: int) -> None: ...
    class POSITION(Blending):
        """A position-zone blend, as the API's `BlendingPosition`."""
        position_zone_radius: typing.Optional[float]
        position_zone_percentage: typing.Optional[float]
        orientation_zone_radius: typing.Optional[float]
        orientation_zone_percentage: typing.Optional[float]
        joints_zone_radius: typing.Optional[float]
        joints_zone_percentage: typing.Optional[float]
        def __init__(self, position_zone_radius: typing.Optional[float] = ..., position_zone_percentage: typing.Optional[float] = ..., orientation_zone_radius: typing.Optional[float] = ..., orientation_zone_percentage: typing.Optional[float] = ..., joints_zone_radius: typing.Optional[float] = ..., joints_zone_percentage: typing.Optional[float] = ...) -> None: ...
    def is_AUTO(self) -> bool:
        ...
    def is_auto(self) -> bool:
        ...
    def is_POSITION(self) -> bool:
        ...
    def is_position(self) -> bool:
        ...

class ProviderFailureReason(object):
    """Why `ProviderResolver.reload` could not list a provider."""
    class NO_TOKEN(ProviderFailureReason):
        """The provider is not signed in: there is no token. Sign in."""
        def __init__(self, ) -> None: ...
    class AUTH(ProviderFailureReason):
        """The provider or its portal refused the token (HTTP 401), or the
        refresh was refused. Sign in again."""
        def __init__(self, ) -> None: ...
    class HTTP(ProviderFailureReason):
        """The portal answered with another failing HTTP status."""
        status: int
        def __init__(self, status: int) -> None: ...
    class TRANSPORT(ProviderFailureReason):
        """No answer came: no connection, a dropped one, or a timeout."""
        def __init__(self, ) -> None: ...
    class INVALID(ProviderFailureReason):
        """An answer came that the SDK cannot read, or a request it refused to
        send."""
        def __init__(self, ) -> None: ...
    class OTHER(ProviderFailureReason):
        """Anything else, such as a credential file it cannot use."""
        def __init__(self, ) -> None: ...
    def is_NO_TOKEN(self) -> bool:
        ...
    def is_no_token(self) -> bool:
        ...
    def is_AUTH(self) -> bool:
        ...
    def is_auth(self) -> bool:
        ...
    def is_HTTP(self) -> bool:
        ...
    def is_http(self) -> bool:
        ...
    def is_TRANSPORT(self) -> bool:
        ...
    def is_transport(self) -> bool:
        ...
    def is_INVALID(self) -> bool:
        ...
    def is_invalid(self) -> bool:
        ...
    def is_OTHER(self) -> bool:
        ...
    def is_other(self) -> bool:
        ...

class SafetyZoneShape(object):
    """A collider shape of NOVA, in millimetres, centred on its part's pose."""
    class SPHERE(SafetyZoneShape):
        """A sphere."""
        radius: float
        def __init__(self, radius: float) -> None: ...
    class BOX(SafetyZoneShape):
        """A box."""
        size_x: float
        size_y: float
        size_z: float
        hollow: bool
        def __init__(self, size_x: float, size_y: float, size_z: float, hollow: bool) -> None: ...
    class RECTANGLE(SafetyZoneShape):
        """A rectangle in the xy plane."""
        size_x: float
        size_y: float
        def __init__(self, size_x: float, size_y: float) -> None: ...
    class PLANE(SafetyZoneShape):
        """The xy plane, without bounds."""
        def __init__(self, ) -> None: ...
    class CYLINDER(SafetyZoneShape):
        """A cylinder along z."""
        radius: float
        height: float
        def __init__(self, radius: float, height: float) -> None: ...
    class CAPSULE(SafetyZoneShape):
        """A capsule along z: a cylinder with a half sphere on each end."""
        radius: float
        cylinder_height: float
        def __init__(self, radius: float, cylinder_height: float) -> None: ...
    class RECTANGULAR_CAPSULE(SafetyZoneShape):
        """A rectangle in the xy plane grown by a radius on every side."""
        radius: float
        sphere_center_distance_x: float
        sphere_center_distance_y: float
        def __init__(self, radius: float, sphere_center_distance_x: float, sphere_center_distance_y: float) -> None: ...
    class CONVEX_HULL(SafetyZoneShape):
        """The convex hull of points."""
        vertices: typing.List[typing.List[float]]
        def __init__(self, vertices: typing.List[typing.List[float]]) -> None: ...
    def is_SPHERE(self) -> bool:
        ...
    def is_sphere(self) -> bool:
        ...
    def is_BOX(self) -> bool:
        ...
    def is_box(self) -> bool:
        ...
    def is_RECTANGLE(self) -> bool:
        ...
    def is_rectangle(self) -> bool:
        ...
    def is_PLANE(self) -> bool:
        ...
    def is_plane(self) -> bool:
        ...
    def is_CYLINDER(self) -> bool:
        ...
    def is_cylinder(self) -> bool:
        ...
    def is_CAPSULE(self) -> bool:
        ...
    def is_capsule(self) -> bool:
        ...
    def is_RECTANGULAR_CAPSULE(self) -> bool:
        ...
    def is_rectangular_capsule(self) -> bool:
        ...
    def is_CONVEX_HULL(self) -> bool:
        ...
    def is_convex_hull(self) -> bool:
        ...

class SafetyZoneGeometry(object):
    """A zone's geometry as a virtual controller reports it, in millimetres, in
    the zone's coordinate system."""
    class SPHERE(SafetyZoneGeometry):
        """A sphere."""
        center: typing.List[float]
        radius: float
        def __init__(self, center: typing.List[float], radius: float) -> None: ...
    class CAPSULE(SafetyZoneGeometry):
        """A capsule between two points."""
        top: typing.List[float]
        bottom: typing.List[float]
        radius: float
        def __init__(self, top: typing.List[float], bottom: typing.List[float], radius: float) -> None: ...
    class LOZENGE(SafetyZoneGeometry):
        """A rectangle grown by a radius on every side, placed by a pose."""
        center: typing.List[float]
        orientation: typing.List[float]
        x_dimension: float
        y_dimension: float
        radius: float
        def __init__(self, center: typing.List[float], orientation: typing.List[float], x_dimension: float, y_dimension: float, radius: float) -> None: ...
    class BOX(SafetyZoneGeometry):
        """A box given by a corner and the three corners next to it."""
        corner: typing.List[float]
        neighbours: typing.List[typing.List[float]]
        def __init__(self, corner: typing.List[float], neighbours: typing.List[typing.List[float]]) -> None: ...
    class PRISM(SafetyZoneGeometry):
        """A polygon in the xy plane, extruded along z."""
        points: typing.List[typing.List[float]]
        bottom: float
        top: float
        def __init__(self, points: typing.List[typing.List[float]], bottom: float, top: float) -> None: ...
    class PLANE(SafetyZoneGeometry):
        """A plane through points."""
        points: typing.List[typing.List[float]]
        def __init__(self, points: typing.List[typing.List[float]]) -> None: ...
    def is_SPHERE(self) -> bool:
        ...
    def is_sphere(self) -> bool:
        ...
    def is_CAPSULE(self) -> bool:
        ...
    def is_capsule(self) -> bool:
        ...
    def is_LOZENGE(self) -> bool:
        ...
    def is_lozenge(self) -> bool:
        ...
    def is_BOX(self) -> bool:
        ...
    def is_box(self) -> bool:
        ...
    def is_PRISM(self) -> bool:
        ...
    def is_prism(self) -> bool:
        ...
    def is_PLANE(self) -> bool:
        ...
    def is_plane(self) -> bool:
        ...

class SkipReason(enum.Enum):
    """Why a zone, or a source of zones, was left out or read only in part."""
    UNREADABLE_PART = 0
    UNKNOWN_SHAPE = 1
    UNREADABLE_ZONE = 2
    NO_SHAPE = 3
    TWO_SHAPES = 4
    NOT_AN_OBJECT = 5
    CONTROLLER_ROUTE_FAILED = 6
    CONTROLLER_TIMED_OUT = 7
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class StreamState(enum.Enum):
    """Where a registry stream is."""
    CONNECTING = 0
    STREAMING = 1
    RECONNECTING = 2
    ENDED = 3
    STOPPED = 4
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class SubscriptionState(enum.Enum):
    """Says where a subscription is."""
    SUBSCRIBING = 0
    SUBSCRIBED = 1
    FAILED = 2
    CLOSED = 3
    PAUSED = 4
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class Delivery(enum.Enum):
    """Where a subscription's callback runs."""
    DISPATCHER = 0
    DISPATCH = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class ExecutionState(enum.Enum):
    """What the executor is doing."""
    IDLE = 0
    EXECUTING = 1
    PAUSED = 2
    TEARING_DOWN = 3
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class GoToTarget(object):
    """Where a go-to takes the robot. `GoToTarget.JOINTS([...])` takes one joint
    value per joint of the motion group. `GoToTarget.POSE_ID(id)` takes the
    planner's pose at its selected IK solution, and fetches IK first when
    the pose has none. `GoToTarget.POSE(spec)` takes a pose given on the
    spot, at the IK solution nearest the robot's joints."""
    class JOINTS(GoToTarget):
        """These joints. A rotary joint is in radians."""
        joints: typing.List[float]
        def __init__(self, joints: typing.List[float]) -> None: ...
    class POSE_ID(GoToTarget):
        """The planner's pose with this id."""
        pose_id: int
        def __init__(self, pose_id: int) -> None: ...
    class POSE(GoToTarget):
        """This pose."""
        pose: PoseSpec
        def __init__(self, pose: PoseSpec) -> None: ...
    def is_JOINTS(self) -> bool:
        ...
    def is_joints(self) -> bool:
        ...
    def is_POSE_ID(self) -> bool:
        ...
    def is_pose_id(self) -> bool:
        ...
    def is_POSE(self) -> bool:
        ...
    def is_pose(self) -> bool:
        ...

class InstanceStatus(enum.Enum):
    """What `set_instance_status` asks the portal for."""
    RUNNING = 0
    STOPPED = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class NovaInstance(object):
    """Either kind of instance, as `InstanceRegistry.find_instance_by_host`
    finds it."""
    class CLOUD(NovaInstance):
        """A cloud sandbox of a portal."""
        instance: CloudInstance
        def __init__(self, instance: CloudInstance) -> None: ...
    class CUSTOM(NovaInstance):
        """A custom instance of the registry."""
        instance: CustomInstance
        def __init__(self, instance: CustomInstance) -> None: ...
    def is_CLOUD(self) -> bool:
        ...
    def is_cloud(self) -> bool:
        ...
    def is_CUSTOM(self) -> bool:
        ...
    def is_custom(self) -> bool:
        ...
    def as_cloud(self) -> typing.Optional[CloudInstance]:
        """Returns a copy of the cloud instance, or none for a custom one.
    
        Changing the copy does not change this value.
    
        In Python it returns `Optional[CloudInstance]`, which a type checker narrows
        where `is_cloud()` does not.
    
        In JavaScript it is a static function that takes the value:
        `NovaInstance.asCloud(instance)`."""
        ...
    def as_custom(self) -> typing.Optional[CustomInstance]:
        """Returns a copy of the custom instance, or none for a cloud one.
    
        Changing the copy does not change this value.
    
        In Python it returns `Optional[CustomInstance]`, which a type checker narrows
        where `is_custom()` does not.
    
        In JavaScript it is a static function that takes the value:
        `NovaInstance.asCustom(instance)`."""
        ...

class PlanStart(enum.Enum):
    """Where a plan starts."""
    FIRST_POSE = 0
    CURRENT = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class PlannerState(enum.Enum):
    """What the planner as a whole is doing. A UI renders its controls from this
    one state."""
    NEEDS_POSES = 0
    NEEDS_IK = 1
    READY_TO_PLAN = 2
    PLANNING = 3
    PLANNED = 4
    EXECUTING = 5
    PAUSED = 6
    TEARING_DOWN = 7
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class ReadSource(enum.Enum):
    """Where a read takes its values from. A read without one reads `Latest`."""
    LATEST = 0
    NOVA = 1
    def __eq__(self, other: object) -> bool: ...
    def __hash__(self) -> int: ...
    def __str__(self) -> str: ...

class AuthConfigEntry(object):
    """One provider of an `AuthConfigStore`, as a provider picker shows it."""
    identifier: str
    name: str
    provider: AuthProvider
    portal_api_url: str
    def __init__(self, *, identifier: str, name: str, provider: AuthProvider, portal_api_url: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, identifier: str = ..., name: str = ..., provider: AuthProvider = ..., portal_api_url: str = ...) -> AuthConfigEntry:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, identifier: str = ..., name: str = ..., provider: AuthProvider = ..., portal_api_url: str = ...) -> AuthConfigEntry:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class CloudInstance(object):
    """A NOVA cloud sandbox, as the portal lists it."""
    host: str
    secure: bool
    is_reachable: bool
    auth_config_id: str
    expires_at: typing.Optional[int]
    instance_id: str
    obsolete_at: typing.Optional[int]
    sandbox_name: str
    status: CloudInstanceStatus
    managed: typing.Optional[bool]
    deletion_at: typing.Optional[int]
    registered_instance_id: typing.Optional[str]
    def __init__(self, *, host: str, secure: bool, is_reachable: bool, auth_config_id: str, expires_at: typing.Optional[int], instance_id: str, obsolete_at: typing.Optional[int], sandbox_name: str, status: CloudInstanceStatus, managed: typing.Optional[bool], deletion_at: typing.Optional[int], registered_instance_id: typing.Optional[str]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, host: str = ..., secure: bool = ..., is_reachable: bool = ..., auth_config_id: str = ..., expires_at: typing.Optional[int] = ..., instance_id: str = ..., obsolete_at: typing.Optional[int] = ..., sandbox_name: str = ..., status: CloudInstanceStatus = ..., managed: typing.Optional[bool] = ..., deletion_at: typing.Optional[int] = ..., registered_instance_id: typing.Optional[str] = ...) -> CloudInstance:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, host: str = ..., secure: bool = ..., is_reachable: bool = ..., auth_config_id: str = ..., expires_at: typing.Optional[int] = ..., instance_id: str = ..., obsolete_at: typing.Optional[int] = ..., sandbox_name: str = ..., status: CloudInstanceStatus = ..., managed: typing.Optional[bool] = ..., deletion_at: typing.Optional[int] = ..., registered_instance_id: typing.Optional[str] = ...) -> CloudInstance:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class SkippedCloudEntry(object):
    """An entry of a provider's instance list that was left out, and why: in a
    `CloudInstanceList` and in `ProviderResolver.reload`'s report."""
    provider: str
    message: str
    def __init__(self, *, provider: str, message: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, provider: str = ..., message: str = ...) -> SkippedCloudEntry:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, provider: str = ..., message: str = ...) -> SkippedCloudEntry:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class CloudInstanceList(object):
    """What a portal listing gave: the instances, and the entries left out."""
    instances: typing.List[CloudInstance]
    skipped: typing.List[SkippedCloudEntry]
    def __init__(self, *, instances: typing.List[CloudInstance], skipped: typing.List[SkippedCloudEntry]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, instances: typing.List[CloudInstance] = ..., skipped: typing.List[SkippedCloudEntry] = ...) -> CloudInstanceList:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, instances: typing.List[CloudInstance] = ..., skipped: typing.List[SkippedCloudEntry] = ...) -> CloudInstanceList:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class CollisionFree(object):
    """The collision-free search's parameters."""
    algorithm: typing.Optional[CollisionFreeAlgorithm]
    max_iterations: int
    def __init__(self, *, algorithm: typing.Optional[CollisionFreeAlgorithm] = ..., max_iterations: int = 10000) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, algorithm: typing.Optional[CollisionFreeAlgorithm] = ..., max_iterations: int = ...) -> CollisionFree:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, algorithm: typing.Optional[CollisionFreeAlgorithm] = ..., max_iterations: int = ...) -> CollisionFree:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class NovaTarget(object):
    """A NOVA instance: its host, whether it speaks TLS, and the bearer token it
    wants.

    `host` is `hostname[:port]`, without a scheme. `secure` selects `https`
    and `wss`. `token` is sent as a bearer token with every request. A cloud
    instance needs both, a local one without auth neither. A call refuses a
    host or token it can't use with `NovaError.InvalidInput`.

    Where a target is shown, its token reads `<redacted>`: C#'s `ToString()`,
    Python's `repr` and `str`, and in JS what `NovaTarget.create` makes
    (`JSON.stringify`, Node's `console.log`).

    In Python, for example:
    target = NovaTarget(host="192.168.1.1")
    cloud = NovaTarget(host="abc.instance.wandelbots.io", secure=True, token=token)

    In Python its fields are checked as it is made."""
    host: str
    secure: bool
    token: typing.Optional[str]
    def __init__(self, *, host: str, secure: bool = False, token: typing.Optional[str] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, host: str = ..., secure: bool = ..., token: typing.Optional[str] = ...) -> NovaTarget:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, host: str = ..., secure: bool = ..., token: typing.Optional[str] = ...) -> NovaTarget:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ControllerTarget(object):
    """A controller of a NOVA instance.

    In Python, for example:
    target = ControllerTarget(nova=NovaTarget(host="192.168.1.1"), cell="cell", controller="ur")

    In Python its fields are checked as it is made."""
    nova: NovaTarget
    cell: str
    controller: str
    def __init__(self, *, nova: NovaTarget, cell: str, controller: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, nova: NovaTarget = ..., cell: str = ..., controller: str = ...) -> ControllerTarget:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, nova: NovaTarget = ..., cell: str = ..., controller: str = ...) -> ControllerTarget:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class CustomInstance(object):
    """An on-premises or otherwise manually added NOVA instance that an
    `InstanceRegistry` keeps.

    It has no portal and no sign-in."""
    host: str
    secure: bool
    is_reachable: bool
    name: str
    def __init__(self, *, host: str, secure: bool, is_reachable: bool, name: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, host: str = ..., secure: bool = ..., is_reachable: bool = ..., name: str = ...) -> CustomInstance:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, host: str = ..., secure: bool = ..., is_reachable: bool = ..., name: str = ...) -> CustomInstance:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class DiscoveredMotionGroup(object):
    """A motion group of a controller."""
    name: str
    motion_group_model_name: str
    def __init__(self, *, name: str, motion_group_model_name: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, name: str = ..., motion_group_model_name: str = ...) -> DiscoveredMotionGroup:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, name: str = ..., motion_group_model_name: str = ...) -> DiscoveredMotionGroup:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class DiscoveredController(object):
    """A controller of a cell, with what it supports."""
    name: str
    cell_name: str
    supports_freedrive: bool
    supports_control: bool
    supports_safety_zones: bool
    motion_groups: typing.List[DiscoveredMotionGroup]
    def __init__(self, *, name: str, cell_name: str, supports_freedrive: bool, supports_control: bool, supports_safety_zones: bool, motion_groups: typing.List[DiscoveredMotionGroup]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, name: str = ..., cell_name: str = ..., supports_freedrive: bool = ..., supports_control: bool = ..., supports_safety_zones: bool = ..., motion_groups: typing.List[DiscoveredMotionGroup] = ...) -> DiscoveredController:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, name: str = ..., cell_name: str = ..., supports_freedrive: bool = ..., supports_control: bool = ..., supports_safety_zones: bool = ..., motion_groups: typing.List[DiscoveredMotionGroup] = ...) -> DiscoveredController:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class DiscoveredCell(object):
    """A cell of an instance."""
    name: str
    controllers: typing.List[DiscoveredController]
    def __init__(self, *, name: str, controllers: typing.List[DiscoveredController]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, name: str = ..., controllers: typing.List[DiscoveredController] = ...) -> DiscoveredCell:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, name: str = ..., controllers: typing.List[DiscoveredController] = ...) -> DiscoveredCell:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class DiscoveredInstance(object):
    """What `discover_instance` found: the instance's version and its cells."""
    version: str
    cells: typing.List[DiscoveredCell]
    def __init__(self, *, version: str, cells: typing.List[DiscoveredCell]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, version: str = ..., cells: typing.List[DiscoveredCell] = ...) -> DiscoveredInstance:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, version: str = ..., cells: typing.List[DiscoveredCell] = ...) -> DiscoveredInstance:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class Event(object):
    """One thing that happened.

    Text fields that do not concern the kind are empty."""
    kind: EventKind
    scene_ref: str
    host: str
    cell: str
    controller: str
    motion_group: str
    message: str
    progress: typing.Optional[float]
    joints: typing.List[float]
    reason: typing.Optional[StreamReason]
    incarnation: typing.Optional[int]
    code: typing.Optional[EventCode]
    source: typing.Optional[EventSource]
    def __init__(self, *, kind: EventKind, scene_ref: str, host: str, cell: str, controller: str, motion_group: str, message: str, progress: typing.Optional[float], joints: typing.List[float], reason: typing.Optional[StreamReason], incarnation: typing.Optional[int], code: typing.Optional[EventCode] = ..., source: typing.Optional[EventSource] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, kind: EventKind = ..., scene_ref: str = ..., host: str = ..., cell: str = ..., controller: str = ..., motion_group: str = ..., message: str = ..., progress: typing.Optional[float] = ..., joints: typing.List[float] = ..., reason: typing.Optional[StreamReason] = ..., incarnation: typing.Optional[int] = ..., code: typing.Optional[EventCode] = ..., source: typing.Optional[EventSource] = ...) -> Event:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, kind: EventKind = ..., scene_ref: str = ..., host: str = ..., cell: str = ..., controller: str = ..., motion_group: str = ..., message: str = ..., progress: typing.Optional[float] = ..., joints: typing.List[float] = ..., reason: typing.Optional[StreamReason] = ..., incarnation: typing.Optional[int] = ..., code: typing.Optional[EventCode] = ..., source: typing.Optional[EventSource] = ...) -> Event:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class JointTrajectory(object):
    """A planned trajectory, as parallel lists of joint waypoints, their times in
    seconds and their locations on the path, as the API returns them."""
    joint_positions: typing.List[typing.List[float]]
    times: typing.List[float]
    locations: typing.List[float]
    def __init__(self, *, joint_positions: typing.List[typing.List[float]], times: typing.List[float], locations: typing.List[float]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, joint_positions: typing.List[typing.List[float]] = ..., times: typing.List[float] = ..., locations: typing.List[float] = ...) -> JointTrajectory:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, joint_positions: typing.List[typing.List[float]] = ..., times: typing.List[float] = ..., locations: typing.List[float] = ...) -> JointTrajectory:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class PlanFailure(object):
    """Why a plan failed, and where. A UI marks the failing pose with it."""
    reason: PlanFailureReason
    message: str
    pose_ids: typing.List[int]
    segment: typing.Optional[int]
    location: typing.Optional[float]
    joints: typing.Optional[typing.List[float]]
    partial: typing.Optional[JointTrajectory]
    def __init__(self, *, reason: PlanFailureReason, message: str, pose_ids: typing.List[int], segment: typing.Optional[int], location: typing.Optional[float], joints: typing.Optional[typing.List[float]], partial: typing.Optional[JointTrajectory]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, reason: PlanFailureReason = ..., message: str = ..., pose_ids: typing.List[int] = ..., segment: typing.Optional[int] = ..., location: typing.Optional[float] = ..., joints: typing.Optional[typing.List[float]] = ..., partial: typing.Optional[JointTrajectory] = ...) -> PlanFailure:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, reason: PlanFailureReason = ..., message: str = ..., pose_ids: typing.List[int] = ..., segment: typing.Optional[int] = ..., location: typing.Optional[float] = ..., joints: typing.Optional[typing.List[float]] = ..., partial: typing.Optional[JointTrajectory] = ...) -> PlanFailure:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ExecutionOutcome(object):
    """How a run ended. It holds `result`, `reason` and `error`.

    `reason` is the completion reason when the run completed. That is one of
    `"end_of_trajectory"`, `"location_vanished_near_end"`,
    `"connection_closed"` and `"server_cancelled"`. It is `"shutdown"` when
    `shutdown()` ended the run. In that case the robot was told to pause, as
    by a stop, within the shutdown's deadline. This holds also while a request
    awaits its answer and while another thread waits on the run. Otherwise
    `reason` is `""`.

    `error` is what the run failed with. It is a `NovaError.Closed` after a
    shutdown."""
    result: ExecutionResult
    reason: str
    error: typing.Optional[NovaError]
    def __init__(self, *, result: ExecutionResult, reason: str, error: typing.Optional[NovaError]) -> None:
        ...
    @property
    def error_message(self) -> str:
        """`error` as text: its message, or `""` when `error` is `None`."""
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, result: ExecutionResult = ..., reason: str = ..., error: typing.Optional[NovaError] = ...) -> ExecutionOutcome:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, result: ExecutionResult = ..., reason: str = ..., error: typing.Optional[NovaError] = ...) -> ExecutionOutcome:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ExecutionSettings(object):
    """How the planner's `execute` runs the plan."""
    move_to_start: bool
    patch_start: bool
    def __init__(self, *, move_to_start: bool = False, patch_start: bool = True) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, move_to_start: bool = ..., patch_start: bool = ...) -> ExecutionSettings:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, move_to_start: bool = ..., patch_start: bool = ...) -> ExecutionSettings:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class IoChange(object):
    """Reports an IO that changed, with its id and its new value. It unpacks
    as `(io, value)`."""
    io: str
    value: IoValue
    def __init__(self, *, io: str, value: IoValue) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, io: str = ..., value: IoValue = ...) -> IoChange:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, io: str = ..., value: IoValue = ...) -> IoChange:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class IoController(object):
    """Names a controller with an open IO stream. It unpacks as
    `(cell, controller)`."""
    cell: str
    controller: str
    def __init__(self, *, cell: str, controller: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, cell: str = ..., controller: str = ...) -> IoController:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, cell: str = ..., controller: str = ...) -> IoController:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class ProfinetAddress(object):
    """Places one PROFINET IO in NOVA's process image of its direction.

    `byte` and `bit` are offsets within the IO's own image: NOVA's outputs
    form the PLC's input image (`%I`), NOVA's inputs its output image
    (`%Q`), so an input and an output can share a byte and bit. They are no
    PLC addresses: the PLC adds its own start address for that area, so with
    500, byte 14, bit 7 of an output is `%I514.7`."""
    byte: int
    bit: int
    def __init__(self, *, byte: int, bit: int) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, byte: int = ..., bit: int = ...) -> ProfinetAddress:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, byte: int = ..., bit: int = ...) -> ProfinetAddress:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ModbusAddress(object):
    """Places one MODBUS IO in NOVA's MODBUS device."""
    area: ModbusArea
    address: int
    byte_order: ModbusByteOrder
    def __init__(self, *, area: ModbusArea, address: int, byte_order: ModbusByteOrder) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, area: ModbusArea = ..., address: int = ..., byte_order: ModbusByteOrder = ...) -> ModbusAddress:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, area: ModbusArea = ..., address: int = ..., byte_order: ModbusByteOrder = ...) -> ModbusAddress:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class Snap7Address(object):
    """Places one Snap7 IO in the PLC's memory."""
    area: Snap7Area
    db_number: typing.Optional[int]
    byte: int
    bit: int
    def __init__(self, *, area: Snap7Area, db_number: typing.Optional[int], byte: int, bit: int) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, area: Snap7Area = ..., db_number: typing.Optional[int] = ..., byte: int = ..., bit: int = ...) -> Snap7Address:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, area: Snap7Area = ..., db_number: typing.Optional[int] = ..., byte: int = ..., bit: int = ...) -> Snap7Address:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class IoDescription(object):
    """Describes one IO as NOVA does."""
    io: str
    name: str
    group: typing.Optional[str]
    direction: IoDirection
    value_type: IoValueType
    unit: typing.Optional[str]
    min: typing.Optional[IoValue]
    max: typing.Optional[IoValue]
    address: typing.Optional[BusAddress]
    def __init__(self, *, io: str, name: str, group: typing.Optional[str], direction: IoDirection, value_type: IoValueType, unit: typing.Optional[str], min: typing.Optional[IoValue], max: typing.Optional[IoValue], address: typing.Optional[BusAddress] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, io: str = ..., name: str = ..., group: typing.Optional[str] = ..., direction: IoDirection = ..., value_type: IoValueType = ..., unit: typing.Optional[str] = ..., min: typing.Optional[IoValue] = ..., max: typing.Optional[IoValue] = ..., address: typing.Optional[BusAddress] = ...) -> IoDescription:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, io: str = ..., name: str = ..., group: typing.Optional[str] = ..., direction: IoDirection = ..., value_type: IoValueType = ..., unit: typing.Optional[str] = ..., min: typing.Optional[IoValue] = ..., max: typing.Optional[IoValue] = ..., address: typing.Optional[BusAddress] = ...) -> IoDescription:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class JointCommand(object):
    """One cycle's command for a motion group.

    In Python it unpacks as `(positions, velocities)`."""
    positions: typing.List[float]
    velocities: typing.Optional[typing.List[float]]
    def __init__(self, *, positions: typing.List[float], velocities: typing.Optional[typing.List[float]]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, positions: typing.List[float] = ..., velocities: typing.Optional[typing.List[float]] = ...) -> JointCommand:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, positions: typing.List[float] = ..., velocities: typing.Optional[typing.List[float]] = ...) -> JointCommand:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class JointState(object):
    """The simulated joints of a motion group, reported each cycle.

    In Python it unpacks as `(positions, velocities)`."""
    positions: typing.List[float]
    velocities: typing.List[float]
    def __init__(self, *, positions: typing.List[float], velocities: typing.List[float]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, positions: typing.List[float] = ..., velocities: typing.List[float] = ...) -> JointState:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, positions: typing.List[float] = ..., velocities: typing.List[float] = ...) -> JointState:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class LimitsOverride(object):
    """Limits for the motion to a pose, as the API's `LimitsOverride`. A limit
    left `None` is the motion group's own."""
    joint_velocity_limits: typing.Optional[typing.List[float]]
    joint_acceleration_limits: typing.Optional[typing.List[float]]
    joint_jerk_limits: typing.Optional[typing.List[float]]
    tcp_velocity_limit: typing.Optional[float]
    tcp_acceleration_limit: typing.Optional[float]
    tcp_jerk_limit: typing.Optional[float]
    tcp_orientation_velocity_limit: typing.Optional[float]
    tcp_orientation_acceleration_limit: typing.Optional[float]
    tcp_orientation_jerk_limit: typing.Optional[float]
    def __init__(self, *, joint_velocity_limits: typing.Optional[typing.List[float]] = ..., joint_acceleration_limits: typing.Optional[typing.List[float]] = ..., joint_jerk_limits: typing.Optional[typing.List[float]] = ..., tcp_velocity_limit: typing.Optional[float] = ..., tcp_acceleration_limit: typing.Optional[float] = ..., tcp_jerk_limit: typing.Optional[float] = ..., tcp_orientation_velocity_limit: typing.Optional[float] = ..., tcp_orientation_acceleration_limit: typing.Optional[float] = ..., tcp_orientation_jerk_limit: typing.Optional[float] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, joint_velocity_limits: typing.Optional[typing.List[float]] = ..., joint_acceleration_limits: typing.Optional[typing.List[float]] = ..., joint_jerk_limits: typing.Optional[typing.List[float]] = ..., tcp_velocity_limit: typing.Optional[float] = ..., tcp_acceleration_limit: typing.Optional[float] = ..., tcp_jerk_limit: typing.Optional[float] = ..., tcp_orientation_velocity_limit: typing.Optional[float] = ..., tcp_orientation_acceleration_limit: typing.Optional[float] = ..., tcp_orientation_jerk_limit: typing.Optional[float] = ...) -> LimitsOverride:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, joint_velocity_limits: typing.Optional[typing.List[float]] = ..., joint_acceleration_limits: typing.Optional[typing.List[float]] = ..., joint_jerk_limits: typing.Optional[typing.List[float]] = ..., tcp_velocity_limit: typing.Optional[float] = ..., tcp_acceleration_limit: typing.Optional[float] = ..., tcp_jerk_limit: typing.Optional[float] = ..., tcp_orientation_velocity_limit: typing.Optional[float] = ..., tcp_orientation_acceleration_limit: typing.Optional[float] = ..., tcp_orientation_jerk_limit: typing.Optional[float] = ...) -> LimitsOverride:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class MotionGroupTarget(object):
    """A motion group of a controller of a NOVA instance.

    In Python, for example:
    target = MotionGroupTarget(
    nova=NovaTarget(host="192.168.1.1"),
    cell="cell",
    controller="ur",
    motion_group="0@ur",
    )

    In Python its fields are checked as it is made."""
    nova: NovaTarget
    cell: str
    controller: str
    motion_group: str
    def __init__(self, *, nova: NovaTarget, cell: str, controller: str, motion_group: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, nova: NovaTarget = ..., cell: str = ..., controller: str = ..., motion_group: str = ...) -> MotionGroupTarget:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, nova: NovaTarget = ..., cell: str = ..., controller: str = ..., motion_group: str = ...) -> MotionGroupTarget:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class NovaFeature(object):
    """A feature flag of an instance, from `GET /api/v2/system/features`."""
    name: str
    enabled: bool
    def __init__(self, *, name: str, enabled: bool) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, name: str = ..., enabled: bool = ...) -> NovaFeature:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, name: str = ..., enabled: bool = ...) -> NovaFeature:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class NovaCompatibility(object):
    """Whether this SDK release supports an instance's NOVA version, from
    `check_nova`."""
    version: str
    status: NovaSupport
    reason: str
    features: typing.List[NovaFeature]
    features_error: typing.Optional[str]
    def __init__(self, *, version: str, status: NovaSupport, reason: str, features: typing.List[NovaFeature], features_error: typing.Optional[str]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, version: str = ..., status: NovaSupport = ..., reason: str = ..., features: typing.List[NovaFeature] = ..., features_error: typing.Optional[str] = ...) -> NovaCompatibility:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, version: str = ..., status: NovaSupport = ..., reason: str = ..., features: typing.List[NovaFeature] = ..., features_error: typing.Optional[str] = ...) -> NovaCompatibility:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class Payload(object):
    """A payload the robot carries while planning."""
    name: str
    mass: float
    def __init__(self, *, name: str, mass: float) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, name: str = ..., mass: float = ...) -> Payload:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, name: str = ..., mass: float = ...) -> Payload:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class PlanResult(object):
    """How a plan went, as `plan_explained` returns it. It holds the trajectory,
    or what the plan failed with and why."""
    trajectory: typing.Optional[JointTrajectory]
    error: typing.Optional[NovaError]
    failure: typing.Optional[PlanFailure]
    def __init__(self, *, trajectory: typing.Optional[JointTrajectory], error: typing.Optional[NovaError], failure: typing.Optional[PlanFailure]) -> None:
        ...
    @property
    def error_message(self) -> str:
        """`error` as text: its message, or `""` when `error` is `None`."""
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, trajectory: typing.Optional[JointTrajectory] = ..., error: typing.Optional[NovaError] = ..., failure: typing.Optional[PlanFailure] = ...) -> PlanResult:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, trajectory: typing.Optional[JointTrajectory] = ..., error: typing.Optional[NovaError] = ..., failure: typing.Optional[PlanFailure] = ...) -> PlanResult:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class Pose6(object):
    """A 6-DOF pose the way the NOVA API speaks it. `position` is `[x, y, z]` in
    millimetres. `orientation` is `[rx, ry, rz]`, a rotation vector in
    radians. Both are relative to the robot's base (link 0)."""
    position: typing.List[float]
    orientation: typing.List[float]
    def __init__(self, *, position: typing.List[float], orientation: typing.List[float]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, position: typing.List[float] = ..., orientation: typing.List[float] = ...) -> Pose6:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, position: typing.List[float] = ..., orientation: typing.List[float] = ...) -> Pose6:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class PoseSpec(object):
    """One pose of a plan, as the caller gives it: where the TCP should be and
    how to get there. `PoseSpec(pose=Pose6(position=[x, y, z],
    orientation=[rx, ry, rz]))` is a Cartesian PTP to it with the planner's
    TCP, blending and limits."""
    pose: Pose6
    scene_ref: str
    name: str
    motion_type: typing.Optional[MotionType]
    tcp: typing.Optional[str]
    blending: typing.Optional[Blending]
    limits_override: typing.Optional[LimitsOverride]
    def __init__(self, *, pose: Pose6, scene_ref: str = '', name: str = '', motion_type: typing.Optional[MotionType] = ..., tcp: typing.Optional[str] = ..., blending: typing.Optional[Blending] = ..., limits_override: typing.Optional[LimitsOverride] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, pose: Pose6 = ..., scene_ref: str = ..., name: str = ..., motion_type: typing.Optional[MotionType] = ..., tcp: typing.Optional[str] = ..., blending: typing.Optional[Blending] = ..., limits_override: typing.Optional[LimitsOverride] = ...) -> PoseSpec:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, pose: Pose6 = ..., scene_ref: str = ..., name: str = ..., motion_type: typing.Optional[MotionType] = ..., tcp: typing.Optional[str] = ..., blending: typing.Optional[Blending] = ..., limits_override: typing.Optional[LimitsOverride] = ...) -> PoseSpec:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class PoseIk(object):
    """What the planner knows of a pose's inverse kinematics, and which
    solution is selected."""
    joint_configs: typing.List[typing.List[float]]
    selected_config: int
    reachable: typing.Optional[bool]
    def __init__(self, *, joint_configs: typing.List[typing.List[float]] = ..., selected_config: int = 0, reachable: typing.Optional[bool] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, joint_configs: typing.List[typing.List[float]] = ..., selected_config: int = ..., reachable: typing.Optional[bool] = ...) -> PoseIk:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, joint_configs: typing.List[typing.List[float]] = ..., selected_config: int = ..., reachable: typing.Optional[bool] = ...) -> PoseIk:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class PlannedPose(object):
    """A pose of the planner. It holds the pose's id, the spec it was given and
    the IK the planner keeps for it. `poses()` gives it and `restore_poses`
    takes it back."""
    spec: PoseSpec
    id: int
    ik: PoseIk
    def __init__(self, *, spec: PoseSpec, id: int = 0, ik: PoseIk = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, spec: PoseSpec = ..., id: int = ..., ik: PoseIk = ...) -> PlannedPose:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, spec: PoseSpec = ..., id: int = ..., ik: PoseIk = ...) -> PlannedPose:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class PlannerSettings(object):
    """The planner's settings, all of them. `set_settings` replaces every field,
    so read `settings()`, change it and pass it back. `PlannerSettings()` is
    the defaults."""
    tcp: typing.Optional[str]
    collision_setup: typing.Optional[str]
    tcp_velocity_limit: typing.Optional[float]
    tcp_acceleration_limit: typing.Optional[float]
    auto_blending: bool
    blending_min_velocity_percent: int
    global_blending: typing.Optional[Blending]
    global_limits_override: typing.Optional[LimitsOverride]
    payload: typing.Optional[Payload]
    collision_free: typing.Optional[CollisionFree]
    execution: ExecutionSettings
    def __init__(self, *, tcp: typing.Optional[str] = ..., collision_setup: typing.Optional[str] = ..., tcp_velocity_limit: typing.Optional[float] = ..., tcp_acceleration_limit: typing.Optional[float] = ..., auto_blending: bool = False, blending_min_velocity_percent: int = 50, global_blending: typing.Optional[Blending] = ..., global_limits_override: typing.Optional[LimitsOverride] = ..., payload: typing.Optional[Payload] = ..., collision_free: typing.Optional[CollisionFree] = ..., execution: ExecutionSettings = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, tcp: typing.Optional[str] = ..., collision_setup: typing.Optional[str] = ..., tcp_velocity_limit: typing.Optional[float] = ..., tcp_acceleration_limit: typing.Optional[float] = ..., auto_blending: bool = ..., blending_min_velocity_percent: int = ..., global_blending: typing.Optional[Blending] = ..., global_limits_override: typing.Optional[LimitsOverride] = ..., payload: typing.Optional[Payload] = ..., collision_free: typing.Optional[CollisionFree] = ..., execution: ExecutionSettings = ...) -> PlannerSettings:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, tcp: typing.Optional[str] = ..., collision_setup: typing.Optional[str] = ..., tcp_velocity_limit: typing.Optional[float] = ..., tcp_acceleration_limit: typing.Optional[float] = ..., auto_blending: bool = ..., blending_min_velocity_percent: int = ..., global_blending: typing.Optional[Blending] = ..., global_limits_override: typing.Optional[LimitsOverride] = ..., payload: typing.Optional[Payload] = ..., collision_free: typing.Optional[CollisionFree] = ..., execution: ExecutionSettings = ...) -> PlannerSettings:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ProviderCount(object):
    """How many cloud instances a provider's portal listed in a reload. It
    unpacks as `(provider, count)`."""
    provider: str
    count: int
    def __init__(self, *, provider: str, count: int) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, provider: str = ..., count: int = ...) -> ProviderCount:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, provider: str = ..., count: int = ...) -> ProviderCount:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class ProviderFailure(object):
    """A provider a reload skipped, and why. It unpacks as
    `(provider, message, reason)`.

    The reasons are that the provider is not signed in ("no token
    available"), a refresh was refused, or the portal did not answer.
    `reason` says which."""
    provider: str
    message: str
    reason: ProviderFailureReason
    def __init__(self, *, provider: str, message: str, reason: ProviderFailureReason) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, provider: str = ..., message: str = ..., reason: ProviderFailureReason = ...) -> ProviderFailure:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, provider: str = ..., message: str = ..., reason: ProviderFailureReason = ...) -> ProviderFailure:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class Reconnect(object):
    """How a stream of the built-in kind connects again once it was lost or could
    not connect.

    It waits `first` seconds, doubled after each failure up to `max` (None: 10,
    or `first` when that is more). `jitter` (0 to 1) of each wait is taken off
    at random. It ends after `max_attempts` attempts in a row (None: no limit).
    An attempt counts as failed until a sample came.

    Every reason but `AUTH`, an invalid argument and a certificate refused is
    tried again. `NOT_FOUND` is tried again too. While it waits,
    `stream_state` says `RECONNECTING`, and `stream_reconnecting` is published
    with the reason. A `stop` wakes the wait. Once connected again, it
    publishes `stream_started` once more, as the same incarnation. `poll` and
    `peek` keep the last sample meanwhile.

    It is checked where it is used, and `NovaError.InvalidInput` is raised for
    values it can't use."""
    first: float
    max: typing.Optional[float]
    jitter: float
    max_attempts: typing.Optional[int]
    def __init__(self, *, first: float = 0.5, max: typing.Optional[float] = ..., jitter: float = 0.2, max_attempts: typing.Optional[int] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, first: float = ..., max: typing.Optional[float] = ..., jitter: float = ..., max_attempts: typing.Optional[int] = ...) -> Reconnect:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, first: float = ..., max: typing.Optional[float] = ..., jitter: float = ..., max_attempts: typing.Optional[int] = ...) -> Reconnect:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ReloadReport(object):
    """What `ProviderResolver.reload` did."""
    listed: typing.List[ProviderCount]
    failures: typing.List[ProviderFailure]
    skipped: typing.List[SkippedCloudEntry]
    def __init__(self, *, listed: typing.List[ProviderCount], failures: typing.List[ProviderFailure], skipped: typing.List[SkippedCloudEntry]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, listed: typing.List[ProviderCount] = ..., failures: typing.List[ProviderFailure] = ..., skipped: typing.List[SkippedCloudEntry] = ...) -> ReloadReport:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, listed: typing.List[ProviderCount] = ..., failures: typing.List[ProviderFailure] = ..., skipped: typing.List[SkippedCloudEntry] = ...) -> ReloadReport:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class Rgb(object):
    """A colour. Each channel is 0 to 255. It unpacks as `(r, g, b)`."""
    r: int
    g: int
    b: int
    def __init__(self, *, r: int, g: int, b: int) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, r: int = ..., g: int = ..., b: int = ...) -> Rgb:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, r: int = ..., g: int = ..., b: int = ...) -> Rgb:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __iter__(self) -> typing.Iterator[typing.Any]: ...

class SafetyZonePart(object):
    """One collider part of a zone, as the motion group description gives it."""
    key: str
    shape: SafetyZoneShape
    pose: Pose6
    margin: float
    def __init__(self, *, key: str, shape: SafetyZoneShape, pose: Pose6, margin: float) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, key: str = ..., shape: SafetyZoneShape = ..., pose: Pose6 = ..., margin: float = ...) -> SafetyZonePart:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, key: str = ..., shape: SafetyZoneShape = ..., pose: Pose6 = ..., margin: float = ...) -> SafetyZonePart:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class SafetyZone(object):
    """One safety zone of a motion group.

    A zone from the motion group description has `parts`. A zone a virtual
    controller reports has `geometry`. A zone both report has both: the same
    zone in two forms."""
    id: str
    name: str
    motion_group: str
    priority: typing.Optional[int]
    restricted: typing.Optional[bool]
    active: typing.Optional[bool]
    inverted: typing.Optional[bool]
    parts: typing.List[SafetyZonePart]
    geometry: typing.Optional[SafetyZoneGeometry]
    coordinate_system: typing.Optional[str]
    def __init__(self, *, id: str, name: str, motion_group: str, priority: typing.Optional[int], restricted: typing.Optional[bool], active: typing.Optional[bool], inverted: typing.Optional[bool], parts: typing.List[SafetyZonePart], geometry: typing.Optional[SafetyZoneGeometry], coordinate_system: typing.Optional[str]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, id: str = ..., name: str = ..., motion_group: str = ..., priority: typing.Optional[int] = ..., restricted: typing.Optional[bool] = ..., active: typing.Optional[bool] = ..., inverted: typing.Optional[bool] = ..., parts: typing.List[SafetyZonePart] = ..., geometry: typing.Optional[SafetyZoneGeometry] = ..., coordinate_system: typing.Optional[str] = ...) -> SafetyZone:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, id: str = ..., name: str = ..., motion_group: str = ..., priority: typing.Optional[int] = ..., restricted: typing.Optional[bool] = ..., active: typing.Optional[bool] = ..., inverted: typing.Optional[bool] = ..., parts: typing.List[SafetyZonePart] = ..., geometry: typing.Optional[SafetyZoneGeometry] = ..., coordinate_system: typing.Optional[str] = ...) -> SafetyZone:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class SkippedZone(object):
    """One zone, or one source of zones, left out or read only in part."""
    reason: SkipReason
    zone: typing.Optional[str]
    message: str
    def __init__(self, *, reason: SkipReason, zone: typing.Optional[str], message: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, reason: SkipReason = ..., zone: typing.Optional[str] = ..., message: str = ...) -> SkippedZone:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, reason: SkipReason = ..., zone: typing.Optional[str] = ..., message: str = ...) -> SkippedZone:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class SafetyZones(object):
    """The safety zones of one motion group, and what was left out."""
    zones: typing.List[SafetyZone]
    skipped: typing.List[SkippedZone]
    def __init__(self, *, zones: typing.List[SafetyZone], skipped: typing.List[SkippedZone]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, zones: typing.List[SafetyZone] = ..., skipped: typing.List[SkippedZone] = ...) -> SafetyZones:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, zones: typing.List[SafetyZone] = ..., skipped: typing.List[SkippedZone] = ...) -> SafetyZones:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class StartOptions(object):
    """How a registry start runs: the connector kind, what the stream sends, and
    what happens when it cannot connect.

    A start given no options uses the registry's
    (`set_default_start_options`), which are `StartOptions()` until set. A
    start given options uses those, whatever the registry's are. It is
    checked where it is used, and `NovaError.InvalidInput` is raised for
    values it can't use.

    options = StartOptions(reconnect=Reconnect(), connect_timeout=5.0)

    In Python its fields are checked as it is made."""
    kind: typing.Optional[str]
    joint_threshold: float
    response_rate: int
    connect_timeout: typing.Optional[float]
    reconnect: typing.Optional[Reconnect]
    def __init__(self, *, kind: typing.Optional[str] = ..., joint_threshold: float = 0.001, response_rate: int = 32, connect_timeout: typing.Optional[float] = ..., reconnect: typing.Optional[Reconnect] = ...) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, kind: typing.Optional[str] = ..., joint_threshold: float = ..., response_rate: int = ..., connect_timeout: typing.Optional[float] = ..., reconnect: typing.Optional[Reconnect] = ...) -> StartOptions:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, kind: typing.Optional[str] = ..., joint_threshold: float = ..., response_rate: int = ..., connect_timeout: typing.Optional[float] = ..., reconnect: typing.Optional[Reconnect] = ...) -> StartOptions:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class StreamStatus(object):
    """Where the last start of a scene ref is.

    It is never behind the start's events."""
    state: StreamState
    incarnation: int
    attempt: int
    reason: typing.Optional[StreamReason]
    message: str
    retry_in: typing.Optional[float]
    def __init__(self, *, state: StreamState, incarnation: int, attempt: int, reason: typing.Optional[StreamReason], message: str, retry_in: typing.Optional[float]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, state: StreamState = ..., incarnation: int = ..., attempt: int = ..., reason: typing.Optional[StreamReason] = ..., message: str = ..., retry_in: typing.Optional[float] = ...) -> StreamStatus:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, state: StreamState = ..., incarnation: int = ..., attempt: int = ..., reason: typing.Optional[StreamReason] = ..., message: str = ..., retry_in: typing.Optional[float] = ...) -> StreamStatus:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class SubscriptionStatus(object):
    """Holds a subscription's state, and why it failed."""
    state: SubscriptionState
    error: typing.Optional[str]
    reason: typing.Optional[StreamReason]
    def __init__(self, *, state: SubscriptionState, error: typing.Optional[str], reason: typing.Optional[StreamReason]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, state: SubscriptionState = ..., error: typing.Optional[str] = ..., reason: typing.Optional[StreamReason] = ...) -> SubscriptionStatus:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, state: SubscriptionState = ..., error: typing.Optional[str] = ..., reason: typing.Optional[StreamReason] = ...) -> SubscriptionStatus:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class SupportedNova(object):
    """The NOVA versions this SDK release supports, from `supported_nova`."""
    minimum_os_version: str
    api_version: str
    def __init__(self, *, minimum_os_version: str, api_version: str) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, minimum_os_version: str = ..., api_version: str = ...) -> SupportedNova:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, minimum_os_version: str = ..., api_version: str = ...) -> SupportedNova:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class TomlReport(object):
    """Reports what `AuthConfigStore.load_toml` did.

    It lists the identifiers loaded, in file order, and a note for each entry
    skipped or replaced."""
    loaded: typing.List[str]
    warnings: typing.List[str]
    def __init__(self, *, loaded: typing.List[str], warnings: typing.List[str]) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, loaded: typing.List[str] = ..., warnings: typing.List[str] = ...) -> TomlReport:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, loaded: typing.List[str] = ..., warnings: typing.List[str] = ...) -> TomlReport:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

class ValidHost(object):
    """A host a user entered, checked.

    It is what the other calls take."""
    host: str
    secure: bool
    def __init__(self, *, host: str, secure: bool) -> None:
        ...
    def __getitem__(self, key: str) -> typing.Any: ...
    def get(self, key: str, default: typing.Any = None) -> typing.Any:
        """The field `key`, or `default` when the record has no such field."""
    def __contains__(self, key: object) -> bool: ...
    def keys(self) -> list[str]:
        """The names of the fields."""
    def items(self) -> list[tuple[str, typing.Any]]:
        """The `(name, value)` pairs of the fields."""
    def values(self) -> list[typing.Any]:
        """The values of the fields."""
    def asdict(self) -> dict[str, typing.Any]:
        """The fields as plain Python values, for `json.dumps`: a record a dict,
        an enum its lower-case name, an `IoValue` its value."""
    def replace(self, *, host: str = ..., secure: bool = ...) -> ValidHost:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""
    def __replace__(self, *, host: str = ..., secure: bool = ...) -> ValidHost:
        """A copy with the fields named changed, the others as they are, as
        `dataclasses.replace` (and `copy.replace` from Python 3.13) gives one."""

def check_nova(target: NovaTarget) -> NovaCompatibility:
    """Asks the instance `target` for its NOVA version and features, and places
    the version against the minimum of `supported_nova`.

    A failed version probe raises as `probe_version` does, and nothing else
    raises. A 404 on the features gives empty `features`; any other failure
    of that request gives empty `features` and says why in `features_error`.
    The call blocks for at most 6 s (3 s for each of the two requests), and
    Ctrl+C ends the wait."""
    ...

async def check_nova_async(target: NovaTarget) -> NovaCompatibility:
    """`check_nova` to await.

    Cancelling the task cancels the request under way."""
    ...

def classify_nova_version(version: str) -> NovaCompatibility:
    """Places the NOVA `version` against the minimum of `supported_nova`,
    without asking an instance.

    `version` is what `probe_version` returned, such as `26.9.0-107`. A host
    that probes through its own networking uses this. `features` of the
    answer is empty."""
    ...

def decimate_indices(n: int, max_points: int) -> typing.List[int]:
    """Returns the indices of a uniform sample of `n` items, and keeps the first
    and the last. Sample parallel lists, such as joint positions and their
    times, with the same indices. It raises `NovaError.InvalidInput` for a
    sample of more than 2**24 points."""
    ...

def default_auth_config_entry() -> AuthConfigEntry:
    """Returns the entry of the built-in production NOVA provider: the
    identifier `default`, shown as `NOVA (Default)`.

    Its config is `AuthConfig.nova_default()`. Tokens stored under its
    identifier belong to it."""
    ...

def discover_cells(target: NovaTarget) -> typing.List[DiscoveredCell]:
    """Returns the cell, controller and motion-group tree of the instance
    `target`.

    The call blocks, and Ctrl+C ends the wait."""
    ...

async def discover_cells_async(target: NovaTarget) -> typing.List[DiscoveredCell]:
    """`discover_cells` to await.

    Cancelling the task cancels its requests."""
    ...

def discover_instance(bus: EventBus, target: NovaTarget) -> DiscoveredInstance:
    """Returns the version and the cells of the instance `target`, and reports
    on `bus` as it goes.

    It publishes `instance_reachable` or `instance_unreachable`, then
    `discovery_completed` or `discovery_failed`. The call blocks, and Ctrl+C
    ends the wait."""
    ...

async def discover_instance_async(bus: EventBus, target: NovaTarget) -> DiscoveredInstance:
    """`discover_instance` to await.

    The events are published as it goes. Cancelling the task cancels the
    request under way."""
    ...

def is_cloud_host(host: str) -> bool:
    """Whether `host` is a NOVA cloud instance.

    The check uses the domain alone and makes no network access."""
    ...

def list_cloud_instances(config: AuthConfig, auth_config_id: str, token: str) -> CloudInstanceList:
    """Lists the cloud instances `token` may see on `config`'s portal, tagged
    with `auth_config_id`.

    The call blocks, and Ctrl+C ends the wait.

    Deprecated, use `Session.list_cloud_instances`; it is removed in a later release."""
    ...

async def list_cloud_instances_async(config: AuthConfig, auth_config_id: str, token: str) -> CloudInstanceList:
    """`list_cloud_instances` to await.

    Cancelling the task cancels the request.

    Deprecated, use `Session.list_cloud_instances_async`; it is removed in a later release."""
    ...

def normalize_host(host: str) -> str:
    """Returns `host` in its comparable `hostname[:port]` form.

    The scheme, the path and surrounding whitespace are dropped, and the host
    is lowercased. Use the result for comparing only. It is never sent."""
    ...

def prepare_external_control(target: ControllerTarget) -> ExternalControl:
    """Puts a virtual controller into control mode, which the external joints
    stream needs, and blocks until the switch is done.

    The switch sets the controller's default mode and outlasts the stream.
    Call `restore()` on the result when done. Ctrl+C ends the wait."""
    ...

async def prepare_external_control_async(target: ControllerTarget) -> ExternalControl:
    """`prepare_external_control` to await: puts a virtual controller into
    control mode, which the external joints stream needs.

    The switch sets the controller's default mode and outlasts the stream.
    Await `restore_async()` on the result when done. Cancelling it gives up
    the request under way; a switch already sent may have happened."""
    ...

def probe_version(target: NovaTarget) -> str:
    """Returns the NOVA version the instance `target` reports.

    The call blocks, and Ctrl+C ends the wait."""
    ...

async def probe_version_async(target: NovaTarget) -> str:
    """`probe_version` to await.

    Cancelling the task cancels the request. Like every `*_async` function it
    is a coroutine of the generated code, and awaiting it outside a running
    loop raises."""
    ...

def safety_zones(target: MotionGroupTarget) -> SafetyZones:
    """Returns the safety zones of the motion group `target`.

    It reads the motion group's description, and the controller and its
    description. A virtual controller that supports safety zones is then
    asked for its own zones, which are merged in: a zone both report counts
    once. A zone that cannot be read is left out, and so are the controller's
    own zones when it does not answer in time. `skipped` says what was left
    out and why.

    Sizes and coordinates pass through as NOVA gives them, unchecked. Ids are
    compared as text, so `07` and `7` are two zones.

    A description that cannot be read fails the call with its `NovaError`.
    The call blocks for at most 20 s."""
    ...

async def safety_zones_async(target: MotionGroupTarget) -> SafetyZones:
    """`safety_zones` to await.

    Cancelling the task cancels its requests."""
    ...

def segment_speeds(poses: typing.List[typing.List[float]], times: typing.List[float]) -> typing.List[float]:
    """Returns the TCP's Cartesian speeds in mm/s between consecutive poses
    (`[x, y, z, rx, ry, rz]`, in mm). It takes one time in seconds per pose
    and returns one speed fewer than poses. It raises `NovaError.InvalidInput`
    for a pose without 6 numbers or for a count of times that differs."""
    ...

def set_controller_mode(target: ControllerTarget, mode: str) -> None:
    """Sets a controller's default mode, `MODE_MONITOR` or `MODE_CONTROL`, and
    blocks until it is set.

    `ExternalControl.restore()` hands back the mode a
    `prepare_external_control` replaced. Ctrl+C ends the wait."""
    ...

async def set_controller_mode_async(target: ControllerTarget, mode: str) -> None:
    """`set_controller_mode` to await: sets a controller's default mode,
    `MODE_MONITOR` or `MODE_CONTROL`."""
    ...

def set_instance_status(config: AuthConfig, instance_id: str, token: str, status: InstanceStatus) -> None:
    """Starts or stops a cloud instance through `config`'s portal.

    The call blocks, and Ctrl+C ends the wait. The request may still land.

    Deprecated, use `Session.set_instance_status`; it is removed in a later release."""
    ...

async def set_instance_status_async(config: AuthConfig, instance_id: str, token: str, status: InstanceStatus) -> None:
    """`set_instance_status` to await.

    Cancelling the task cancels the request. Whether the portal acted on the
    request by then is up to the portal.

    Deprecated, use `Session.set_instance_status_async`; it is removed in a later release."""
    ...

def set_runtime_threads(threads: int) -> None:
    """Sets how many worker threads the SDK's runtime gets (default 2, named
    `nova-sdk-*`).

    You can set it only before the first network use, or after a
    `shutdown()`. It raises `NovaError.InvalidState` while the runtime runs,
    and `NovaError.InvalidInput` for 0."""
    ...

def set_user_agent(products: typing.List[str] = ...) -> None:
    """Names the host application in every request to NOVA.

    `products` are `"name/version"` strings, such as
    `["blender-extension/2.28.0", "Blender/5.2.2"]`. They go first, in their
    order, then `nova-sim-sdk/<version>` and the platform. Together they form
    the `User-Agent` of every HTTP request and WebSocket handshake, and the
    name of the NATS connection. An empty list goes back to the SDK's alone.

    Names and versions are HTTP tokens: letters, digits and
    ``!#$%&'*+-.^_`|~``, and neither is empty. One that is not a token raises
    `NovaError.InvalidInput` that names it, and so does a whole `User-Agent`
    longer than 512 bytes. After an error the setting stays as it was. The setting is process-wide, so set it once at start-up."""
    ...

def shutdown(timeout: typing.Optional[float] = ...) -> None:
    """Stops everything the SDK runs and joins its threads.

    That is every stream, subscription, event delivery and request of the
    objects made so far. It waits at most `timeout` seconds (`None`: 2).
    Infinity, or a timeout too large for a deadline, means no limit. It never
    waits for work on the calling thread, so a call from inside an event
    callback returns at once.

    It runs by itself at interpreter exit. Call it yourself from a Blender
    add-on's `unregister()` or a Kit extension's shutdown, because an embedded
    interpreter may never run `atexit`.

    A forked child (`os.fork()`) runs its own hook, not this one. The parent's
    objects answer closed there, and new ones work.

    Calling it again is harmless. Afterwards the objects made before raise
    `NovaError.Closed` for every call that would start work, and their event
    streams end. Objects made afterwards work."""
    ...

def speeds_to_colors(speeds: typing.List[float], reference_speed: typing.Optional[float] = ...) -> typing.List[Rgb]:
    """Returns speeds as colours from red (slow) to green (fast). They are
    measured against `reference_speed`, for example the TCP limit, or against
    the fastest speed when there is none."""
    ...

def supported_nova() -> SupportedNova:
    """Returns the NOVA versions this SDK release supports.

    The answer is fixed at build time and never touches the network."""
    ...

def user_agent() -> str:
    """Returns the `User-Agent` the SDK sends now, such as
    `blender-extension/2.28.0 nova-sim-sdk/0.7.0 (linux; x86_64)`.

    Pass it to your own HTTP clients, so that every request of the application
    carries it."""
    ...

def validate_host(host: str) -> ValidHost:
    """Checks a user-entered host.

    Returns the bare `hostname[:port]` the other calls take, and whether to
    use TLS. Raises `NovaError.InvalidInput` for a URL with a path, another
    scheme, a bad port or no host at all."""
    ...

def weighted_joint_distance(a: typing.List[float], b: typing.List[float]) -> float:
    """Returns the weighted L2 distance of two joint lists. Base joints weigh
    more. It raises `NovaError.InvalidInput` for lists of different lengths."""
    ...

class AuthConfig(AuthConfigProtocol):
    """An OAuth2 provider (Auth0 or Entra ID) for the device authorization grant.

    Construct it with `AuthConfig.auth0(...)` or `AuthConfig.entra_id(...)`."""
    @classmethod
    def auth0(cls, domain: str, client_id: str, audience: typing.Optional[str] = ..., scope: str = 'openid profile email offline_access') -> AuthConfig:
        """Creates an Auth0 provider config from the tenant's sign-in `domain`
        (no scheme), the application's `client_id`, the API `audience` to ask a
        token for, and the scopes.
    
        For a test against a local server, such as the stand-in, `domain` may
        be `http://` and a loopback host (`127.0.0.1`, `[::1]` or
        `localhost`). Its portal is then the same host.
    
        It raises `NovaError.InvalidInput` for a config that cannot be used."""
        ...
    @classmethod
    def entra_id(cls, domain: str, tenant_id: str, client_id: str, scope: str = 'openid profile email offline_access') -> AuthConfig:
        """Creates a Microsoft Entra ID provider config from the portal API's
        host and path `domain`, the `tenant_id`, the application's `client_id`
        and the scopes.
    
        It raises `NovaError.InvalidInput` for a config that cannot be used."""
        ...
    @classmethod
    def nova_default(cls) -> AuthConfig:
        """Returns the production NOVA portal's Auth0 provider, for a host whose
        user configured none.
    
        `default_auth_config_entry()` names its identifier and display name."""
        ...
    def portal_api_url(self) -> str:
        """Returns the base URL of the NOVA portal (control-plane) API for this
        provider."""
        ...

class AuthConfigProtocol(typing.Protocol):
    """An OAuth2 provider (Auth0 or Entra ID) for the device authorization grant.

    Construct it with `AuthConfig.auth0(...)` or `AuthConfig.entra_id(...)`."""
    def portal_api_url(self) -> str:
        """Returns the base URL of the NOVA portal (control-plane) API for this
        provider."""
        ...

class AuthConfigStore(AuthConfigStoreProtocol):
    """The OAuth providers an application can sign in against, keyed by an
    `identifier` of its choosing.

    Populate it from a shipped config file, from code, or both. The file is an
    `authentication.toml` of `[[wandelbots.environments]]` tables, where
    `provider` is auth0 when left out. An `add` replaces a file entry with the
    same identifier.

    This is deployment configuration, not user data. The store never writes
    anything to disk.

    configs = AuthConfigStore()
    report = configs.load_toml_file("config/authentication.toml")
    configs.add("my-env", "My Environment",
    AuthConfig.auth0("auth.example.com", "abc"))
    for entry in configs.entries():          # a provider picker
    print(entry.identifier, entry.name)
    token = store.auth_token(configs.get("my-env"), "my-env")"""
    def __init__(self) -> None:
        """Creates an empty store."""
        ...
    def add(self, identifier: str, name: str, config: AuthConfig) -> None:
        """Stores `config` under `identifier` (trimmed), shown as `name` (the
        identifier when empty).
    
        It replaces an entry with the same identifier in its place. It raises
        `NovaError.InvalidInput` for an identifier that is no name: an empty
        one, or one with a control character."""
        ...
    def add_default_if_empty(self) -> bool:
        """Adds the built-in production NOVA provider
        (`default_auth_config_entry()`) when the store holds no provider.
    
        It returns whether it added it. A store with any provider keeps what
        it has. Loading a TOML never adds it: call this after loading."""
        ...
    def clear(self) -> None:
        """Drops every provider."""
        ...
    def entries(self) -> typing.List[AuthConfigEntry]:
        """Returns every provider, in file and insertion order, as a provider
        picker lists them. Never waits, and keeps the GIL."""
        ...
    def get(self, identifier: str) -> typing.Optional[AuthConfig]:
        """Returns the `AuthConfig` stored under `identifier`, to pass to
        `CredentialStore`'s token calls, or `None` if there is none. Never
        waits, and keeps the GIL."""
        ...
    def identifiers(self) -> typing.List[str]:
        """Returns the identifiers, in the order of `entries()`. Never waits, and
        keeps the GIL."""
        ...
    def is_empty(self) -> bool:
        """Returns whether the store holds none. Never waits, and keeps the GIL."""
        ...
    def len(self) -> int:
        """Returns how many providers the store holds. It is `len()` because
        UniFFI gives a class no `__len__`. Never waits, and keeps the GIL."""
        ...
    def load_toml(self, toml: str) -> TomlReport:
        """Loads the `[[wandelbots.environments]]` entries of a TOML text and
        merges them into what the store holds.
    
        It skips an entry it cannot use and adds a warning. It raises
        `NovaError.InvalidInput` only for text that is no TOML."""
        ...
    def load_toml_file(self, path: str) -> TomlReport:
        """`load_toml` for a file, such as an application's
        `config/authentication.toml`.
    
        It raises `NovaError.Storage` for a file it cannot read."""
        ...
    def remove(self, identifier: str) -> None:
        """Drops the provider `identifier`, if there is one."""
        ...
    def __len__(self) -> int: ...

class AuthConfigStoreProtocol(typing.Protocol):
    """The OAuth providers an application can sign in against, keyed by an
    `identifier` of its choosing.

    Populate it from a shipped config file, from code, or both. The file is an
    `authentication.toml` of `[[wandelbots.environments]]` tables, where
    `provider` is auth0 when left out. An `add` replaces a file entry with the
    same identifier.

    This is deployment configuration, not user data. The store never writes
    anything to disk.

    configs = AuthConfigStore()
    report = configs.load_toml_file("config/authentication.toml")
    configs.add("my-env", "My Environment",
    AuthConfig.auth0("auth.example.com", "abc"))
    for entry in configs.entries():          # a provider picker
    print(entry.identifier, entry.name)
    token = store.auth_token(configs.get("my-env"), "my-env")"""
    def add(self, identifier: str, name: str, config: AuthConfig) -> None:
        """Stores `config` under `identifier` (trimmed), shown as `name` (the
        identifier when empty).
    
        It replaces an entry with the same identifier in its place. It raises
        `NovaError.InvalidInput` for an identifier that is no name: an empty
        one, or one with a control character."""
        ...
    def add_default_if_empty(self) -> bool:
        """Adds the built-in production NOVA provider
        (`default_auth_config_entry()`) when the store holds no provider.
    
        It returns whether it added it. A store with any provider keeps what
        it has. Loading a TOML never adds it: call this after loading."""
        ...
    def clear(self) -> None:
        """Drops every provider."""
        ...
    def entries(self) -> typing.List[AuthConfigEntry]:
        """Returns every provider, in file and insertion order, as a provider
        picker lists them. Never waits, and keeps the GIL."""
        ...
    def get(self, identifier: str) -> typing.Optional[AuthConfig]:
        """Returns the `AuthConfig` stored under `identifier`, to pass to
        `CredentialStore`'s token calls, or `None` if there is none. Never
        waits, and keeps the GIL."""
        ...
    def identifiers(self) -> typing.List[str]:
        """Returns the identifiers, in the order of `entries()`. Never waits, and
        keeps the GIL."""
        ...
    def is_empty(self) -> bool:
        """Returns whether the store holds none. Never waits, and keeps the GIL."""
        ...
    def len(self) -> int:
        """Returns how many providers the store holds. It is `len()` because
        UniFFI gives a class no `__len__`. Never waits, and keeps the GIL."""
        ...
    def load_toml(self, toml: str) -> TomlReport:
        """Loads the `[[wandelbots.environments]]` entries of a TOML text and
        merges them into what the store holds.
    
        It skips an entry it cannot use and adds a warning. It raises
        `NovaError.InvalidInput` only for text that is no TOML."""
        ...
    def load_toml_file(self, path: str) -> TomlReport:
        """`load_toml` for a file, such as an application's
        `config/authentication.toml`.
    
        It raises `NovaError.Storage` for a file it cannot read."""
        ...
    def remove(self, identifier: str) -> None:
        """Drops the provider `identifier`, if there is one."""
        ...

class CallCancel(CallCancelProtocol):
    """Gives up the blocking call it is passed to, as cancelling the task
    of an awaitable does where the binding has one.

    It gives up a blocking `TrajectoryPlanner.plan()`,
    `plan_from_current()` or `plan_explained()`, never another caller's
    plan, unlike `cancel_plan()`. In a build without awaitables (C++) it
    also gives up the `*_with_cancel` calls.

    cancel = CallCancel()
    threading.Timer(5.0, cancel.cancel).start()
    planner.plan(cancel)   # NovaError.Cancelled after 5 s

    You can call `cancel()` from any thread. The request under way is
    given up, and the call raises `NovaError.Cancelled`. The cancel
    stays: a later call given the same `CallCancel` raises at once, so
    make one per call."""
    def __init__(self) -> None:
        """Makes a `CallCancel` that is not cancelled yet."""
        ...
    def cancel(self) -> None:
        """Gives the call up. It never waits."""
        ...
    def is_cancelled(self) -> bool:
        """Returns whether `cancel()` was called. It never waits, and it keeps
        the GIL."""
        ...

class CallCancelProtocol(typing.Protocol):
    """Gives up the blocking call it is passed to, as cancelling the task
    of an awaitable does where the binding has one.

    It gives up a blocking `TrajectoryPlanner.plan()`,
    `plan_from_current()` or `plan_explained()`, never another caller's
    plan, unlike `cancel_plan()`. In a build without awaitables (C++) it
    also gives up the `*_with_cancel` calls.

    cancel = CallCancel()
    threading.Timer(5.0, cancel.cancel).start()
    planner.plan(cancel)   # NovaError.Cancelled after 5 s

    You can call `cancel()` from any thread. The request under way is
    given up, and the call raises `NovaError.Cancelled`. The cancel
    stays: a later call given the same `CallCancel` raises at once, so
    make one per call."""
    def cancel(self) -> None:
        """Gives the call up. It never waits."""
        ...
    def is_cancelled(self) -> bool:
        """Returns whether `cancel()` was called. It never waits, and it keeps
        the GIL."""
        ...

class EventStream(EventStreamProtocol):
    """The stream `EventBus.events()` returns: the events published since, in
    order, to await.

    Use `async for event in stream` or `await stream.next_event()`. The
    package makes both of `wait_event` and `take_event`, so a task cancelled
    after an event came takes nothing, and the event comes next. The stream
    ends once it is closed (`close()`, `async with`, a `shutdown()`) and
    empty."""
    def close(self) -> None:
        """Unsubscribes. The events queued can still be taken, then the stream
        ends."""
        ...
    def dropped_count(self) -> int:
        """Returns how many events the bound lost. The oldest go once
        `max_queued` wait."""
        ...
    def queued_count(self) -> int:
        """Returns how many events wait to be taken."""
        ...
    def take_event(self) -> typing.Optional[Event]:
        """Takes the oldest event, if there is one.
    
        It is synchronous, so nothing can cancel it halfway."""
        ...
    async def wait_event(self) -> bool:
        """Waits until an event is there to take (True) or the stream is closed
        and empty (False).
    
        It takes nothing, so a cancelled wait loses nothing."""
        ...
    def __enter__(self) -> typing.Self: ...
    def __exit__(self, *args: object) -> None: ...
    async def aclose(self) -> None:
        """`close()`, from a coroutine (`contextlib.aclosing`)."""
    async def __aenter__(self) -> typing.Self: ...
    async def __aexit__(self, *args: object) -> None: ...
    async def next_event(self) -> typing.Optional[Event]:
        """`wait_event()`, then `take_event()` in the same step: the next one, or None
        once there is nothing more. A cancelled await took nothing."""
    def __aiter__(self) -> typing.Self: ...
    async def __anext__(self) -> Event: ...

class EventStreamProtocol(typing.Protocol):
    """The stream `EventBus.events()` returns: the events published since, in
    order, to await.

    Use `async for event in stream` or `await stream.next_event()`. The
    package makes both of `wait_event` and `take_event`, so a task cancelled
    after an event came takes nothing, and the event comes next. The stream
    ends once it is closed (`close()`, `async with`, a `shutdown()`) and
    empty."""
    def close(self) -> None:
        """Unsubscribes. The events queued can still be taken, then the stream
        ends."""
        ...
    def dropped_count(self) -> int:
        """Returns how many events the bound lost. The oldest go once
        `max_queued` wait."""
        ...
    def queued_count(self) -> int:
        """Returns how many events wait to be taken."""
        ...
    def take_event(self) -> typing.Optional[Event]:
        """Takes the oldest event, if there is one.
    
        It is synchronous, so nothing can cancel it halfway."""
        ...
    async def wait_event(self) -> bool:
        """Waits until an event is there to take (True) or the stream is closed
        and empty (False).
    
        It takes nothing, so a cancelled wait loses nothing."""
        ...

class EventBus(EventBusProtocol):
    """The fan-out point for SDK events.

    Attach it to the components that publish, such as `discover_instance` and
    `CredentialStore.set_event_bus`. You then see their activity in one place.
    The bus delivers in three ways. Pick one per frontend, because every event
    goes to each.

    - `subscribe(callback)`: the callback runs on the bus's own thread
    (`nova-events`), one event at a time, in publish order. It never runs
    inside the call that published. `wait_delivered()` waits until the
    callbacks saw what was published so far.
    - `subscribe(callback, Delivery.DISPATCH)`: the callback runs only inside
    `dispatch()`, on the thread that calls it, such as a UI's timer or
    frame in Blender, Kit or Qt.
    - `drain()`: returns everything since the last call. `events()` gives the
    events to `async for`."""
    def __init__(self) -> None:
        """Makes a bus with no subscribers and nothing queued."""
        ...
    def dispatch(self, subscription_id: typing.Optional[int] = ...) -> int:
        """Calls the `Delivery.DISPATCH` callbacks for the events waiting for
        them, and returns how many calls ran.
    
        The calls run on this thread, in publish order. With
        `subscription_id`, only that subscription's callbacks run. Events
        published meanwhile wait for the next call.
    
        It runs nothing and returns 0 in three cases: a call from inside a
        callback, a call on the bus's own thread, and a call from inside
        another bus's dispatch callback while another thread dispatches this
        bus.
    
        It raises what the first callback that raised raised, once the others
        ran. A `KeyboardInterrupt` or `SystemExit` ends the dispatch at once
        and is raised, with the rest left waiting.
    
        A dispatch on another thread is waited for, and Ctrl+C ends that
        wait."""
        ...
    def drain(self) -> typing.List[Event]:
        """Returns every event published since the last call, oldest first."""
        ...
    def dropped_count(self) -> int:
        """Returns how many events `drain()` lost, because past its bound nobody
        drained."""
        ...
    def events(self, max_queued: int = 1024) -> EventStream:
        """Returns the events published from now on, to await, in order:
        `async for event in bus.events(): ...` or `await stream.next_event()`.
    
        It subscribes now and unsubscribes on `close()`. Past `max_queued`
        unread, the oldest go (`dropped_count`)."""
        ...
    def queued_count(self) -> int:
        """Returns how many events wait for `drain()`."""
        ...
    def subscribe(self, callback: EventCallback | typing.Callable[[Event], object], deliver: typing.Optional[Delivery] = ...) -> int:
        """Attaches `callback` for every event published from now on, and returns
        its id.
    
        With `Delivery.DISPATCHER` (the default, `None`), the bus calls the
        callback on its own thread.
    
        With `Delivery.DISPATCH`, the callback is called only inside
        `dispatch()`, on the thread that calls it, in publish order. At most
        65,536 events wait. Past that the oldest go (`undelivered_count`), and
        `shutdown()` drops what waits.
    
        In Python a bound method is held weakly: its object, not its function.
        Once the object is collected, no event reaches it, and the subscription
        ends at the next call on the bus or its next event. So an object that
        subscribes its own method is collected as it would be without the bus.
        A function, a lambda, an object with `on_event` and a method of an
        object that takes no weak reference (`__slots__` without
        `__weakref__`) are held until unsubscribed. Hold the object of a bound
        method: nothing holds the one of `bus.subscribe(Handler().on)`, so it
        gets no event."""
        ...
    def subscriber_count(self) -> int:
        """Returns how many callbacks are attached."""
        ...
    def undelivered_count(self) -> int:
        """Returns how many events the subscribers never got.
    
        Past 65,536 events waiting, the oldest go. They wait behind a
        subscriber that holds up the bus's thread, or for a `dispatch()` that
        did not come. The count also includes the events a shutdown dropped."""
        ...
    def unsubscribe(self, subscription_id: int) -> None:
        """Removes a subscription. An id that is no subscription does nothing.
    
        A `Delivery.DISPATCH` callback running in another thread's
        `dispatch()` is waited for. Two cases do not wait: a call from a
        dispatcher callback, and a call from inside a dispatch callback of any
        bus. There the callback may still finish. Once this returns, the
        callback is never called again."""
        ...
    def wait_delivered(self, timeout: typing.Optional[float] = ...) -> bool:
        """Waits until the dispatcher's subscribers returned from every event
        published before the call, at most `timeout` seconds (None: no limit).
    
        It returns True when they all returned, and False when the time ran
        out. Events published while it waits are not waited for. Called from a
        subscriber, it does not wait and returns False, because the event that
        subscriber handles is among those waited for. Ctrl+C ends the wait."""
        ...
    def wait_dispatch(self, timeout: typing.Optional[float] = ..., subscription_id: typing.Optional[int] = ...) -> bool:
        """Waits until an event waits for `dispatch()`, for `subscription_id` or
        for any.
    
        It returns True when an event waits. It returns False once `timeout`
        seconds passed (None: no limit), or the subscription was removed. For
        an id that is no `Delivery.DISPATCH` subscription it returns False at
        once. Ctrl+C ends the wait."""
        ...

class EventBusProtocol(typing.Protocol):
    """The fan-out point for SDK events.

    Attach it to the components that publish, such as `discover_instance` and
    `CredentialStore.set_event_bus`. You then see their activity in one place.
    The bus delivers in three ways. Pick one per frontend, because every event
    goes to each.

    - `subscribe(callback)`: the callback runs on the bus's own thread
    (`nova-events`), one event at a time, in publish order. It never runs
    inside the call that published. `wait_delivered()` waits until the
    callbacks saw what was published so far.
    - `subscribe(callback, Delivery.DISPATCH)`: the callback runs only inside
    `dispatch()`, on the thread that calls it, such as a UI's timer or
    frame in Blender, Kit or Qt.
    - `drain()`: returns everything since the last call. `events()` gives the
    events to `async for`."""
    def dispatch(self, subscription_id: typing.Optional[int] = ...) -> int:
        """Calls the `Delivery.DISPATCH` callbacks for the events waiting for
        them, and returns how many calls ran.
    
        The calls run on this thread, in publish order. With
        `subscription_id`, only that subscription's callbacks run. Events
        published meanwhile wait for the next call.
    
        It runs nothing and returns 0 in three cases: a call from inside a
        callback, a call on the bus's own thread, and a call from inside
        another bus's dispatch callback while another thread dispatches this
        bus.
    
        It raises what the first callback that raised raised, once the others
        ran. A `KeyboardInterrupt` or `SystemExit` ends the dispatch at once
        and is raised, with the rest left waiting.
    
        A dispatch on another thread is waited for, and Ctrl+C ends that
        wait."""
        ...
    def drain(self) -> typing.List[Event]:
        """Returns every event published since the last call, oldest first."""
        ...
    def dropped_count(self) -> int:
        """Returns how many events `drain()` lost, because past its bound nobody
        drained."""
        ...
    def events(self, max_queued: int = 1024) -> EventStream:
        """Returns the events published from now on, to await, in order:
        `async for event in bus.events(): ...` or `await stream.next_event()`.
    
        It subscribes now and unsubscribes on `close()`. Past `max_queued`
        unread, the oldest go (`dropped_count`)."""
        ...
    def queued_count(self) -> int:
        """Returns how many events wait for `drain()`."""
        ...
    def subscribe(self, callback: EventCallback | typing.Callable[[Event], object], deliver: typing.Optional[Delivery] = ...) -> int:
        """Attaches `callback` for every event published from now on, and returns
        its id.
    
        With `Delivery.DISPATCHER` (the default, `None`), the bus calls the
        callback on its own thread.
    
        With `Delivery.DISPATCH`, the callback is called only inside
        `dispatch()`, on the thread that calls it, in publish order. At most
        65,536 events wait. Past that the oldest go (`undelivered_count`), and
        `shutdown()` drops what waits.
    
        In Python a bound method is held weakly: its object, not its function.
        Once the object is collected, no event reaches it, and the subscription
        ends at the next call on the bus or its next event. So an object that
        subscribes its own method is collected as it would be without the bus.
        A function, a lambda, an object with `on_event` and a method of an
        object that takes no weak reference (`__slots__` without
        `__weakref__`) are held until unsubscribed. Hold the object of a bound
        method: nothing holds the one of `bus.subscribe(Handler().on)`, so it
        gets no event."""
        ...
    def subscriber_count(self) -> int:
        """Returns how many callbacks are attached."""
        ...
    def undelivered_count(self) -> int:
        """Returns how many events the subscribers never got.
    
        Past 65,536 events waiting, the oldest go. They wait behind a
        subscriber that holds up the bus's thread, or for a `dispatch()` that
        did not come. The count also includes the events a shutdown dropped."""
        ...
    def unsubscribe(self, subscription_id: int) -> None:
        """Removes a subscription. An id that is no subscription does nothing.
    
        A `Delivery.DISPATCH` callback running in another thread's
        `dispatch()` is waited for. Two cases do not wait: a call from a
        dispatcher callback, and a call from inside a dispatch callback of any
        bus. There the callback may still finish. Once this returns, the
        callback is never called again."""
        ...
    def wait_delivered(self, timeout: typing.Optional[float] = ...) -> bool:
        """Waits until the dispatcher's subscribers returned from every event
        published before the call, at most `timeout` seconds (None: no limit).
    
        It returns True when they all returned, and False when the time ran
        out. Events published while it waits are not waited for. Called from a
        subscriber, it does not wait and returns False, because the event that
        subscriber handles is among those waited for. Ctrl+C ends the wait."""
        ...
    def wait_dispatch(self, timeout: typing.Optional[float] = ..., subscription_id: typing.Optional[int] = ...) -> bool:
        """Waits until an event waits for `dispatch()`, for `subscription_id` or
        for any.
    
        It returns True when an event waits. It returns False once `timeout`
        seconds passed (None: no limit), or the subscription was removed. For
        an id that is no `Delivery.DISPATCH` subscription it returns False at
        once. Ctrl+C ends the wait."""
        ...

class CredentialStore(CredentialStoreProtocol):
    """The local, per-user store of OAuth access and refresh tokens, keyed by an
    `auth_config_id` the caller defines, such as one per configured provider.

    With no `path`, the store lives in the user's config directory:
    `$XDG_CONFIG_HOME/nova-sim-sdk/credentials.json`, or under `%APPDATA%` on
    Windows. An application or test keeps its own store with a path of its
    own."""
    def __init__(self, path: typing.Optional[str] = ...) -> None:
        """Opens the store in `path`, or in the user's config directory.
    
        It raises `NovaError.InvalidInput` for a path that cannot hold it."""
        ...
    @classmethod
    def open(cls, path: str) -> CredentialStore:
        """Opens the store in the file `path` and reads it at once, so a file it
        cannot use raises here rather than at the first change. A missing
        file is an empty store.
    
        It raises `NovaError.Storage` with `kind` `Corrupt` for a file that
        is not the store's JSON and `Io` for one it cannot read, and
        `NovaError.InvalidInput` for a path that cannot hold the store. The
        file stays as it is."""
        ...
    def auth_token(self, config: AuthConfig, auth_config_id: str, refresh_buffer_secs: float = 300.0) -> typing.Optional[str]:
        """Returns a usable access token for `auth_config_id`, refreshed first
        when it expires within `refresh_buffer_secs`.
    
        It returns `None` when there is nothing to use. It raises
        `NovaError.Auth` when the provider refused the refresh token. The call
        then removes the stored tokens, so sign in again. A connection failure
        keeps the tokens, and a token that has not expired is still returned.
        Refreshes take turns: the stores on one credential file share the one
        under way in this process, and a lock file holds other processes off
        until its answer is stored, so a provider that rotates refresh tokens
        never sees one twice.
    
        It blocks; Ctrl+C ends the wait.
    
        Deprecated, use `Session.token`; it is removed in a later release."""
        ...
    def clear(self) -> None:
        """Removes every stored token."""
        ...
    def invalidate_auth_token(self, auth_config_id: str) -> None:
        """Invalidates and removes the stored tokens of `auth_config_id`. Call it
        on sign-out, or after a 401."""
        ...
    def is_token_expired(self, auth_config_id: str, grace_period_secs: float = 300.0) -> bool:
        """Returns whether the access token expires within `grace_period_secs`.
        A missing token, or one stored without an expiry, counts as not
        expired."""
        ...
    def refresh_access_token(self, config: AuthConfig, auth_config_id: str) -> typing.Optional[str]:
        """Exchanges the stored refresh token for a new access token, whether or
        not the current one still looks valid.
    
        It returns `None` without a refresh token, and raises like
        `auth_token`. It blocks; Ctrl+C ends the wait.
    
        Deprecated, use `Session.refresh`; it is removed in a later release."""
        ...
    def refresh_token(self, auth_config_id: str) -> typing.Optional[str]:
        """Returns the stored refresh token, or `None` if there is none."""
        ...
    def remove_token(self, auth_config_id: str) -> None:
        """Removes the stored tokens of `auth_config_id`."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Reports token changes (`token_refreshed`, `token_invalidated`) on
        `bus`. `None` detaches the bus.
    
        The store publishes only the `auth_config_id`, never a token."""
        ...
    def sign_in(self, config: AuthConfig, auth_config_id: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """Runs the OAuth2 device authorization grant to its end and returns the
        access token.
    
        It requests a device code and calls `on_code` on this thread so you
        can prompt the user. Then it waits until the user authorizes, up to
        the code's expiry of several minutes, and stores the tokens. An
        exception that `on_code` raises ends the sign-in and comes out of it.
    
        It blocks; Ctrl+C ends the wait.
    
        Deprecated, use `Session.sign_in`; it is removed in a later release."""
        ...
    async def sign_in_async(self, config: AuthConfig, auth_config_id: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """`sign_in` to await.
    
        `on_code` runs on the event loop's thread, inside the await.
        Cancelling the task cancels the request under way and stops polling.
        Nothing is stored then.
    
        Deprecated, use `Session.sign_in_async`; it is removed in a later release."""
        ...
    def store_refresh_token(self, auth_config_id: str, refresh_token: str) -> None:
        """Stores a refresh token."""
        ...
    def store_token(self, auth_config_id: str, access_token: str, expires_in_secs: typing.Optional[int] = ...) -> None:
        """Stores an access token. Without `expires_in_secs` it has no expiry.
    
        This call and every other change raise `NovaError.Storage` when the
        credential file cannot be read (`kind` `Corrupt` or `Io`), locked
        (`Locked`) or written (`Io`)."""
        ...
    def token(self, auth_config_id: str) -> typing.Optional[str]:
        """Returns the stored access token, or `None` if there is none."""
        ...
    def token_expiration(self, auth_config_id: str) -> typing.Optional[float]:
        """Returns when the access token expires, in seconds since the epoch.
        It returns `None` without a token or without an expiry."""
        ...

class CredentialStoreProtocol(typing.Protocol):
    """The local, per-user store of OAuth access and refresh tokens, keyed by an
    `auth_config_id` the caller defines, such as one per configured provider.

    With no `path`, the store lives in the user's config directory:
    `$XDG_CONFIG_HOME/nova-sim-sdk/credentials.json`, or under `%APPDATA%` on
    Windows. An application or test keeps its own store with a path of its
    own."""
    def auth_token(self, config: AuthConfig, auth_config_id: str, refresh_buffer_secs: float = 300.0) -> typing.Optional[str]:
        """Returns a usable access token for `auth_config_id`, refreshed first
        when it expires within `refresh_buffer_secs`.
    
        It returns `None` when there is nothing to use. It raises
        `NovaError.Auth` when the provider refused the refresh token. The call
        then removes the stored tokens, so sign in again. A connection failure
        keeps the tokens, and a token that has not expired is still returned.
        Refreshes take turns: the stores on one credential file share the one
        under way in this process, and a lock file holds other processes off
        until its answer is stored, so a provider that rotates refresh tokens
        never sees one twice.
    
        It blocks; Ctrl+C ends the wait.
    
        Deprecated, use `Session.token`; it is removed in a later release."""
        ...
    def clear(self) -> None:
        """Removes every stored token."""
        ...
    def invalidate_auth_token(self, auth_config_id: str) -> None:
        """Invalidates and removes the stored tokens of `auth_config_id`. Call it
        on sign-out, or after a 401."""
        ...
    def is_token_expired(self, auth_config_id: str, grace_period_secs: float = 300.0) -> bool:
        """Returns whether the access token expires within `grace_period_secs`.
        A missing token, or one stored without an expiry, counts as not
        expired."""
        ...
    def refresh_access_token(self, config: AuthConfig, auth_config_id: str) -> typing.Optional[str]:
        """Exchanges the stored refresh token for a new access token, whether or
        not the current one still looks valid.
    
        It returns `None` without a refresh token, and raises like
        `auth_token`. It blocks; Ctrl+C ends the wait.
    
        Deprecated, use `Session.refresh`; it is removed in a later release."""
        ...
    def refresh_token(self, auth_config_id: str) -> typing.Optional[str]:
        """Returns the stored refresh token, or `None` if there is none."""
        ...
    def remove_token(self, auth_config_id: str) -> None:
        """Removes the stored tokens of `auth_config_id`."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Reports token changes (`token_refreshed`, `token_invalidated`) on
        `bus`. `None` detaches the bus.
    
        The store publishes only the `auth_config_id`, never a token."""
        ...
    def sign_in(self, config: AuthConfig, auth_config_id: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """Runs the OAuth2 device authorization grant to its end and returns the
        access token.
    
        It requests a device code and calls `on_code` on this thread so you
        can prompt the user. Then it waits until the user authorizes, up to
        the code's expiry of several minutes, and stores the tokens. An
        exception that `on_code` raises ends the sign-in and comes out of it.
    
        It blocks; Ctrl+C ends the wait.
    
        Deprecated, use `Session.sign_in`; it is removed in a later release."""
        ...
    async def sign_in_async(self, config: AuthConfig, auth_config_id: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """`sign_in` to await.
    
        `on_code` runs on the event loop's thread, inside the await.
        Cancelling the task cancels the request under way and stops polling.
        Nothing is stored then.
    
        Deprecated, use `Session.sign_in_async`; it is removed in a later release."""
        ...
    def store_refresh_token(self, auth_config_id: str, refresh_token: str) -> None:
        """Stores a refresh token."""
        ...
    def store_token(self, auth_config_id: str, access_token: str, expires_in_secs: typing.Optional[int] = ...) -> None:
        """Stores an access token. Without `expires_in_secs` it has no expiry.
    
        This call and every other change raise `NovaError.Storage` when the
        credential file cannot be read (`kind` `Corrupt` or `Io`), locked
        (`Locked`) or written (`Io`)."""
        ...
    def token(self, auth_config_id: str) -> typing.Optional[str]:
        """Returns the stored access token, or `None` if there is none."""
        ...
    def token_expiration(self, auth_config_id: str) -> typing.Optional[float]:
        """Returns when the access token expires, in seconds since the epoch.
        It returns `None` without a token or without an expiry."""
        ...

class Execution(ExecutionProtocol):
    """One run of `TrajectoryPlanner.execute()` (or `move_to`):

    run = planner.execute()
    outcome = run.wait(60.0)          # None while it still runs
    await run.ready()                 # in an asyncio loop,
    outcome = run.wait(0)             # then read the outcome

    A wait only watches the run. A wait that times out, is interrupted
    (Ctrl+C) or is cancelled leaves the robot moving, and every later wait
    still gets the outcome. `TrajectoryPlanner.stop()` stops the run."""
    def outcome(self) -> typing.Optional[ExecutionOutcome]:
        """Returns how the run ended, or `None` while the run goes on. It never
        waits, and it keeps the GIL."""
        ...
    async def ready(self) -> None:
        """Waits until the run ended, and takes nothing. The outcome stays for
        `outcome()` and every other wait: await this, then read it with
        `wait(0)` or `outcome()`. Cancelling it only gives the wait up, and
        the run goes on."""
        ...
    def wait(self, timeout: typing.Optional[float] = ...) -> typing.Optional[ExecutionOutcome]:
        """Blocks until the run ended, for at most `timeout` seconds. `None` as
        `timeout` waits as long as it takes. It returns the outcome, or `None`
        if the run still goes on. Ctrl+C ends the wait, and the run goes on."""
        ...

class ExecutionProtocol(typing.Protocol):
    """One run of `TrajectoryPlanner.execute()` (or `move_to`):

    run = planner.execute()
    outcome = run.wait(60.0)          # None while it still runs
    await run.ready()                 # in an asyncio loop,
    outcome = run.wait(0)             # then read the outcome

    A wait only watches the run. A wait that times out, is interrupted
    (Ctrl+C) or is cancelled leaves the robot moving, and every later wait
    still gets the outcome. `TrajectoryPlanner.stop()` stops the run."""
    def outcome(self) -> typing.Optional[ExecutionOutcome]:
        """Returns how the run ended, or `None` while the run goes on. It never
        waits, and it keeps the GIL."""
        ...
    async def ready(self) -> None:
        """Waits until the run ended, and takes nothing. The outcome stays for
        `outcome()` and every other wait: await this, then read it with
        `wait(0)` or `outcome()`. Cancelling it only gives the wait up, and
        the run goes on."""
        ...
    def wait(self, timeout: typing.Optional[float] = ...) -> typing.Optional[ExecutionOutcome]:
        """Blocks until the run ended, for at most `timeout` seconds. `None` as
        `timeout` waits as long as it takes. It returns the outcome, or `None`
        if the run still goes on. Ctrl+C ends the wait, and the run goes on."""
        ...

class ExternalControl(ExternalControlProtocol):
    """What `prepare_external_control` did, and the way back: `restore()` hands
    the controller the mode it had before."""
    @property
    def cycle_time_ms(self) -> int:
        """Property: the simulated time one reply stands for, in milliseconds."""
        ...
    @property
    def previous_mode(self) -> typing.Optional[str]:
        """Property: the mode the controller was in before (`MODE_MONITOR`, say).
        It is None when the controller already was in control mode, and once
        `restore` handed the mode back."""
        ...
    def restore(self) -> None:
        """Hands the controller back the mode it had, and blocks until it is set.
    
        It does nothing when the controller already was in control mode. Once
        it has succeeded, a second call does nothing. A controller that was in
        a mode the SDK does not name gets monitor mode. It raises what setting
        the mode failed with. Ctrl+C ends the wait."""
        ...
    async def restore_async(self) -> None:
        """`restore` to await: hands the controller back the mode it had.
    
        It does nothing when the controller already was in control mode, or
        once a restore succeeded. Cancelled before it finished, it leaves
        `previous_mode` as it was, so a later call tries again; the request
        may have gone out."""
        ...

class ExternalControlProtocol(typing.Protocol):
    """What `prepare_external_control` did, and the way back: `restore()` hands
    the controller the mode it had before."""
    @property
    def cycle_time_ms(self) -> int:
        """Property: the simulated time one reply stands for, in milliseconds."""
        ...
    @property
    def previous_mode(self) -> typing.Optional[str]:
        """Property: the mode the controller was in before (`MODE_MONITOR`, say).
        It is None when the controller already was in control mode, and once
        `restore` handed the mode back."""
        ...
    def restore(self) -> None:
        """Hands the controller back the mode it had, and blocks until it is set.
    
        It does nothing when the controller already was in control mode. Once
        it has succeeded, a second call does nothing. A controller that was in
        a mode the SDK does not name gets monitor mode. It raises what setting
        the mode failed with. Ctrl+C ends the wait."""
        ...
    async def restore_async(self) -> None:
        """`restore` to await: hands the controller back the mode it had.
    
        It does nothing when the controller already was in control mode, or
        once a restore succeeded. Cancelled before it finished, it leaves
        `previous_mode` as it was, so a later call tries again; the request
        may have gone out."""
        ...

class ExternalJointsResponder(ExternalJointsResponderProtocol):
    """Answers a virtual controller's external joints stream for one motion
    group, on a task of the SDK's: the simulation side of NOVA's external
    joints, for a host that renders frames.

    `start` reads the motion group's joint count, starts connecting the
    stream with the target's token, and meanwhile reads the controller's
    mode. A controller in `MODE_MONITOR` gets the default mode
    `MODE_CONTROL`. Any other mode is left as it is, with an
    `external_joints_warning`. Only then does the first state go out, once
    connected: `initial_positions` with zero velocities. NOVA stalls when a
    first state comes during the switch. A failed switch sends none.

    Every command gets one state at once, from what the host set last. While
    playing, that is the sample of `set_measured`, or else the command with
    zero velocities, and the command is kept for `poll_command`. While not
    playing, it is the last measured positions, or else the last command kept,
    with zero velocities. With neither, no state goes back and an
    `external_joints_warning` says so. A command whose length is not the joint
    count gets no state either, with a warning. Accelerations and torques are
    zeros.

    An error NOVA sends is published as `external_joints_error`, and the
    stream goes on. A dropped connection is opened again with the same token
    after 1 s, doubling up to 10 s; the wait grows with every failure since
    the start and is never reset. No first state goes out after a reconnect.
    The stream events are `stream_started`, `stream_reconnecting` and
    `stream_stopped`. No host code runs while a command waits, and `close`
    never restores the controller's mode."""
    def __init__(self, target: MotionGroupTarget, initial_positions: typing.List[float]) -> None:
        """Makes a responder for `target`'s motion group, whose first state is
        `initial_positions`. It connects nothing until `start`.
    
        It raises `NovaError.InvalidInput` for a name that cannot go into a
        URL, or a position that is not finite."""
        ...
    @classmethod
    def with_sign_in(cls, target: MotionGroupTarget, initial_positions: typing.List[float], sign_in: SignIn) -> ExternalJointsResponder:
        """Makes a responder as `new` does, whose requests and stream take
        their token from `sign_in` instead of the target.
    
        Every connect, the first and each reconnect, asks the sign-in for
        the token, so a token renewed for another stream reaches this one
        without a restart. A connect refused for its token (HTTP 401 or 403)
        has the sign-in renew it before the next attempt, after the same
        backoff as any failure. The start order, the mode handling and the
        backoff are those of `new`. A provider token goes out only on a
        secure target. It raises `NovaError.InvalidInput` when the sign-in
        is for another host, and as `new` raises."""
        ...
    def clear_measured(self) -> None:
        """Forgets the measured sample, for a frame the host could not measure:
        replies echo the commands again. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def close(self) -> None:
        """Closes the responder: the stream closes and `stream_stopped` is
        published. A reply blocked on a controller that stopped reading ends at
        once. It waits for the SDK's thread at most 1 s, and not at all in
        the browser. Any thread may call it, more than once. The controller
        keeps its mode, and a `start` under way raises `NovaError.Closed`."""
        ...
    def is_connected(self) -> bool:
        """Returns whether the stream is connected now. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def joint_count(self) -> typing.Optional[int]:
        """Returns the motion group's joint count that the open of `start` read,
        so no request of the host's own is needed: none until a start
        succeeded. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def poll_command(self) -> typing.Optional[typing.List[float]]:
        """Takes the positions of the newest command that came while playing
        since the last call, or returns none. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Reports the stream's events on `bus`; none detaches it. Set it before
        `start` to see the mode warning."""
        ...
    def set_measured(self, positions: typing.List[float], velocities: typing.List[float]) -> None:
        """Sets the joints the host measured this frame, which the replies carry
        while playing. It never waits.
    
        `positions` and `velocities` hold one value per joint, in the units of
        the commands. It raises `NovaError.InvalidInput` when their lengths
        differ from each other or, once started, from the joint count, or a
        value is not finite. A sample set before `start` whose length is not
        the joint count is dropped at the start, with a warning. The sample
        stays until the next one or `clear_measured`."""
        ...
    def set_playing(self, playing: bool) -> None:
        """Sets whether the host's simulation is playing; it starts as not
        playing. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def start(self) -> None:
        """Starts answering, and blocks for the requests before it, at most
        30 s.
    
        It reads the joint count and starts the stream, which connects on the
        SDK's thread. While it connects, it reads the controller's mode and
        switches a controller in monitor mode to control mode; after that the
        stream sends the first state, once connected. Commands that come
        before are answered. It does not wait for the connection: a
        failed connect is tried again, not raised, and a drop is connected
        again without a switch or a first state. It raises what a request
        failed with (and stops the stream it started),
        `NovaError.InvalidInput` when the initial positions are not one per
        joint, and `NovaError.Closed` once closed. A failed or cancelled start can be tried again. A second start
        while one runs does nothing but warn.
    
        In Python Ctrl+C ends the wait."""
        ...
    async def start_async(self) -> None:
        """`start` to await: reads the joint count, starts the stream, and
        meanwhile reads the controller's mode and switches a controller in
        monitor mode to control mode; after that the stream sends the first
        state, once connected. Cancelling it gives the start up, and a later start works; a
        switch to control mode already sent may have happened. In the browser
        it is the only start, and the stream runs on the page's event loop."""
        ...
    def __enter__(self) -> typing.Self: ...
    def __exit__(self, *args: object) -> None: ...
    async def aclose(self) -> None:
        """`close()`, from a coroutine (`contextlib.aclosing`)."""
    async def __aenter__(self) -> typing.Self: ...
    async def __aexit__(self, *args: object) -> None: ...

class ExternalJointsResponderProtocol(typing.Protocol):
    """Answers a virtual controller's external joints stream for one motion
    group, on a task of the SDK's: the simulation side of NOVA's external
    joints, for a host that renders frames.

    `start` reads the motion group's joint count, starts connecting the
    stream with the target's token, and meanwhile reads the controller's
    mode. A controller in `MODE_MONITOR` gets the default mode
    `MODE_CONTROL`. Any other mode is left as it is, with an
    `external_joints_warning`. Only then does the first state go out, once
    connected: `initial_positions` with zero velocities. NOVA stalls when a
    first state comes during the switch. A failed switch sends none.

    Every command gets one state at once, from what the host set last. While
    playing, that is the sample of `set_measured`, or else the command with
    zero velocities, and the command is kept for `poll_command`. While not
    playing, it is the last measured positions, or else the last command kept,
    with zero velocities. With neither, no state goes back and an
    `external_joints_warning` says so. A command whose length is not the joint
    count gets no state either, with a warning. Accelerations and torques are
    zeros.

    An error NOVA sends is published as `external_joints_error`, and the
    stream goes on. A dropped connection is opened again with the same token
    after 1 s, doubling up to 10 s; the wait grows with every failure since
    the start and is never reset. No first state goes out after a reconnect.
    The stream events are `stream_started`, `stream_reconnecting` and
    `stream_stopped`. No host code runs while a command waits, and `close`
    never restores the controller's mode."""
    def clear_measured(self) -> None:
        """Forgets the measured sample, for a frame the host could not measure:
        replies echo the commands again. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def close(self) -> None:
        """Closes the responder: the stream closes and `stream_stopped` is
        published. A reply blocked on a controller that stopped reading ends at
        once. It waits for the SDK's thread at most 1 s, and not at all in
        the browser. Any thread may call it, more than once. The controller
        keeps its mode, and a `start` under way raises `NovaError.Closed`."""
        ...
    def is_connected(self) -> bool:
        """Returns whether the stream is connected now. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def joint_count(self) -> typing.Optional[int]:
        """Returns the motion group's joint count that the open of `start` read,
        so no request of the host's own is needed: none until a start
        succeeded. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def poll_command(self) -> typing.Optional[typing.List[float]]:
        """Takes the positions of the newest command that came while playing
        since the last call, or returns none. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Reports the stream's events on `bus`; none detaches it. Set it before
        `start` to see the mode warning."""
        ...
    def set_measured(self, positions: typing.List[float], velocities: typing.List[float]) -> None:
        """Sets the joints the host measured this frame, which the replies carry
        while playing. It never waits.
    
        `positions` and `velocities` hold one value per joint, in the units of
        the commands. It raises `NovaError.InvalidInput` when their lengths
        differ from each other or, once started, from the joint count, or a
        value is not finite. A sample set before `start` whose length is not
        the joint count is dropped at the start, with a warning. The sample
        stays until the next one or `clear_measured`."""
        ...
    def set_playing(self, playing: bool) -> None:
        """Sets whether the host's simulation is playing; it starts as not
        playing. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def start(self) -> None:
        """Starts answering, and blocks for the requests before it, at most
        30 s.
    
        It reads the joint count and starts the stream, which connects on the
        SDK's thread. While it connects, it reads the controller's mode and
        switches a controller in monitor mode to control mode; after that the
        stream sends the first state, once connected. Commands that come
        before are answered. It does not wait for the connection: a
        failed connect is tried again, not raised, and a drop is connected
        again without a switch or a first state. It raises what a request
        failed with (and stops the stream it started),
        `NovaError.InvalidInput` when the initial positions are not one per
        joint, and `NovaError.Closed` once closed. A failed or cancelled start can be tried again. A second start
        while one runs does nothing but warn.
    
        In Python Ctrl+C ends the wait."""
        ...
    async def start_async(self) -> None:
        """`start` to await: reads the joint count, starts the stream, and
        meanwhile reads the controller's mode and switches a controller in
        monitor mode to control mode; after that the stream sends the first
        state, once connected. Cancelling it gives the start up, and a later start works; a
        switch to control mode already sent may have happened. In the browser
        it is the only start, and the stream runs on the page's event loop."""
        ...

class ExternalJointsStream(ExternalJointsStreamProtocol):
    """A blocking connection to a virtual controller's external joints stream.

    The simulation is the robot. Every controller cycle, NOVA sends the
    commanded joints and waits for the simulated ones in reply. The caller
    therefore sets the pace:

    kuka = ControllerTarget(nova=NovaTarget(host="192.168.1.1"), cell="cell", controller="kuka")
    control = prepare_external_control(kuka)
    with ExternalJointsStream(kuka) as stream:
    stream.send_states({"0@kuka": JointState(positions=p, velocities=v)})
    while (commands := stream.next_commands(1.0)) is not None:
    command = commands["0@kuka"]   # a JointCommand
    ...                             # simulate one cycle
    stream.send_states({"0@kuka": JointState(positions=p, velocities=v)})
    control.restore()"""
    def __init__(self, target: ControllerTarget) -> None:
        """Connects to the stream and blocks until the handshake finishes.
    
        It raises what the handshake failed with. The target's `secure`
        selects `wss://`, and its `token` is sent as a bearer token. Ctrl+C
        ends the wait."""
        ...
    def close(self) -> None:
        """Closes the stream and ends its connection.
    
        The controller sees the end at once, not when the object is freed.
        It returns within about a second, even while a call on another thread
        blocks: a waiting `next_commands` and a blocked `send_states` raise
        `NovaError.Closed`. On Windows a `send_states` blocked on a
        controller that stopped reading cannot be woken: it ends, and the
        connection with it, at its write timeout (10 s). The controller keeps
        the last reported joints. An object freed without `close()` ends the
        connection too, waiting at most 0.1 s."""
        ...
    def next_commands(self, timeout: typing.Optional[float] = ...) -> typing.Optional[dict[str, JointCommand]]:
        """Waits for the next cycle's commands and returns them by motion group. It
        blocks the calling thread for up to `timeout` seconds.
    
        It returns None when `timeout` passes first. With no `timeout` (None), it
        never returns None. It raises what the stream ended with. It raises
        `NovaError.Closed` once the stream is closed, and a `close()` from another
        thread ends the wait. Ctrl+C ends the wait."""
        ...
    def send_states(self, states: dict[str, JointState]) -> None:
        """Reports the simulated joints by motion group, and the controller then runs
        one cycle.
    
        It raises `NovaError.InvalidInput` for a value JSON can't carry (NaN or
        infinity)."""
        ...
    def __enter__(self) -> typing.Self: ...
    def __exit__(self, *args: object) -> None: ...
    async def aclose(self) -> None:
        """`close()`, from a coroutine (`contextlib.aclosing`)."""
    async def __aenter__(self) -> typing.Self: ...
    async def __aexit__(self, *args: object) -> None: ...

class ExternalJointsStreamProtocol(typing.Protocol):
    """A blocking connection to a virtual controller's external joints stream.

    The simulation is the robot. Every controller cycle, NOVA sends the
    commanded joints and waits for the simulated ones in reply. The caller
    therefore sets the pace:

    kuka = ControllerTarget(nova=NovaTarget(host="192.168.1.1"), cell="cell", controller="kuka")
    control = prepare_external_control(kuka)
    with ExternalJointsStream(kuka) as stream:
    stream.send_states({"0@kuka": JointState(positions=p, velocities=v)})
    while (commands := stream.next_commands(1.0)) is not None:
    command = commands["0@kuka"]   # a JointCommand
    ...                             # simulate one cycle
    stream.send_states({"0@kuka": JointState(positions=p, velocities=v)})
    control.restore()"""
    def close(self) -> None:
        """Closes the stream and ends its connection.
    
        The controller sees the end at once, not when the object is freed.
        It returns within about a second, even while a call on another thread
        blocks: a waiting `next_commands` and a blocked `send_states` raise
        `NovaError.Closed`. On Windows a `send_states` blocked on a
        controller that stopped reading cannot be woken: it ends, and the
        connection with it, at its write timeout (10 s). The controller keeps
        the last reported joints. An object freed without `close()` ends the
        connection too, waiting at most 0.1 s."""
        ...
    def next_commands(self, timeout: typing.Optional[float] = ...) -> typing.Optional[dict[str, JointCommand]]:
        """Waits for the next cycle's commands and returns them by motion group. It
        blocks the calling thread for up to `timeout` seconds.
    
        It returns None when `timeout` passes first. With no `timeout` (None), it
        never returns None. It raises what the stream ended with. It raises
        `NovaError.Closed` once the stream is closed, and a `close()` from another
        thread ends the wait. Ctrl+C ends the wait."""
        ...
    def send_states(self, states: dict[str, JointState]) -> None:
        """Reports the simulated joints by motion group, and the controller then runs
        one cycle.
    
        It raises `NovaError.InvalidInput` for a value JSON can't carry (NaN or
        infinity)."""
        ...

class InstanceRegistry(InstanceRegistryProtocol):
    """The NOVA instances a user knows about.

    The registry keeps the custom (on-premises) instances in a file and finds
    a host among those and the cloud instances. It makes no network calls. It
    does not hold which scene objects are bound to which robot, because that
    is the application's own state. The running streams belong to
    `MotionGroupRegistry`."""
    def __init__(self, instances_path: typing.Optional[str] = ...) -> None:
        """Creates a registry that keeps its custom instances in
        `instances_path`.
    
        The application's own instances file will do, because it holds no
        credentials. With None, the registry uses nova-sim-sdk's per-user
        config directory. Raises `NovaError.InvalidInput` for a path that
        cannot hold the instances."""
        ...
    @classmethod
    def open(cls, instances_path: str) -> InstanceRegistry:
        """Opens a registry on the instances file `instances_path` and reads it
        at once, so a file it cannot use raises here rather than at the
        first change. A missing file starts it empty.
    
        It raises `NovaError.Storage` with `kind` `Corrupt` for a file that
        is not the instances file's JSON and `Io` for one it cannot read, and
        `NovaError.InvalidInput` for a path that cannot hold the instances."""
        ...
    def add_custom_instance(self, host: str, name: str, secure: bool = False) -> None:
        """Adds a custom instance, replacing one under the same host.
    
        The hosts are compared normalised, so `10.0.0.1` and `http://10.0.0.1/`
        are one host. The host is stored normalised, with `secure` taken from a
        scheme if the host has one. Raises `NovaError.InvalidInput` for a host
        `validate_host` refuses. Raises `NovaError.Storage` if the file cannot
        be locked, read or written. A corrupt file is never replaced."""
        ...
    def custom_instances(self) -> typing.List[CustomInstance]:
        """Returns the custom instances, as stored."""
        ...
    def find_instance_by_host(self, host: str, cloud_instances: typing.List[CloudInstance]) -> typing.Optional[NovaInstance]:
        """Returns the instance under `host` among the custom instances and
        `cloud_instances`, or None if neither has it.
    
        The host is compared normalised. `cloud_instances` come from
        `list_cloud_instances` or a `ProviderResolver`, because the registry
        fetches nothing. A cloud host looks among the cloud instances first."""
        ...
    def remove_custom_instance(self, host: str) -> None:
        """Removes the custom instance under `host`, if there is one.
    
        The host is compared normalised. Raises like `add_custom_instance`."""
        ...

class InstanceRegistryProtocol(typing.Protocol):
    """The NOVA instances a user knows about.

    The registry keeps the custom (on-premises) instances in a file and finds
    a host among those and the cloud instances. It makes no network calls. It
    does not hold which scene objects are bound to which robot, because that
    is the application's own state. The running streams belong to
    `MotionGroupRegistry`."""
    def add_custom_instance(self, host: str, name: str, secure: bool = False) -> None:
        """Adds a custom instance, replacing one under the same host.
    
        The hosts are compared normalised, so `10.0.0.1` and `http://10.0.0.1/`
        are one host. The host is stored normalised, with `secure` taken from a
        scheme if the host has one. Raises `NovaError.InvalidInput` for a host
        `validate_host` refuses. Raises `NovaError.Storage` if the file cannot
        be locked, read or written. A corrupt file is never replaced."""
        ...
    def custom_instances(self) -> typing.List[CustomInstance]:
        """Returns the custom instances, as stored."""
        ...
    def find_instance_by_host(self, host: str, cloud_instances: typing.List[CloudInstance]) -> typing.Optional[NovaInstance]:
        """Returns the instance under `host` among the custom instances and
        `cloud_instances`, or None if neither has it.
    
        The host is compared normalised. `cloud_instances` come from
        `list_cloud_instances` or a `ProviderResolver`, because the registry
        fetches nothing. A cloud host looks among the cloud instances first."""
        ...
    def remove_custom_instance(self, host: str) -> None:
        """Removes the custom instance under `host`, if there is one.
    
        The host is compared normalised. Raises like `add_custom_instance`."""
        ...

class IoSubscription(IoSubscriptionProtocol):
    """Holds the IOs one subscription watches. Call `close()`, or use it in a
    `with` block, to stop watching them. Letting go of it does it too,
    later.

    Changes come in order, oldest first, through whichever takes them:
    `next_change(timeout)` (blocking), `await wait_change()` then
    `take_change()`, `async for change in subscription` or `changes()`. The
    `async for` is made of `wait_change` and `take_change`, so a cancelled
    await takes nothing.

    while await subscription.wait_change():
    change = subscription.take_change()   # None if another took it"""
    @property
    def cell(self) -> str:
        """Property: the cell of the subscription's IOs."""
        ...
    def changes(self) -> typing.List[IoChange]:
        """Returns every change since the last call, oldest first, without
        waiting. It returns at most the latest 1024."""
        ...
    def close(self) -> None:
        """Stops watching. A `next_change`, `wait_subscribed` or `set_ios`
        waiting on another thread raises `NovaError.Closed`, but a
        `wait_subscribed` of a subscription that failed first raises its
        failure. Awaits of the next change end with None. Closing again does
        nothing."""
        ...
    @property
    def controller(self) -> typing.Optional[str]:
        """Property: the controller of the subscription's IOs, or None for bus
        IOs."""
        ...
    def dropped_changes(self) -> int:
        """Returns how many unread changes were dropped. At most 1024 wait
        unread, and the oldest go first. `value()` is always the latest."""
        ...
    def initial_values(self) -> dict[str, IoValue]:
        """Returns the values read when the IOs were last set. They are empty
        until the subscription is subscribed. After `set_ios` they can be
        newer than changes still unread. Read `changes()` first, or take them
        as a snapshot of their own."""
        ...
    def ios(self) -> typing.List[str]:
        """Returns the IOs the subscription watches."""
        ...
    def next_change(self, timeout: typing.Optional[float] = ...) -> typing.Optional[IoChange]:
        """Blocks until the next change, and returns it, or returns None when
        `timeout` seconds pass first. A `timeout` of None waits for a change.
        Ctrl+C ends the wait.
    
        It raises `NovaError.Closed` once the subscription is closed, and a
        `close()` from another thread ends the wait. It raises the failure
        once the subscription failed, after the changes that came before."""
        ...
    def pause(self) -> None:
        """Stops the stream and keeps the last values readable.
    
        The state turns `PAUSED`, `value()` answers with the values the IOs
        had, and no change comes until `resume()`. A `wait_subscribed` or
        `set_ios` under way raises `NovaError.InvalidState`. It never waits,
        and pausing again does nothing. It raises `NovaError.InvalidState`
        for a subscription that failed, and `NovaError.Closed` for a closed
        one."""
        ...
    def resume(self) -> None:
        """Subscribes a paused subscription again and returns at once.
    
        The IOs' current values are read first and become the initial
        values, then changes stream, as for a new subscription. A change
        made while paused is no change. Wait with `wait_subscribed`. It
        never waits, and resuming one that is not paused does nothing.
        Raises as `pause()` does."""
        ...
    def set_ios(self, ios: typing.List[str]) -> None:
        """Watches other IOs of the same controller or cell, and blocks until
        their current values are read. They become the initial values.
        Ctrl+C ends the wait, and the new IOs may still be set then.
    
        Raises `NovaError.InvalidInput` for an unknown IO, and the
        subscription keeps its IOs then. Changes queued before the call are
        older than the new initial values, so read them first."""
        ...
    def state(self) -> SubscriptionStatus:
        """Returns where the subscription is, and why it failed. It never waits.
        After `close()` the state is `CLOSED`, but a subscription that failed
        first stays `FAILED`."""
        ...
    def take_change(self) -> typing.Optional[IoChange]:
        """Returns the oldest change not taken yet, or None. It never waits."""
        ...
    def value(self, io: str) -> typing.Optional[IoValue]:
        """Returns the latest known value of one of the subscription's IOs, or
        None while none came yet.
    
        It raises `NovaError.InvalidInput` for an IO the subscription does
        not watch (a typo, or one a `set_ios` under way adds), which no value
        ever comes for, and `NovaError.Closed` once it is closed."""
        ...
    async def wait_change(self) -> bool:
        """Waits until a change is there to take, and returns True. It returns
        False once none will come any more, because the subscription closed,
        failed or the SDK shut down, and every change before was taken. It
        takes nothing a cancelled wait could lose: call `take_change()` after
        it to take the change."""
        ...
    def wait_subscribed(self, timeout: typing.Optional[float] = ...) -> None:
        """Blocks until the subscription is subscribed, and returns once its
        first values are in. Ctrl+C ends the wait.
    
        It raises what `subscribe_*` raises once the subscription failed,
        which is `NovaError.InvalidInput` for an unknown IO. It raises
        `NovaError.Closed` once the subscription is closed, here or from
        another thread. It raises `NovaError.Timeout` when `timeout` seconds
        pass first, and None waits as long as it takes. It also raises
        `NovaError.Timeout` when the subscription failed because the client
        gave up its read, and `state()` tells the two apart."""
        ...
    async def wait_subscribed_async(self) -> None:
        """Waits like `wait_subscribed`, as an awaitable, with the same results
        and exceptions. It has no timeout of its own.
    
        Cancelling it ends the wait and leaves the subscription as it is. A
        pending await holds the subscription, and a `close` ends it.
    
        In Python `asyncio.wait_for` bounds it, and cancelling the task
        cancels it."""
        ...
    def __enter__(self) -> typing.Self: ...
    def __exit__(self, *args: object) -> None: ...
    async def aclose(self) -> None:
        """`close()`, from a coroutine (`contextlib.aclosing`)."""
    async def __aenter__(self) -> typing.Self: ...
    async def __aexit__(self, *args: object) -> None: ...
    def __aiter__(self) -> typing.Self: ...
    async def __anext__(self) -> IoChange: ...

class IoSubscriptionProtocol(typing.Protocol):
    """Holds the IOs one subscription watches. Call `close()`, or use it in a
    `with` block, to stop watching them. Letting go of it does it too,
    later.

    Changes come in order, oldest first, through whichever takes them:
    `next_change(timeout)` (blocking), `await wait_change()` then
    `take_change()`, `async for change in subscription` or `changes()`. The
    `async for` is made of `wait_change` and `take_change`, so a cancelled
    await takes nothing.

    while await subscription.wait_change():
    change = subscription.take_change()   # None if another took it"""
    @property
    def cell(self) -> str:
        """Property: the cell of the subscription's IOs."""
        ...
    def changes(self) -> typing.List[IoChange]:
        """Returns every change since the last call, oldest first, without
        waiting. It returns at most the latest 1024."""
        ...
    def close(self) -> None:
        """Stops watching. A `next_change`, `wait_subscribed` or `set_ios`
        waiting on another thread raises `NovaError.Closed`, but a
        `wait_subscribed` of a subscription that failed first raises its
        failure. Awaits of the next change end with None. Closing again does
        nothing."""
        ...
    @property
    def controller(self) -> typing.Optional[str]:
        """Property: the controller of the subscription's IOs, or None for bus
        IOs."""
        ...
    def dropped_changes(self) -> int:
        """Returns how many unread changes were dropped. At most 1024 wait
        unread, and the oldest go first. `value()` is always the latest."""
        ...
    def initial_values(self) -> dict[str, IoValue]:
        """Returns the values read when the IOs were last set. They are empty
        until the subscription is subscribed. After `set_ios` they can be
        newer than changes still unread. Read `changes()` first, or take them
        as a snapshot of their own."""
        ...
    def ios(self) -> typing.List[str]:
        """Returns the IOs the subscription watches."""
        ...
    def next_change(self, timeout: typing.Optional[float] = ...) -> typing.Optional[IoChange]:
        """Blocks until the next change, and returns it, or returns None when
        `timeout` seconds pass first. A `timeout` of None waits for a change.
        Ctrl+C ends the wait.
    
        It raises `NovaError.Closed` once the subscription is closed, and a
        `close()` from another thread ends the wait. It raises the failure
        once the subscription failed, after the changes that came before."""
        ...
    def pause(self) -> None:
        """Stops the stream and keeps the last values readable.
    
        The state turns `PAUSED`, `value()` answers with the values the IOs
        had, and no change comes until `resume()`. A `wait_subscribed` or
        `set_ios` under way raises `NovaError.InvalidState`. It never waits,
        and pausing again does nothing. It raises `NovaError.InvalidState`
        for a subscription that failed, and `NovaError.Closed` for a closed
        one."""
        ...
    def resume(self) -> None:
        """Subscribes a paused subscription again and returns at once.
    
        The IOs' current values are read first and become the initial
        values, then changes stream, as for a new subscription. A change
        made while paused is no change. Wait with `wait_subscribed`. It
        never waits, and resuming one that is not paused does nothing.
        Raises as `pause()` does."""
        ...
    def set_ios(self, ios: typing.List[str]) -> None:
        """Watches other IOs of the same controller or cell, and blocks until
        their current values are read. They become the initial values.
        Ctrl+C ends the wait, and the new IOs may still be set then.
    
        Raises `NovaError.InvalidInput` for an unknown IO, and the
        subscription keeps its IOs then. Changes queued before the call are
        older than the new initial values, so read them first."""
        ...
    def state(self) -> SubscriptionStatus:
        """Returns where the subscription is, and why it failed. It never waits.
        After `close()` the state is `CLOSED`, but a subscription that failed
        first stays `FAILED`."""
        ...
    def take_change(self) -> typing.Optional[IoChange]:
        """Returns the oldest change not taken yet, or None. It never waits."""
        ...
    def value(self, io: str) -> typing.Optional[IoValue]:
        """Returns the latest known value of one of the subscription's IOs, or
        None while none came yet.
    
        It raises `NovaError.InvalidInput` for an IO the subscription does
        not watch (a typo, or one a `set_ios` under way adds), which no value
        ever comes for, and `NovaError.Closed` once it is closed."""
        ...
    async def wait_change(self) -> bool:
        """Waits until a change is there to take, and returns True. It returns
        False once none will come any more, because the subscription closed,
        failed or the SDK shut down, and every change before was taken. It
        takes nothing a cancelled wait could lose: call `take_change()` after
        it to take the change."""
        ...
    def wait_subscribed(self, timeout: typing.Optional[float] = ...) -> None:
        """Blocks until the subscription is subscribed, and returns once its
        first values are in. Ctrl+C ends the wait.
    
        It raises what `subscribe_*` raises once the subscription failed,
        which is `NovaError.InvalidInput` for an unknown IO. It raises
        `NovaError.Closed` once the subscription is closed, here or from
        another thread. It raises `NovaError.Timeout` when `timeout` seconds
        pass first, and None waits as long as it takes. It also raises
        `NovaError.Timeout` when the subscription failed because the client
        gave up its read, and `state()` tells the two apart."""
        ...
    async def wait_subscribed_async(self) -> None:
        """Waits like `wait_subscribed`, as an awaitable, with the same results
        and exceptions. It has no timeout of its own.
    
        Cancelling it ends the wait and leaves the subscription as it is. A
        pending await holds the subscription, and a `close` ends it.
    
        In Python `asyncio.wait_for` bounds it, and cancelling the task
        cancels it."""
        ...

class IoService(IoServiceProtocol):
    """Watches and writes the controller and bus IOs of one NOVA instance.

    Controller IOs stream over a WebSocket per controller, or several when
    the IOs make a URL longer than 2,048 bytes. Bus IOs stream over one
    NATS connection with a subscription per cell. Each connection exists
    while something of it is watched, and it follows what is watched:

    io = IoService(NovaTarget(host="192.168.1.1"))
    with io.subscribe_controller("cell", "kuka", ["OUT#1", "IN#1"]) as sub:
    print(sub.initial_values())     # {"OUT#1": IoValue.BOOL(value=False), ...}
    io.write_controller("cell", "kuka", {"OUT#1": IoValue.BOOL(True)})
    print(sub.next_change(1.0))     # IoChange(io="OUT#1", value=IoValue.BOOL(value=True))

    Changes are also published as `io_changed` events when an `EventBus` is
    attached."""
    @classmethod
    def from_sign_in(cls, sign_in: SignIn) -> IoService:
        """Creates a service for the instance of `sign_in` that takes its token
        from it, and renews it when the instance refuses it.
    
        When a call or a connection is refused (HTTP 401 or 403), the
        service has the sign-in renew the token once: the token set on the
        sign-in or stored by another stream meanwhile, or else a refresh. It
        then sends the call again or reconnects, and every subscription
        keeps its values. Only when the renewed token is refused too, or
        none can be had, does the call raise `NovaError.Auth`, and the
        subscriptions of that source fail with the reason `AUTH`. A refused
        call waits at most 30 s for the renewal. `SignIn.set_token` reaches
        the service at once, as `set_token` does.
    
        A provider token goes out only over TLS. It blocks while an expiring
        token is refreshed:
    
        session.reload()
        io = IoService.from_sign_in(session.sign_in_for(NovaTarget(host=host, secure=True)))"""
        ...
    def __init__(self, target: NovaTarget) -> None:
        """Creates a service for the instance `target`; a cloud instance needs
        its `secure` and `token`. It connects nothing until the first call.
        Raises `NovaError.InvalidInput` for a token that cannot go into a
        header."""
        ...
    @classmethod
    def with_sign_in(cls, target: NovaTarget, resolver: ProviderResolver, configs: AuthConfigStore, credentials: CredentialStore) -> IoService:
        """Creates a service for the instance `target` that takes its token
        from the SDK's sign-in, and renews it when the instance refuses it.
    
        Deprecated, use `IoService.from_sign_in(session.sign_in_for(target))`:
        this one makes that session of `resolver`, `configs` and
        `credentials`, and is removed in a later release.
    
        The token is the one `resolver` gives for the target's host, so
        reload the resolver first. When a call or a connection is refused
        (HTTP 401 or 403), the service gets a newer token from `credentials`
        once, by a refresh if need be. It then sends the call again or
        reconnects, and every subscription keeps its values. Only when the
        renewed token is refused too, or none can be had, does the call
        raise `NovaError.Auth`, and the subscriptions of that source fail
        with the reason `AUTH`. A refused call waits at most 30 s for the
        renewal, and its error then says why the renewal failed. After a
        renewal failed, the provider is not asked again until `set_token`
        or a new sign-in changes the token.
    
        A provider token goes out only over TLS: with `secure` false, and
        for a custom host, the target's own token goes, if it has one. It
        blocks while an expiring token is refreshed:
    
        resolver.reload(configs, credentials)
        io = IoService.with_sign_in(NovaTarget(host=host, secure=True), resolver, configs, credentials)"""
        ...
    def begin_subscribe_bus(self, cell: str, ios: typing.List[str]) -> IoSubscription:
        """Watches bus IOs of a cell without waiting. It works as
        `begin_subscribe_controller`."""
        ...
    def begin_subscribe_controller(self, cell: str, controller: str, ios: typing.List[str]) -> IoSubscription:
        """Watches IOs of a controller without waiting.
    
        The subscription comes back at once in the state `SUBSCRIBING`, while
        its IOs are read. The call raises `NovaError.InvalidInput` at once
        only for arguments it cannot use: no IOs, an IO name too long for a
        URL of 2,048 bytes, or an empty cell or
        controller. An unknown IO fails the subscription later, as `state()`
        and `wait_subscribed()` tell."""
        ...
    def controller_streams(self) -> typing.List[IoController]:
        """Returns every controller with an open IO stream."""
        ...
    def list_bus_ios(self, cell: str) -> typing.List[IoDescription]:
        """Lists every bus IO of a cell, and blocks until the answer arrives.
        The descriptions have no `group`, and the direction is the bus
        service's. On a PROFINET bus each IO has its `address`, from one
        more request. Ctrl+C ends the wait."""
        ...
    async def list_bus_ios_async(self, cell: str) -> typing.List[IoDescription]:
        """Lists like `list_bus_ios`, as an awaitable. Cancelling the task gives
        the listing up."""
        ...
    def list_controller_ios(self, cell: str, controller: str) -> typing.List[IoDescription]:
        """Lists every IO of a controller, and blocks until the answer arrives.
        Ctrl+C ends the wait.
    
        A description has the id that reads, writes and subscriptions take,
        and the direction, value type, unit and bounds. An IO of a kind this
        SDK does not know is left out. Raises `NovaError.InvalidInput` for a
        controller NOVA does not know."""
        ...
    async def list_controller_ios_async(self, cell: str, controller: str) -> typing.List[IoDescription]:
        """Lists like `list_controller_ios`, as an awaitable. Cancelling the
        task gives the listing up."""
        ...
    def nats_connected(self) -> bool:
        """Returns whether the shared NATS connection is up."""
        ...
    def nats_subjects(self) -> typing.List[str]:
        """Returns the NATS subjects the shared connection is subscribed to."""
        ...
    def read_bus(self, cell: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads bus IOs once, and blocks until the values arrive. Ctrl+C ends
        the wait. `source` says where from, as with `read_controller`."""
        ...
    async def read_bus_async(self, cell: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads like `read_bus`, as an awaitable, as `read_controller_async`
        does."""
        ...
    def read_controller(self, cell: str, controller: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads controller IOs once, and blocks until the values arrive.
        Ctrl+C ends the wait.
    
        `source` says where from. `Latest`, the default, takes IOs a
        subscription of this service watches from its live stream at once,
        without a request to NOVA, and reads other IOs from NOVA. `Nova`
        always reads from NOVA. A controller's reads from NOVA go one at a
        time, so it waits for those before it."""
        ...
    async def read_controller_async(self, cell: str, controller: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads like `read_controller`, as an awaitable. The read is sent once
        awaited, and cancelling the task gives it up."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Publishes changes (`io_changed`) and connection trouble
        (`io_stream_failed`) on `bus`. `None` detaches the bus."""
        ...
    def set_token(self, token: typing.Optional[str]) -> None:
        """Sends `token` from now on, or no token, and keeps every subscription.
    
        A host that renews its own token calls this, for example after an
        `io_stream_failed` event with the reason `AUTH`. Calls and
        connections made from now on carry the new token, and a connection
        waiting to reopen reopens at once. It never waits. Raises
        `NovaError.InvalidInput` for a token that cannot go into a header.
    
        On a service made with `with_sign_in` the host's token wins over a
        refresh under way, whose result is dropped. Once the instance
        refuses the host's token, the sign-in renews it as any other."""
        ...
    def subscribe_bus(self, cell: str, ios: typing.List[str]) -> IoSubscription:
        """Watches bus IOs of a cell and blocks until their first values arrive.
        It works as `subscribe_controller`. An IO nothing has written yet, as
        on a new instance, has no value: it is left out of
        `initial_values()` until its first value comes."""
        ...
    def subscribe_controller(self, cell: str, controller: str, ios: typing.List[str]) -> IoSubscription:
        """Watches IOs of a controller and blocks until their first values
        arrive. Ctrl+C ends the wait.
    
        Raises `NovaError.InvalidInput` for an unknown IO, and nothing stays
        subscribed then. The first values come one REST read after the call,
        and never go back (docs/domains/io-order.md). IOs another
        subscription of this service watches are not read again: their
        values are shared."""
        ...
    def watched_bus(self, cell: str) -> typing.List[str]:
        """Returns the watched bus IOs of a cell."""
        ...
    def watched_controller(self, cell: str, controller: str) -> typing.List[str]:
        """Returns the watched IOs of a controller, which its stream carries."""
        ...
    def write_bus(self, cell: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes values to the cell's bus IOs, and blocks until NOVA answers.
        Ctrl+C ends the wait."""
        ...
    async def write_bus_async(self, cell: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes like `write_bus`, as an awaitable, as `write_controller_async`
        does."""
        ...
    def write_controller(self, cell: str, controller: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes values to a controller's IOs, and blocks until NOVA answers.
        A virtual controller takes inputs and outputs, and a physical one
        only outputs. Ctrl+C ends the wait, and the write may still land."""
        ...
    async def write_controller_async(self, cell: str, controller: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes like `write_controller`, as an awaitable. The write is sent
        once awaited, after the writes awaited before it. A cancelled write
        that still waits behind another write never goes out, and one already
        sent runs to its end."""
        ...

class IoServiceProtocol(typing.Protocol):
    """Watches and writes the controller and bus IOs of one NOVA instance.

    Controller IOs stream over a WebSocket per controller, or several when
    the IOs make a URL longer than 2,048 bytes. Bus IOs stream over one
    NATS connection with a subscription per cell. Each connection exists
    while something of it is watched, and it follows what is watched:

    io = IoService(NovaTarget(host="192.168.1.1"))
    with io.subscribe_controller("cell", "kuka", ["OUT#1", "IN#1"]) as sub:
    print(sub.initial_values())     # {"OUT#1": IoValue.BOOL(value=False), ...}
    io.write_controller("cell", "kuka", {"OUT#1": IoValue.BOOL(True)})
    print(sub.next_change(1.0))     # IoChange(io="OUT#1", value=IoValue.BOOL(value=True))

    Changes are also published as `io_changed` events when an `EventBus` is
    attached."""
    def begin_subscribe_bus(self, cell: str, ios: typing.List[str]) -> IoSubscription:
        """Watches bus IOs of a cell without waiting. It works as
        `begin_subscribe_controller`."""
        ...
    def begin_subscribe_controller(self, cell: str, controller: str, ios: typing.List[str]) -> IoSubscription:
        """Watches IOs of a controller without waiting.
    
        The subscription comes back at once in the state `SUBSCRIBING`, while
        its IOs are read. The call raises `NovaError.InvalidInput` at once
        only for arguments it cannot use: no IOs, an IO name too long for a
        URL of 2,048 bytes, or an empty cell or
        controller. An unknown IO fails the subscription later, as `state()`
        and `wait_subscribed()` tell."""
        ...
    def controller_streams(self) -> typing.List[IoController]:
        """Returns every controller with an open IO stream."""
        ...
    def list_bus_ios(self, cell: str) -> typing.List[IoDescription]:
        """Lists every bus IO of a cell, and blocks until the answer arrives.
        The descriptions have no `group`, and the direction is the bus
        service's. On a PROFINET bus each IO has its `address`, from one
        more request. Ctrl+C ends the wait."""
        ...
    async def list_bus_ios_async(self, cell: str) -> typing.List[IoDescription]:
        """Lists like `list_bus_ios`, as an awaitable. Cancelling the task gives
        the listing up."""
        ...
    def list_controller_ios(self, cell: str, controller: str) -> typing.List[IoDescription]:
        """Lists every IO of a controller, and blocks until the answer arrives.
        Ctrl+C ends the wait.
    
        A description has the id that reads, writes and subscriptions take,
        and the direction, value type, unit and bounds. An IO of a kind this
        SDK does not know is left out. Raises `NovaError.InvalidInput` for a
        controller NOVA does not know."""
        ...
    async def list_controller_ios_async(self, cell: str, controller: str) -> typing.List[IoDescription]:
        """Lists like `list_controller_ios`, as an awaitable. Cancelling the
        task gives the listing up."""
        ...
    def nats_connected(self) -> bool:
        """Returns whether the shared NATS connection is up."""
        ...
    def nats_subjects(self) -> typing.List[str]:
        """Returns the NATS subjects the shared connection is subscribed to."""
        ...
    def read_bus(self, cell: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads bus IOs once, and blocks until the values arrive. Ctrl+C ends
        the wait. `source` says where from, as with `read_controller`."""
        ...
    async def read_bus_async(self, cell: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads like `read_bus`, as an awaitable, as `read_controller_async`
        does."""
        ...
    def read_controller(self, cell: str, controller: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads controller IOs once, and blocks until the values arrive.
        Ctrl+C ends the wait.
    
        `source` says where from. `Latest`, the default, takes IOs a
        subscription of this service watches from its live stream at once,
        without a request to NOVA, and reads other IOs from NOVA. `Nova`
        always reads from NOVA. A controller's reads from NOVA go one at a
        time, so it waits for those before it."""
        ...
    async def read_controller_async(self, cell: str, controller: str, ios: typing.List[str], source: typing.Optional[ReadSource] = ...) -> dict[str, IoValue]:
        """Reads like `read_controller`, as an awaitable. The read is sent once
        awaited, and cancelling the task gives it up."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Publishes changes (`io_changed`) and connection trouble
        (`io_stream_failed`) on `bus`. `None` detaches the bus."""
        ...
    def set_token(self, token: typing.Optional[str]) -> None:
        """Sends `token` from now on, or no token, and keeps every subscription.
    
        A host that renews its own token calls this, for example after an
        `io_stream_failed` event with the reason `AUTH`. Calls and
        connections made from now on carry the new token, and a connection
        waiting to reopen reopens at once. It never waits. Raises
        `NovaError.InvalidInput` for a token that cannot go into a header.
    
        On a service made with `with_sign_in` the host's token wins over a
        refresh under way, whose result is dropped. Once the instance
        refuses the host's token, the sign-in renews it as any other."""
        ...
    def subscribe_bus(self, cell: str, ios: typing.List[str]) -> IoSubscription:
        """Watches bus IOs of a cell and blocks until their first values arrive.
        It works as `subscribe_controller`. An IO nothing has written yet, as
        on a new instance, has no value: it is left out of
        `initial_values()` until its first value comes."""
        ...
    def subscribe_controller(self, cell: str, controller: str, ios: typing.List[str]) -> IoSubscription:
        """Watches IOs of a controller and blocks until their first values
        arrive. Ctrl+C ends the wait.
    
        Raises `NovaError.InvalidInput` for an unknown IO, and nothing stays
        subscribed then. The first values come one REST read after the call,
        and never go back (docs/domains/io-order.md). IOs another
        subscription of this service watches are not read again: their
        values are shared."""
        ...
    def watched_bus(self, cell: str) -> typing.List[str]:
        """Returns the watched bus IOs of a cell."""
        ...
    def watched_controller(self, cell: str, controller: str) -> typing.List[str]:
        """Returns the watched IOs of a controller, which its stream carries."""
        ...
    def write_bus(self, cell: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes values to the cell's bus IOs, and blocks until NOVA answers.
        Ctrl+C ends the wait."""
        ...
    async def write_bus_async(self, cell: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes like `write_bus`, as an awaitable, as `write_controller_async`
        does."""
        ...
    def write_controller(self, cell: str, controller: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes values to a controller's IOs, and blocks until NOVA answers.
        A virtual controller takes inputs and outputs, and a physical one
        only outputs. Ctrl+C ends the wait, and the write may still land."""
        ...
    async def write_controller_async(self, cell: str, controller: str, values: typing.Mapping[str, IoValue | bool | int | float]) -> None:
        """Writes like `write_controller`, as an awaitable. The write is sent
        once awaited, after the writes awaited before it. A cancelled write
        that still waits behind another write never goes out, and one already
        sent runs to its end."""
        ...

class JointSource(typing.Protocol):
    """A source of joint samples for a registered connector kind.

    In Python, any object with a `next(timeout)` method will do, or a plain
    function `next(timeout)`."""
    def next(self, timeout: float) -> typing.Optional[typing.List[float]]:
        """Waits up to `timeout` seconds for the next joints, and returns None when
        none came.
    
        It runs on a thread of the stream's own, never on the caller's. Raise
        to end the stream for good. A `NovaError` ends it with the reason
        its kind names:
    
        - `NovaError.Timeout`: `TIMEOUT`;
        - `Auth`: `AUTH`;
        - `Closed`: `CLOSED`;
        - `Protocol`: `PROTOCOL`;
        - `Transport`: `REFUSED`;
        - a 404: `NOT_FOUND`.
    
        It ends the stream quietly. Any other exception ends it as `CLOSED`.
    
        In Python such an exception is reported to `sys.unraisablehook`, as a
        bug of the source. So is a value that is not a list of floats or None,
        as a `TypeError`."""
        ...

class JointStream(JointStreamProtocol):
    """A running joint-position stream, from
    `MotionGroupConnector.connect_motion_group()`.

    `next(timeout)` gives the joints, and `close()` stops the stream. In the
    browser `wait_joints()` and `take_joints()` give them.

    In Python the end of a `with` block stops it too, and a `for` loop over
    it waits for each sample with no limit. The loop ends once `close()`
    closed the stream, and raises as `next()` does when the stream ended on
    its own or the SDK shut down."""
    def close(self) -> None:
        """Stops the stream.
    
        Its connection closes, and its reader, a task on the SDK's runtime, is gone
        when this returns. The call waits at most 0.5 s for the reader. In the
        browser it waits for nothing: the reader lets go on the event loop."""
        ...
    def end_reason(self) -> typing.Optional[StreamReason]:
        """Returns why the stream ended on its own, for example a dropped connection
        or a refused token.
    
        It returns None while the stream runs, and for one closed."""
        ...
    def next(self, timeout: typing.Optional[float] = ...) -> typing.Optional[typing.List[float]]:
        """Returns the next changed joint positions, and blocks for up to `timeout`
        seconds (None: no limit).
    
        It returns None when the timeout passed first. Once the stream ended on its
        own, it raises what the stream ended with, and `end_reason()` says why. It
        raises `NovaError.Closed` once the stream was closed, and a `close()` from
        another thread ends the wait. Ctrl+C ends the wait."""
        ...
    def __enter__(self) -> typing.Self: ...
    def __exit__(self, *args: object) -> None: ...
    async def aclose(self) -> None:
        """`close()`, from a coroutine (`contextlib.aclosing`)."""
    async def __aenter__(self) -> typing.Self: ...
    async def __aexit__(self, *args: object) -> None: ...
    def __iter__(self) -> typing.Self: ...
    def __next__(self) -> typing.List[float]:
        """`next()` with no limit: the next one. The loop ends once `close()` closed
        it, and raises what `next()` raised otherwise."""

class JointStreamProtocol(typing.Protocol):
    """A running joint-position stream, from
    `MotionGroupConnector.connect_motion_group()`.

    `next(timeout)` gives the joints, and `close()` stops the stream. In the
    browser `wait_joints()` and `take_joints()` give them.

    In Python the end of a `with` block stops it too, and a `for` loop over
    it waits for each sample with no limit. The loop ends once `close()`
    closed the stream, and raises as `next()` does when the stream ended on
    its own or the SDK shut down."""
    def close(self) -> None:
        """Stops the stream.
    
        Its connection closes, and its reader, a task on the SDK's runtime, is gone
        when this returns. The call waits at most 0.5 s for the reader. In the
        browser it waits for nothing: the reader lets go on the event loop."""
        ...
    def end_reason(self) -> typing.Optional[StreamReason]:
        """Returns why the stream ended on its own, for example a dropped connection
        or a refused token.
    
        It returns None while the stream runs, and for one closed."""
        ...
    def next(self, timeout: typing.Optional[float] = ...) -> typing.Optional[typing.List[float]]:
        """Returns the next changed joint positions, and blocks for up to `timeout`
        seconds (None: no limit).
    
        It returns None when the timeout passed first. Once the stream ended on its
        own, it raises what the stream ended with, and `end_reason()` says why. It
        raises `NovaError.Closed` once the stream was closed, and a `close()` from
        another thread ends the wait. Ctrl+C ends the wait."""
        ...

class MotionGroupConnector(MotionGroupConnectorProtocol):
    """Connects to one motion group and streams its joint positions:

    ur10e = MotionGroupTarget(
    nova=NovaTarget(host="192.168.1.1"),
    cell="cell",
    controller="@ur-control",
    motion_group="0+ur10e",
    )
    connector = MotionGroupConnector(ur10e)
    with connector.connect_motion_group() as stream:
    while (joints := stream.next(1.0)) is not None:
    print(joints)"""
    def __init__(self, target: MotionGroupTarget, joint_threshold: float = 0.001) -> None:
        """Returns a connector for the motion group `target`.
    
        The target's `secure` selects `wss://`, and its `token` is sent as a
        header. `joint_threshold` is the smallest per-joint change, in
        radians, that makes a new sample. It raises `NovaError.InvalidInput`
        for arguments it can't use."""
        ...
    def connect_motion_group(self) -> JointStream:
        """Connects and streams, and blocks until the connection is made.
    
        The stream's reader is a task on the SDK's runtime. It raises what
        connecting failed with. Ctrl+C ends the wait."""
        ...

class MotionGroupConnectorProtocol(typing.Protocol):
    """Connects to one motion group and streams its joint positions:

    ur10e = MotionGroupTarget(
    nova=NovaTarget(host="192.168.1.1"),
    cell="cell",
    controller="@ur-control",
    motion_group="0+ur10e",
    )
    connector = MotionGroupConnector(ur10e)
    with connector.connect_motion_group() as stream:
    while (joints := stream.next(1.0)) is not None:
    print(joints)"""
    def connect_motion_group(self) -> JointStream:
        """Connects and streams, and blocks until the connection is made.
    
        The stream's reader is a task on the SDK's runtime. It raises what
        connecting failed with. Ctrl+C ends the wait."""
        ...

class PollSet(PollSetProtocol):
    """Reads many scene refs in one call, from `MotionGroupRegistry.poll_set`:

    robots = registry.poll_set(["/World/ur10e", "/World/ur5e"])
    for scene_ref, joints in zip(robots.scene_refs(), robots.poll()):  # once per frame
    if joints is not None:
    ...

    `poll()` and `peek()` answer for each ref, in order, as the registry's own
    `poll` and `peek` do. They never wait. A set keeps none of the registry
    alive. Once the registry is let go of, every ref reads as None.

    In Python they keep the GIL."""
    def len(self) -> int:
        """Returns how many refs it reads (`len(poll_set)`).
    
        It never waits.
    
        In Python it keeps the GIL."""
        ...
    def peek(self) -> typing.List[typing.Optional[typing.List[float]]]:
        """Returns the last sample of each ref, whether a poll took it or not.
    
        A ref reads None before its first sample, or when the ref stopped or never
        started. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def poll(self) -> typing.List[typing.Optional[typing.List[float]]]:
        """Returns the newest sample of each ref since the last poll of it.
    
        A ref reads None when nothing is new, or when the ref stopped or never
        started. One that ended on its own still hands out what it had. If a ref
        is listed twice, the second gets None when the first took a sample. It
        never waits. Call it once per frame.
    
        In Python it keeps the GIL."""
        ...
    def scene_refs(self) -> typing.List[str]:
        """Returns its scene refs, in the order `poll()` and `peek()` answer for
        them."""
        ...
    def __len__(self) -> int: ...

class PollSetProtocol(typing.Protocol):
    """Reads many scene refs in one call, from `MotionGroupRegistry.poll_set`:

    robots = registry.poll_set(["/World/ur10e", "/World/ur5e"])
    for scene_ref, joints in zip(robots.scene_refs(), robots.poll()):  # once per frame
    if joints is not None:
    ...

    `poll()` and `peek()` answer for each ref, in order, as the registry's own
    `poll` and `peek` do. They never wait. A set keeps none of the registry
    alive. Once the registry is let go of, every ref reads as None.

    In Python they keep the GIL."""
    def len(self) -> int:
        """Returns how many refs it reads (`len(poll_set)`).
    
        It never waits.
    
        In Python it keeps the GIL."""
        ...
    def peek(self) -> typing.List[typing.Optional[typing.List[float]]]:
        """Returns the last sample of each ref, whether a poll took it or not.
    
        A ref reads None before its first sample, or when the ref stopped or never
        started. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def poll(self) -> typing.List[typing.Optional[typing.List[float]]]:
        """Returns the newest sample of each ref since the last poll of it.
    
        A ref reads None when nothing is new, or when the ref stopped or never
        started. One that ended on its own still hands out what it had. If a ref
        is listed twice, the second gets None when the first took a sample. It
        never waits. Call it once per frame.
    
        In Python it keeps the GIL."""
        ...
    def scene_refs(self) -> typing.List[str]:
        """Returns its scene refs, in the order `poll()` and `peek()` answer for
        them."""
        ...

class SignIn(SignInProtocol):
    """The token source of one instance, from `Session.sign_in_for`: the
    provider token of the session for its host, renewed when the instance
    refuses it.

    An `IoService` (`IoService.from_sign_in`), an `ExternalJointsResponder`
    (`ExternalJointsResponder.with_sign_in`) and a `MotionGroupRegistry`
    (`set_sign_in`) take it. Each of their streams asks it for the token on
    every connect, and has it renewed once when the instance refuses the
    token (HTTP 401 or 403). So a token renewed for one reaches the others
    without a restart. A provider token goes out only over TLS: on a target
    with `secure` false, or a host no provider owns, the target's own token
    goes. Native only: the browser has no provider resolver."""
    def provider(self) -> typing.Optional[str]:
        """Returns the provider whose token goes to the instance, or None over a
        plain connection or for a host no provider owns. It never waits."""
        ...
    def set_token(self, token: typing.Optional[str]) -> None:
        """Sends `token` from now on, or the provider's again with None.
    
        The IO services on this source take it at once; the streams of
        responders and registries on their next connect. It wins until the
        instance refuses it; then the source renews the token through the
        provider. It never waits. It raises `NovaError.InvalidInput` for a
        token that cannot go into a header, and changes nothing then."""
        ...
    @property
    def target(self) -> NovaTarget:
        """Property: the instance it gives tokens for, with the target's own
        token."""
        ...
    def token(self) -> typing.Optional[str]:
        """Returns the token to send now: the one set with `set_token`, else
        the provider's, refreshed first when it expires within 300 s, else
        the target's own. It blocks while a refresh runs."""
        ...
    async def token_async(self) -> typing.Optional[str]:
        """`token` to await."""
        ...

class SignInProtocol(typing.Protocol):
    """The token source of one instance, from `Session.sign_in_for`: the
    provider token of the session for its host, renewed when the instance
    refuses it.

    An `IoService` (`IoService.from_sign_in`), an `ExternalJointsResponder`
    (`ExternalJointsResponder.with_sign_in`) and a `MotionGroupRegistry`
    (`set_sign_in`) take it. Each of their streams asks it for the token on
    every connect, and has it renewed once when the instance refuses the
    token (HTTP 401 or 403). So a token renewed for one reaches the others
    without a restart. A provider token goes out only over TLS: on a target
    with `secure` false, or a host no provider owns, the target's own token
    goes. Native only: the browser has no provider resolver."""
    def provider(self) -> typing.Optional[str]:
        """Returns the provider whose token goes to the instance, or None over a
        plain connection or for a host no provider owns. It never waits."""
        ...
    def set_token(self, token: typing.Optional[str]) -> None:
        """Sends `token` from now on, or the provider's again with None.
    
        The IO services on this source take it at once; the streams of
        responders and registries on their next connect. It wins until the
        instance refuses it; then the source renews the token through the
        provider. It never waits. It raises `NovaError.InvalidInput` for a
        token that cannot go into a header, and changes nothing then."""
        ...
    @property
    def target(self) -> NovaTarget:
        """Property: the instance it gives tokens for, with the target's own
        token."""
        ...
    def token(self) -> typing.Optional[str]:
        """Returns the token to send now: the one set with `set_token`, else
        the provider's, refreshed first when it expires within 300 s, else
        the target's own. It blocks while a refresh runs."""
        ...
    async def token_async(self) -> typing.Optional[str]:
        """`token` to await."""
        ...

class MotionGroupRegistry(MotionGroupRegistryProtocol):
    """Owns the joint-stream lifecycle of a set of motion groups, each named by an
    opaque scene ref.

    The scene ref can be, for example, a USD prim path or a Blender object
    name. The registry never resolves it.

    registry = MotionGroupRegistry()
    registry.start("/World/ur10e", ur10e)  # a MotionGroupTarget
    joints = registry.poll("/World/ur10e")  # once per frame
    registry.stop("/World/ur10e")

    One connector kind is built in: `nova-websocket`, NOVA's motion group state
    stream. `register_connector` adds kinds of the host's own, which `start`
    selects with `kind`."""
    def __init__(self) -> None:
        """Returns a registry with the built-in kind and no streams."""
        ...
    def active_refs(self) -> typing.List[str]:
        """Returns the active scene refs.
    
        It never waits.
    
        In Python it keeps the GIL."""
        ...
    def begin(self, scene_ref: str, target: MotionGroupTarget, options: typing.Optional[StartOptions] = ...) -> None:
        """Starts streaming as `start` does, with the same arguments, without
        waiting for it to connect.
    
        The arguments are checked at once, and it raises as `start` raises. Then
        the start is accepted: `stream_state` says `CONNECTING` and `is_active` is
        True. The call returns then. The built-in kind connects in the background.
        It publishes `stream_started`, or `stream_ended` with the reason.
        `wait_started` waits for it. A registered kind's factory runs on this
        thread before this returns, and what it raises comes out of `begin`. In
        the browser, while the ref's previous source is still held, the factory
        runs once that let go instead: what it raises then ends the start. A
        registered kind given options with a `reconnect` raises
        `NovaError.InvalidInput` at once, because its factory runs once.
    
        Consider a call from a subscriber of the start's own `stream_started`,
        which is not delivered yet. A registered kind raises `NovaError.InvalidState`, and
        the built-in kind is begun. In a `Delivery.DISPATCH` subscriber, a restart
        of its own ref streams."""
        ...
    def default_start_options(self) -> StartOptions:
        """Returns the options that a start given none uses: `StartOptions()`
        until `set_default_start_options`."""
        ...
    def is_active(self, scene_ref: str) -> bool:
        """Returns whether `scene_ref` is active.
    
        A ref is active when it is started, not stopped, and not ended on its own.
        A start still connecting counts. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def peek(self, scene_ref: str) -> typing.Optional[typing.List[float]]:
        """Returns the last joint sample, whether `poll` took it or not, or None if
        none came.
    
        It never waits.
    
        In Python it keeps the GIL."""
        ...
    def poll(self, scene_ref: str) -> typing.Optional[typing.List[float]]:
        """Returns the newest joint sample since the last `poll`, or None if nothing
        new came.
    
        It never waits. Call it once per frame. `poll_set`
        reads many refs in one call.
    
        In Python it keeps the GIL."""
        ...
    def poll_set(self, scene_refs: typing.List[str]) -> PollSet:
        """Returns a `PollSet` of `scene_refs`, in this order.
    
        The set reads their samples in one call each frame. That takes one lock of
        the registry, with the refs passed once. A ref need not be started yet. It
        reads as None until it streams."""
        ...
    def register_connector(self, kind: str, factory: ConnectorFactory | typing.Callable[[MotionGroupTarget, float], object]) -> None:
        """Registers, or replaces, the connector of `kind`.
    
        `factory` is called as `factory(target, joint_threshold)` by the call
        that starts a stream of this kind, with the start's `MotionGroupTarget`
        and its options' `joint_threshold`. It
        returns the stream's `JointSource`, which is any object with
        `next(timeout)`, and whose calls run on a thread of the stream's own.
        Streams already running keep theirs.
    
        In Python a bound method is held weakly: once its object is collected,
        a start of this kind raises `NovaError.Closed`. A function, an object
        with `connect` and a method of an object that takes no weak reference
        are held until replaced."""
        ...
    def remove_sign_in(self, host: str) -> None:
        """Drops the sign-in of `host`: its streams send their target's token
        again from the next connect on. It never waits."""
        ...
    def set_default_start_options(self, options: StartOptions) -> None:
        """Sets the options that a start given none uses, from the next start on.
    
        Use it, for example, to have every stream reconnect.
        `StartOptions()` restores the defaults, which means no reconnect. The
        reconnect applies to the built-in kind only: a registered kind started
        with the defaults is not given it. It raises `NovaError.InvalidInput`
        for options it can't use, and leaves the defaults as they were."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Reports stream lifecycle changes on `bus`.
    
        The changes are started, stopped, ended and reconnecting. `None` detaches
        the bus."""
        ...
    def set_sign_in(self, sign_in: SignIn) -> None:
        """Has the built-in kind take its token from `sign_in` for every secure
        stream to the sign-in's host, in place of the target's token, from
        the next connect on. It replaces the sign-in of that host set
        before, and never waits.
    
        Every connect, the first and each reconnect, asks the sign-in for
        the token, so a token it renewed for another stream reaches this one
        without a restart. A connect refused for its token (HTTP 401 or 403)
        has the sign-in renew it once, with a `stream_reconnecting` of
        reason `AUTH`, and connects again at once. A refusal of the renewed
        token ends the stream with reason `AUTH`, as without a sign-in. A
        registered kind gets the target as it was given. Native only."""
        ...
    def start(self, scene_ref: str, target: MotionGroupTarget, options: typing.Optional[StartOptions] = ...) -> None:
        """Starts streaming the motion group `target` for `scene_ref`, and blocks
        until it streams.
    
        The target's `secure` selects `wss://`, and its `token` is sent as a
        bearer token. A cloud instance needs both. `options` picks the connector
        kind, what the stream sends and whether it reconnects. None uses the
        registry's (`set_default_start_options`). It raises these:
    
        - `NovaError.AlreadyActive` for a ref already streaming;
        - `NovaError.UnknownConnectorKind`;
        - what connecting failed with;
        - `NovaError.Cancelled` when a `stop` of the ref came first;
        - what a registered kind's factory raised, as raised.
    
        It returns once the stream's `stream_started` is queued on the bus. It does
        not wait for the subscribers to return from it (`EventBus.wait_delivered`
        waits for that).
    
        The options' `reconnect` has the built-in kind connect again once lost
        or not connected. Ctrl+C ends the wait and starts nothing."""
        ...
    def stop(self, scene_ref: str) -> None:
        """Stops streaming for `scene_ref`, if it is active.
    
        A stream is active while it streams or still connects, and its connect is
        cut off. `stream_state` then says `STOPPED`. A ref whose stream is over is
        forgotten, and `stream_state` says None for it. Otherwise the call does
        nothing.
    
        It waits for nothing. A registered kind's source may still be inside `next`
        when this returns, and `next` is not called again. Letting go of the
        registry waits for that, for up to 1 s."""
        ...
    def stream_state(self, scene_ref: str) -> typing.Optional[StreamStatus]:
        """Returns where the last start of `scene_ref` is.
    
        It returns None for a ref never started, or forgotten by a `stop`. Each
        change is written before its event is published, so the result is never
        behind the events. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def wait_started(self, scene_ref: str, timeout: typing.Optional[float] = ...) -> None:
        """Blocks until the last start of `scene_ref` streams, or streamed, for at
        most `timeout` seconds (None: no limit).
    
        A start that ended or was stopped while streaming counts too. While the
        start reconnects, it waits on. It raises these:
    
        - what the start ended with, if it could not connect (`stream_state()` has
        the reason);
        - `NovaError.Cancelled`, if the start was stopped while it connected;
        - `NovaError.InvalidState`, for a ref never started, or from a subscriber
        of the start's own `stream_started`;
        - `NovaError.Timeout`, if the start still connects when the time is up.
    
        Ctrl+C ends the wait and leaves the stream as it is."""
        ...
    async def wait_started_async(self, scene_ref: str) -> None:
        """Does what `wait_started` does, as an awaitable, with the same results and
        exceptions.
    
        It has no timeout of its own. Cancelling it ends the wait and leaves the
        stream as it is. A pending await holds the registry, and a `stop` ends
        it.
    
        In Python `asyncio.wait_for` bounds it, and cancelling the task cancels
        it."""
        ...

class MotionGroupRegistryProtocol(typing.Protocol):
    """Owns the joint-stream lifecycle of a set of motion groups, each named by an
    opaque scene ref.

    The scene ref can be, for example, a USD prim path or a Blender object
    name. The registry never resolves it.

    registry = MotionGroupRegistry()
    registry.start("/World/ur10e", ur10e)  # a MotionGroupTarget
    joints = registry.poll("/World/ur10e")  # once per frame
    registry.stop("/World/ur10e")

    One connector kind is built in: `nova-websocket`, NOVA's motion group state
    stream. `register_connector` adds kinds of the host's own, which `start`
    selects with `kind`."""
    def active_refs(self) -> typing.List[str]:
        """Returns the active scene refs.
    
        It never waits.
    
        In Python it keeps the GIL."""
        ...
    def begin(self, scene_ref: str, target: MotionGroupTarget, options: typing.Optional[StartOptions] = ...) -> None:
        """Starts streaming as `start` does, with the same arguments, without
        waiting for it to connect.
    
        The arguments are checked at once, and it raises as `start` raises. Then
        the start is accepted: `stream_state` says `CONNECTING` and `is_active` is
        True. The call returns then. The built-in kind connects in the background.
        It publishes `stream_started`, or `stream_ended` with the reason.
        `wait_started` waits for it. A registered kind's factory runs on this
        thread before this returns, and what it raises comes out of `begin`. In
        the browser, while the ref's previous source is still held, the factory
        runs once that let go instead: what it raises then ends the start. A
        registered kind given options with a `reconnect` raises
        `NovaError.InvalidInput` at once, because its factory runs once.
    
        Consider a call from a subscriber of the start's own `stream_started`,
        which is not delivered yet. A registered kind raises `NovaError.InvalidState`, and
        the built-in kind is begun. In a `Delivery.DISPATCH` subscriber, a restart
        of its own ref streams."""
        ...
    def default_start_options(self) -> StartOptions:
        """Returns the options that a start given none uses: `StartOptions()`
        until `set_default_start_options`."""
        ...
    def is_active(self, scene_ref: str) -> bool:
        """Returns whether `scene_ref` is active.
    
        A ref is active when it is started, not stopped, and not ended on its own.
        A start still connecting counts. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def peek(self, scene_ref: str) -> typing.Optional[typing.List[float]]:
        """Returns the last joint sample, whether `poll` took it or not, or None if
        none came.
    
        It never waits.
    
        In Python it keeps the GIL."""
        ...
    def poll(self, scene_ref: str) -> typing.Optional[typing.List[float]]:
        """Returns the newest joint sample since the last `poll`, or None if nothing
        new came.
    
        It never waits. Call it once per frame. `poll_set`
        reads many refs in one call.
    
        In Python it keeps the GIL."""
        ...
    def poll_set(self, scene_refs: typing.List[str]) -> PollSet:
        """Returns a `PollSet` of `scene_refs`, in this order.
    
        The set reads their samples in one call each frame. That takes one lock of
        the registry, with the refs passed once. A ref need not be started yet. It
        reads as None until it streams."""
        ...
    def register_connector(self, kind: str, factory: ConnectorFactory | typing.Callable[[MotionGroupTarget, float], object]) -> None:
        """Registers, or replaces, the connector of `kind`.
    
        `factory` is called as `factory(target, joint_threshold)` by the call
        that starts a stream of this kind, with the start's `MotionGroupTarget`
        and its options' `joint_threshold`. It
        returns the stream's `JointSource`, which is any object with
        `next(timeout)`, and whose calls run on a thread of the stream's own.
        Streams already running keep theirs.
    
        In Python a bound method is held weakly: once its object is collected,
        a start of this kind raises `NovaError.Closed`. A function, an object
        with `connect` and a method of an object that takes no weak reference
        are held until replaced."""
        ...
    def remove_sign_in(self, host: str) -> None:
        """Drops the sign-in of `host`: its streams send their target's token
        again from the next connect on. It never waits."""
        ...
    def set_default_start_options(self, options: StartOptions) -> None:
        """Sets the options that a start given none uses, from the next start on.
    
        Use it, for example, to have every stream reconnect.
        `StartOptions()` restores the defaults, which means no reconnect. The
        reconnect applies to the built-in kind only: a registered kind started
        with the defaults is not given it. It raises `NovaError.InvalidInput`
        for options it can't use, and leaves the defaults as they were."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Reports stream lifecycle changes on `bus`.
    
        The changes are started, stopped, ended and reconnecting. `None` detaches
        the bus."""
        ...
    def set_sign_in(self, sign_in: SignIn) -> None:
        """Has the built-in kind take its token from `sign_in` for every secure
        stream to the sign-in's host, in place of the target's token, from
        the next connect on. It replaces the sign-in of that host set
        before, and never waits.
    
        Every connect, the first and each reconnect, asks the sign-in for
        the token, so a token it renewed for another stream reaches this one
        without a restart. A connect refused for its token (HTTP 401 or 403)
        has the sign-in renew it once, with a `stream_reconnecting` of
        reason `AUTH`, and connects again at once. A refusal of the renewed
        token ends the stream with reason `AUTH`, as without a sign-in. A
        registered kind gets the target as it was given. Native only."""
        ...
    def start(self, scene_ref: str, target: MotionGroupTarget, options: typing.Optional[StartOptions] = ...) -> None:
        """Starts streaming the motion group `target` for `scene_ref`, and blocks
        until it streams.
    
        The target's `secure` selects `wss://`, and its `token` is sent as a
        bearer token. A cloud instance needs both. `options` picks the connector
        kind, what the stream sends and whether it reconnects. None uses the
        registry's (`set_default_start_options`). It raises these:
    
        - `NovaError.AlreadyActive` for a ref already streaming;
        - `NovaError.UnknownConnectorKind`;
        - what connecting failed with;
        - `NovaError.Cancelled` when a `stop` of the ref came first;
        - what a registered kind's factory raised, as raised.
    
        It returns once the stream's `stream_started` is queued on the bus. It does
        not wait for the subscribers to return from it (`EventBus.wait_delivered`
        waits for that).
    
        The options' `reconnect` has the built-in kind connect again once lost
        or not connected. Ctrl+C ends the wait and starts nothing."""
        ...
    def stop(self, scene_ref: str) -> None:
        """Stops streaming for `scene_ref`, if it is active.
    
        A stream is active while it streams or still connects, and its connect is
        cut off. `stream_state` then says `STOPPED`. A ref whose stream is over is
        forgotten, and `stream_state` says None for it. Otherwise the call does
        nothing.
    
        It waits for nothing. A registered kind's source may still be inside `next`
        when this returns, and `next` is not called again. Letting go of the
        registry waits for that, for up to 1 s."""
        ...
    def stream_state(self, scene_ref: str) -> typing.Optional[StreamStatus]:
        """Returns where the last start of `scene_ref` is.
    
        It returns None for a ref never started, or forgotten by a `stop`. Each
        change is written before its event is published, so the result is never
        behind the events. It never waits.
    
        In Python it keeps the GIL."""
        ...
    def wait_started(self, scene_ref: str, timeout: typing.Optional[float] = ...) -> None:
        """Blocks until the last start of `scene_ref` streams, or streamed, for at
        most `timeout` seconds (None: no limit).
    
        A start that ended or was stopped while streaming counts too. While the
        start reconnects, it waits on. It raises these:
    
        - what the start ended with, if it could not connect (`stream_state()` has
        the reason);
        - `NovaError.Cancelled`, if the start was stopped while it connected;
        - `NovaError.InvalidState`, for a ref never started, or from a subscriber
        of the start's own `stream_started`;
        - `NovaError.Timeout`, if the start still connects when the time is up.
    
        Ctrl+C ends the wait and leaves the stream as it is."""
        ...
    async def wait_started_async(self, scene_ref: str) -> None:
        """Does what `wait_started` does, as an awaitable, with the same results and
        exceptions.
    
        It has no timeout of its own. Cancelling it ends the wait and leaves the
        stream as it is. A pending await holds the registry, and a `stop` ends
        it.
    
        In Python `asyncio.wait_for` bounds it, and cancelling the task cancels
        it."""
        ...

class ProviderResolver(ProviderResolverProtocol):
    """Which configured OAuth provider owns a host, and so which token to send
    to it, for a caller that holds only a host.

    `reload` asks each provider's portal for its instances. It blocks and
    makes one request per provider, so run it off the UI thread. Every lookup
    after it is a cache read, safe from any thread.

    resolver = ProviderResolver()
    resolver.reload(configs, credentials,
    [i.host for i in instances.custom_instances()])
    token = resolver.token_for_host(configs, credentials, "xyz.instance.wandelbots.io")"""
    def __init__(self) -> None:
        """Creates a resolver that knows no host yet."""
        ...
    def auth_config_id_for_host(self, host: str) -> typing.Optional[str]:
        """Returns the identifier of the provider owning `host`, or None for an
        unknown host or one that needs no sign-in.
    
        The call is a cache read. It never waits, and keeps the GIL."""
        ...
    def cloud_instances(self) -> typing.List[CloudInstance]:
        """Returns the cloud instances of the last reload, of every provider.
    
        The call never waits, and keeps the GIL."""
        ...
    def invalidate(self) -> None:
        """Forgets the map, so the next `reload` starts afresh.
    
        Call it after a sign-out or a change of the providers."""
        ...
    @property
    def is_loaded(self) -> bool:
        """Property: whether a `reload` ever completed.
    
        Until one has, a lookup cannot tell "not an instance" from "not looked
        at yet". The call never waits, and keeps the GIL."""
        ...
    def knows_host(self, host: str) -> bool:
        """Whether `host` was in the last reload at all, as a cloud or a custom
        instance.
    
        The call never waits, and keeps the GIL."""
        ...
    def reload(self, configs: AuthConfigStore, credentials: CredentialStore, custom_hosts: typing.List[str] = ...) -> ReloadReport:
        """Asks every provider of `configs` for its instances, and rebuilds the
        host-to-provider map.
    
        The call uses the tokens of `credentials`, refreshed where needed.
        `custom_hosts`, the on-premises hosts, map to no provider, so a lookup
        tells them from unknown hosts. A provider that fails is skipped and
        named in the report, and it is not fatal. After a failure that may
        pass (no answer, a timeout, a server error) it keeps its hosts and
        instances from the reload before; a refused token or no token drops
        them. The call blocks, and Ctrl+C
        ends the wait. The reload runs on and lands."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Publishes `instance_reachable` on `bus` for each cloud instance a
        reload finds.
    
        Passing None detaches the bus."""
        ...
    def token_for_host(self, configs: AuthConfigStore, credentials: CredentialStore, host: str) -> typing.Optional[str]:
        """Returns a usable bearer token for `host`, refreshed if it is near
        expiry.
    
        The result is None for a host that needs none, an unknown host, or a
        provider that is not signed in. The call raises like
        `CredentialStore.auth_token` when the refresh fails. It blocks when it
        refreshes, and Ctrl+C ends the wait."""
        ...

class ProviderResolverProtocol(typing.Protocol):
    """Which configured OAuth provider owns a host, and so which token to send
    to it, for a caller that holds only a host.

    `reload` asks each provider's portal for its instances. It blocks and
    makes one request per provider, so run it off the UI thread. Every lookup
    after it is a cache read, safe from any thread.

    resolver = ProviderResolver()
    resolver.reload(configs, credentials,
    [i.host for i in instances.custom_instances()])
    token = resolver.token_for_host(configs, credentials, "xyz.instance.wandelbots.io")"""
    def auth_config_id_for_host(self, host: str) -> typing.Optional[str]:
        """Returns the identifier of the provider owning `host`, or None for an
        unknown host or one that needs no sign-in.
    
        The call is a cache read. It never waits, and keeps the GIL."""
        ...
    def cloud_instances(self) -> typing.List[CloudInstance]:
        """Returns the cloud instances of the last reload, of every provider.
    
        The call never waits, and keeps the GIL."""
        ...
    def invalidate(self) -> None:
        """Forgets the map, so the next `reload` starts afresh.
    
        Call it after a sign-out or a change of the providers."""
        ...
    @property
    def is_loaded(self) -> bool:
        """Property: whether a `reload` ever completed.
    
        Until one has, a lookup cannot tell "not an instance" from "not looked
        at yet". The call never waits, and keeps the GIL."""
        ...
    def knows_host(self, host: str) -> bool:
        """Whether `host` was in the last reload at all, as a cloud or a custom
        instance.
    
        The call never waits, and keeps the GIL."""
        ...
    def reload(self, configs: AuthConfigStore, credentials: CredentialStore, custom_hosts: typing.List[str] = ...) -> ReloadReport:
        """Asks every provider of `configs` for its instances, and rebuilds the
        host-to-provider map.
    
        The call uses the tokens of `credentials`, refreshed where needed.
        `custom_hosts`, the on-premises hosts, map to no provider, so a lookup
        tells them from unknown hosts. A provider that fails is skipped and
        named in the report, and it is not fatal. After a failure that may
        pass (no answer, a timeout, a server error) it keeps its hosts and
        instances from the reload before; a refused token or no token drops
        them. The call blocks, and Ctrl+C
        ends the wait. The reload runs on and lands."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Publishes `instance_reachable` on `bus` for each cloud instance a
        reload finds.
    
        Passing None detaches the bus."""
        ...
    def token_for_host(self, configs: AuthConfigStore, credentials: CredentialStore, host: str) -> typing.Optional[str]:
        """Returns a usable bearer token for `host`, refreshed if it is near
        expiry.
    
        The result is None for a host that needs none, an unknown host, or a
        provider that is not signed in. The call raises like
        `CredentialStore.auth_token` when the refresh fails. It blocks when it
        refreshes, and Ctrl+C ends the wait."""
        ...

class Session(SessionProtocol):
    """The sign-in state of an application, built once: its provider configs,
    its stored tokens and, natively, which provider owns which host.

    Every method names the provider by its id in `configs` and looks its
    config up itself; an id that is not configured raises
    `NovaError.InvalidInput`. The portal calls fetch their own token,
    refreshed first when it expires within 300 s, and raise
    `NovaError.Auth` when signed out.

    session = Session(configs, credentials)
    await session.sign_in_async("lab", on_code)
    session.reload()
    io = IoService.from_sign_in(session.sign_in_for(NovaTarget(host=host, secure=True)))"""
    def __init__(self, configs: AuthConfigStore, credentials: CredentialStore, resolver: typing.Optional[ProviderResolver] = ...) -> None:
        """Creates a session on `configs` and `credentials`, and on `resolver`,
        or a resolver of its own when none is given. Nothing is loaded yet:
        `reload` asks the portals."""
        ...
    def check_token(self, provider: str, token: str) -> None:
        """Checks `token`, obtained elsewhere, against `provider`'s portal by
        listing its instances with it. It raises `NovaError.Auth` when the
        portal refuses the token, and what the request failed with
        otherwise. It stores nothing, and blocks at most 10 s."""
        ...
    async def check_token_async(self, provider: str, token: str) -> None:
        """`check_token` to await. Cancelling it cancels the request."""
        ...
    @property
    def configs(self) -> AuthConfigStore:
        """Property: the provider configs it holds."""
        ...
    @property
    def credentials(self) -> CredentialStore:
        """Property: the stored tokens it holds."""
        ...
    def list_cloud_instances(self, provider: str) -> CloudInstanceList:
        """Lists the cloud instances of `provider`'s portal with the session's
        token. It blocks for the refresh and at most 10 s for the portal."""
        ...
    async def list_cloud_instances_async(self, provider: str) -> CloudInstanceList:
        """`list_cloud_instances` to await. Cancelling it cancels the request."""
        ...
    def provider_for_host(self, host: str) -> typing.Optional[str]:
        """Returns the provider that owns `host`, or None. Reload first. It
        never waits."""
        ...
    def refresh(self, provider: str) -> typing.Optional[str]:
        """Refreshes the access token of `provider` now and returns it, or None
        without a refresh token. It blocks while the provider answers."""
        ...
    async def refresh_async(self, provider: str) -> typing.Optional[str]:
        """`refresh` to await. Cancelling it stores nothing."""
        ...
    def reload(self, custom_hosts: typing.List[str] = ...) -> ReloadReport:
        """Asks every signed-in provider's portal for its instances, and
        rebuilds which provider owns which host. `custom_hosts` map to no
        provider. It blocks until every portal answered, as
        `ProviderResolver.reload` does."""
        ...
    async def reload_async(self, custom_hosts: typing.List[str] = ...) -> ReloadReport:
        """`reload` to await: each provider's refresh and listing in turn.
        Cancelling it changes nothing."""
        ...
    @property
    def resolver(self) -> ProviderResolver:
        """Property: the provider resolver it holds."""
        ...
    def set_instance_status(self, provider: str, instance_id: str, status: InstanceStatus) -> None:
        """Starts or stops the cloud instance `instance_id` of `provider`, with
        the session's token. It blocks as `list_cloud_instances` does."""
        ...
    async def set_instance_status_async(self, provider: str, instance_id: str, status: InstanceStatus) -> None:
        """`set_instance_status` to await. Cancelling it cancels the request;
        whether the portal acted on it by then is up to the portal."""
        ...
    def sign_in(self, provider: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """Runs the device-code sign-in of `provider` and stores its tokens.
        Returns the access token.
    
        `on_code` gets the code to show. It blocks while the user
        authorizes, up to the code's expiry. In Python Ctrl+C ends the wait."""
        ...
    async def sign_in_async(self, provider: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """`sign_in` to await. Cancelling it stores nothing."""
        ...
    def sign_in_for(self, target: NovaTarget) -> SignIn:
        """Returns the token source for the instance `target`, which an
        `IoService`, an `ExternalJointsResponder` and a
        `MotionGroupRegistry` share. It never waits."""
        ...
    def sign_out(self, provider: str) -> None:
        """Removes the tokens of `provider` and, natively, forgets which hosts
        the providers listed, so the next `reload` asks again. An unknown
        provider has no tokens and raises nothing. It never waits.
    
        Until that reload no host maps to a provider, so a `SignIn` sends its
        target's own token even after a new sign-in: reload once the user
        signed in again. To forget the cloud list without signing out, call
        `invalidate()` on the session's `resolver`."""
        ...
    def token(self, provider: str, refresh_buffer_secs: float = 300.0) -> typing.Optional[str]:
        """Returns a usable access token of `provider`, refreshed first when it
        expires within `refresh_buffer_secs`, or None when signed out.
    
        It blocks while a refresh runs. It raises what the refresh failed
        with; a refused refresh removes the tokens."""
        ...
    async def token_async(self, provider: str, refresh_buffer_secs: float = 300.0) -> typing.Optional[str]:
        """`token` to await. Cancelling it cancels the refresh, which then
        stores nothing."""
        ...
    def token_for_host(self, host: str) -> typing.Optional[str]:
        """Returns the token of the provider that owns `host`, refreshed first
        when it expires within 300 s, or None when no provider owns it or it
        is signed out. Reload first. It blocks while a refresh runs."""
        ...
    async def token_for_host_async(self, host: str) -> typing.Optional[str]:
        """`token_for_host` to await. Cancelling it cancels the refresh, which
        then stores nothing."""
        ...

class SessionProtocol(typing.Protocol):
    """The sign-in state of an application, built once: its provider configs,
    its stored tokens and, natively, which provider owns which host.

    Every method names the provider by its id in `configs` and looks its
    config up itself; an id that is not configured raises
    `NovaError.InvalidInput`. The portal calls fetch their own token,
    refreshed first when it expires within 300 s, and raise
    `NovaError.Auth` when signed out.

    session = Session(configs, credentials)
    await session.sign_in_async("lab", on_code)
    session.reload()
    io = IoService.from_sign_in(session.sign_in_for(NovaTarget(host=host, secure=True)))"""
    def check_token(self, provider: str, token: str) -> None:
        """Checks `token`, obtained elsewhere, against `provider`'s portal by
        listing its instances with it. It raises `NovaError.Auth` when the
        portal refuses the token, and what the request failed with
        otherwise. It stores nothing, and blocks at most 10 s."""
        ...
    async def check_token_async(self, provider: str, token: str) -> None:
        """`check_token` to await. Cancelling it cancels the request."""
        ...
    @property
    def configs(self) -> AuthConfigStore:
        """Property: the provider configs it holds."""
        ...
    @property
    def credentials(self) -> CredentialStore:
        """Property: the stored tokens it holds."""
        ...
    def list_cloud_instances(self, provider: str) -> CloudInstanceList:
        """Lists the cloud instances of `provider`'s portal with the session's
        token. It blocks for the refresh and at most 10 s for the portal."""
        ...
    async def list_cloud_instances_async(self, provider: str) -> CloudInstanceList:
        """`list_cloud_instances` to await. Cancelling it cancels the request."""
        ...
    def provider_for_host(self, host: str) -> typing.Optional[str]:
        """Returns the provider that owns `host`, or None. Reload first. It
        never waits."""
        ...
    def refresh(self, provider: str) -> typing.Optional[str]:
        """Refreshes the access token of `provider` now and returns it, or None
        without a refresh token. It blocks while the provider answers."""
        ...
    async def refresh_async(self, provider: str) -> typing.Optional[str]:
        """`refresh` to await. Cancelling it stores nothing."""
        ...
    def reload(self, custom_hosts: typing.List[str] = ...) -> ReloadReport:
        """Asks every signed-in provider's portal for its instances, and
        rebuilds which provider owns which host. `custom_hosts` map to no
        provider. It blocks until every portal answered, as
        `ProviderResolver.reload` does."""
        ...
    async def reload_async(self, custom_hosts: typing.List[str] = ...) -> ReloadReport:
        """`reload` to await: each provider's refresh and listing in turn.
        Cancelling it changes nothing."""
        ...
    @property
    def resolver(self) -> ProviderResolver:
        """Property: the provider resolver it holds."""
        ...
    def set_instance_status(self, provider: str, instance_id: str, status: InstanceStatus) -> None:
        """Starts or stops the cloud instance `instance_id` of `provider`, with
        the session's token. It blocks as `list_cloud_instances` does."""
        ...
    async def set_instance_status_async(self, provider: str, instance_id: str, status: InstanceStatus) -> None:
        """`set_instance_status` to await. Cancelling it cancels the request;
        whether the portal acted on it by then is up to the portal."""
        ...
    def sign_in(self, provider: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """Runs the device-code sign-in of `provider` and stores its tokens.
        Returns the access token.
    
        `on_code` gets the code to show. It blocks while the user
        authorizes, up to the code's expiry. In Python Ctrl+C ends the wait."""
        ...
    async def sign_in_async(self, provider: str, on_code: SignInCallback | typing.Callable[[str, str, typing.Optional[str]], object]) -> str:
        """`sign_in` to await. Cancelling it stores nothing."""
        ...
    def sign_in_for(self, target: NovaTarget) -> SignIn:
        """Returns the token source for the instance `target`, which an
        `IoService`, an `ExternalJointsResponder` and a
        `MotionGroupRegistry` share. It never waits."""
        ...
    def sign_out(self, provider: str) -> None:
        """Removes the tokens of `provider` and, natively, forgets which hosts
        the providers listed, so the next `reload` asks again. An unknown
        provider has no tokens and raises nothing. It never waits.
    
        Until that reload no host maps to a provider, so a `SignIn` sends its
        target's own token even after a new sign-in: reload once the user
        signed in again. To forget the cloud list without signing out, call
        `invalidate()` on the session's `resolver`."""
        ...
    def token(self, provider: str, refresh_buffer_secs: float = 300.0) -> typing.Optional[str]:
        """Returns a usable access token of `provider`, refreshed first when it
        expires within `refresh_buffer_secs`, or None when signed out.
    
        It blocks while a refresh runs. It raises what the refresh failed
        with; a refused refresh removes the tokens."""
        ...
    async def token_async(self, provider: str, refresh_buffer_secs: float = 300.0) -> typing.Optional[str]:
        """`token` to await. Cancelling it cancels the refresh, which then
        stores nothing."""
        ...
    def token_for_host(self, host: str) -> typing.Optional[str]:
        """Returns the token of the provider that owns `host`, refreshed first
        when it expires within 300 s, or None when no provider owns it or it
        is signed out. Reload first. It blocks while a refresh runs."""
        ...
    async def token_for_host_async(self, host: str) -> typing.Optional[str]:
        """`token_for_host` to await. Cancelling it cancels the refresh, which
        then stores nothing."""
        ...

class TrajectoryPlanner(TrajectoryPlannerProtocol):
    """The trajectory planner owns the poses, the settings, the plan and its
    execution. A UI renders from `state()`, calls the verbs, and follows the
    `plan_*`, `ik_completed` and `execution_*` events on the bus that
    `set_event_bus` attached.

    planner = TrajectoryPlanner()
    planner.set_target(ur10e)  # a MotionGroupTarget
    planner.set_poses([PoseSpec(pose=Pose6(position=[400, 0, 300], orientation=[3.14, 0, 0]))])
    planner.plan_from_current()
    planner.execute().wait()

    `compute_iks`, the plans, `current_joints`, `current_pose` and the
    go-tos are blocking network calls. Ctrl+C ends their wait. Call them off
    the UI thread, or await `plan_async()` in an asyncio loop."""
    def __init__(self) -> None:
        """Makes a planner with no target, no poses and default settings."""
        ...
    def add_pose(self, pose: PoseSpec) -> int:
        """Appends a pose and returns its id. It raises `NovaError.InvalidInput`
        for a pose it can't use. It raises `NovaError.InvalidState` once no id
        is left, which happens after restoring an id of 2**53 - 1."""
        ...
    def cancel_plan(self) -> None:
        """Asks the running plan, or go-to, to give up at once. It raises
        `NovaError.Cancelled` and stores nothing. It does nothing when none
        runs, and it never cancels a later one."""
        ...
    def compute_iks(self, refetch_all: bool = False) -> None:
        """Fetches the IK of the poses that have none, or of all poses with
        `refetch_all`. It blocks. Ctrl+C ends the wait, and the fetch goes
        on."""
        ...
    async def compute_iks_async(self, refetch_all: bool = False) -> None:
        """Runs `compute_iks()` as an awaitable. Cancelling it gives the fetch
        up; the results that came in by then are not written back."""
        ...
    def current_joints(self) -> typing.List[float]:
        """Reads the robot's current joints from its controller. It blocks.
        Ctrl+C ends the wait."""
        ...
    async def current_joints_async(self) -> typing.List[float]:
        """Runs `current_joints()` as an awaitable."""
        ...
    def current_pose(self) -> Pose6:
        """Returns the robot's current TCP pose. It is the forward kinematics of
        the robot's current joints with the settings' TCP. A plan that starts
        where the robot is uses it as its first pose. It blocks. Ctrl+C ends
        the wait."""
        ...
    async def current_pose_async(self) -> Pose6:
        """Runs `current_pose()` as an awaitable."""
        ...
    def execute(self) -> Execution:
        """Executes the planned trajectory and returns the run at once. You can
        wait on the run, or follow the `execution_*` events.
        Ctrl+C as it returns stops the run."""
        ...
    def execution_state(self) -> ExecutionState:
        """Returns the executor's state alone. `state()` folds it in. It never
        waits, and it keeps the GIL."""
        ...
    def jump_to(self, target: GoToTarget) -> None:
        """Sets a virtual robot straight to `target`, given as for `move_to`.
        This is a jump, not a motion. It blocks. It is refused while an
        execution runs. Ctrl+C before it set the joints keeps the robot where
        it is. A jump that was already sent still lands."""
        ...
    async def jump_to_async(self, target: GoToTarget) -> None:
        """Runs `jump_to()` as an awaitable. Cancelled before it set the joints,
        the robot stays where it is."""
        ...
    def last_plan_failure(self) -> typing.Optional[PlanFailure]:
        """Returns why the last plan failed. It is `None` when the plan
        succeeded, while a plan runs and before any plan. It is set before
        `plan_failed` is published."""
        ...
    def move_pose(self, pose_id: int, index: int) -> None:
        """Moves the pose with `pose_id` to position `index` of the plan order.
        Its IK stays."""
        ...
    def move_to(self, target: GoToTarget) -> Execution:
        """Moves the robot from where it is to `target`, along a joint
        point-to-point move planned with the settings. It blocks while it
        plans. Then it returns the run, as `execute()` gives it. The poses and
        the plan stay.
    
        Ctrl+C, or `stop()` or `cancel_plan()` from another thread, while it
        plans means nothing moves. A run that started just before Ctrl+C is
        stopped. Ctrl+C as it returns stops the run."""
        ...
    async def move_to_async(self, target: GoToTarget) -> Execution:
        """Runs `move_to()` as an awaitable. It returns the run once the run
        started. Cancelled while it plans, nothing moves. The poses and the
        plan stay."""
        ...
    def pause(self) -> None:
        """Pauses the running execution."""
        ...
    def plan(self, cancel: typing.Optional[CallCancel] = ...) -> JointTrajectory:
        """Plans the poses from the first one and returns the trajectory. It
        blocks, often for long and especially for collision-free planning.
        Progress arrives as `plan_progress` events. A pose or settings edit
        made meanwhile is kept and the stale plan is discarded. The call
        raises a `NovaError` with "the poses or settings changed while
        planning".
    
        `cancel` gives this plan up, see `CallCancel`. Ctrl+C gives it up
        too. `last_plan_failure()` says why a plan failed, and
        `plan_explained` says it for this plan's own."""
        ...
    async def plan_async(self) -> JointTrajectory:
        """Runs `plan()` as an awaitable. It runs on the SDK's runtime, from the
        first await on.
    
        Cancelling the awaiting task gives the plan up. Its request is
        closed, nothing is stored, and `last_plan_failure()` says cancelled.
        If the plan ended before the cancel reached it, the task raises
        `CancelledError` while the plan stays stored, and
        `planned_trajectory()` returns it. It raises as `plan()` does."""
        ...
    def plan_explained(self, start: PlanStart, cancel: typing.Optional[CallCancel] = ...) -> PlanResult:
        """Runs `plan()` (`PlanStart.FIRST_POSE`) or `plan_from_current()`
        (`PlanStart.CURRENT`) without raising. It returns a `PlanResult` with
        the trajectory, or with the error and this plan's own failure. Ctrl+C
        still raises `KeyboardInterrupt` and gives the plan up."""
        ...
    async def plan_explained_async(self, start: PlanStart) -> PlanResult:
        """Runs `plan_explained()` as an awaitable, in the way `plan_async()`
        does."""
        ...
    def plan_from_current(self, cancel: typing.Optional[CallCancel] = ...) -> JointTrajectory:
        """Plans from where the robot stands. Its current joints are the start
        and every pose, the first one too, is a target, so one pose is
        enough. Otherwise it works as `plan()`."""
        ...
    async def plan_from_current_async(self) -> JointTrajectory:
        """Runs `plan_from_current()` as an awaitable, in the way `plan_async()`
        does."""
        ...
    def planned_trajectory(self) -> typing.Optional[JointTrajectory]:
        """Returns the planned trajectory. It is `None` until a plan succeeded,
        and again after any edit."""
        ...
    def pose(self, pose_id: int) -> typing.Optional[PlannedPose]:
        """Returns the pose with `pose_id`, or `None`."""
        ...
    def pose_index(self, pose_id: int) -> typing.Optional[int]:
        """Returns where the pose with `pose_id` is in the plan order, or
        `None`."""
        ...
    def poses(self) -> typing.List[PlannedPose]:
        """Returns every pose in plan order, with its id and IK."""
        ...
    def remove_pose(self, pose_id: int) -> None:
        """Removes the pose with `pose_id`."""
        ...
    def restore_plan(self, trajectory: JointTrajectory, tcp: typing.Optional[str] = ...) -> None:
        """Restores a trajectory planned before, for example from a saved
        configuration, without planning again. `tcp` is the TCP the trajectory
        was planned with. It raises `NovaError.InvalidInput` for a trajectory
        that can't be executed."""
        ...
    def restore_poses(self, poses: typing.List[PlannedPose]) -> typing.List[int]:
        """Replaces every pose with the `PlannedPose`s from `poses()` and keeps
        their ids and IK. It returns their ids. A pose with id 0 gets a fresh
        one."""
        ...
    def resume(self) -> None:
        """Resumes a paused execution."""
        ...
    def select_joint_config(self, pose_id: int, config_index: int) -> None:
        """Selects the IK solution `config_index` of the pose with `pose_id`."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Publishes planner and execution events on `bus`. `None` detaches the
        bus."""
        ...
    def set_poses(self, poses: typing.List[PoseSpec]) -> typing.List[int]:
        """Replaces every pose and returns their ids, in order. Their IK is
        unknown until `compute_iks`. It invalidates the plan. It raises
        `NovaError.InvalidInput` and changes nothing for a pose it can't use."""
        ...
    def set_settings(self, settings: PlannerSettings) -> None:
        """Replaces all the settings. A field you leave out takes its default,
        not its current value. To change one setting, read `settings()`,
        change it and pass it back. It invalidates the plan. It raises
        `NovaError.InvalidInput` and changes nothing for a value that can't be
        planned with, such as NaN, a limit that is not positive, or a
        percentage outside 0 to 100."""
        ...
    def set_target(self, target: MotionGroupTarget, scene_ref: str = '') -> None:
        """Sets the motion group to plan and execute against: `target`, whose
        `secure` selects TLS and whose `token` is sent as a bearer token.
        `scene_ref` tags the events. Another motion group clears every pose's
        IK and the plan, and publishes `plan_invalidated`. Pose ids stay. It
        raises `NovaError.InvalidInput` for a target it can't use."""
        ...
    def settings(self) -> PlannerSettings:
        """Returns the settings."""
        ...
    def state(self) -> PlannerState:
        """Returns the one state a UI renders from. One pose is `READY_TO_PLAN`
        (or `NEEDS_IK`). `plan_from_current` plans from it, while `plan` wants
        two. It never waits, and it keeps the GIL."""
        ...
    def stop(self) -> None:
        """Stops the running execution. A go-to that is still planning or
        jumping is cancelled too, so the robot does not start moving after a
        stop."""
        ...
    def update_pose(self, pose_id: int, pose: PoseSpec) -> None:
        """Replaces the spec of the pose with `pose_id`. Its IK is dropped when
        the pose or its TCP changed."""
        ...

class TrajectoryPlannerProtocol(typing.Protocol):
    """The trajectory planner owns the poses, the settings, the plan and its
    execution. A UI renders from `state()`, calls the verbs, and follows the
    `plan_*`, `ik_completed` and `execution_*` events on the bus that
    `set_event_bus` attached.

    planner = TrajectoryPlanner()
    planner.set_target(ur10e)  # a MotionGroupTarget
    planner.set_poses([PoseSpec(pose=Pose6(position=[400, 0, 300], orientation=[3.14, 0, 0]))])
    planner.plan_from_current()
    planner.execute().wait()

    `compute_iks`, the plans, `current_joints`, `current_pose` and the
    go-tos are blocking network calls. Ctrl+C ends their wait. Call them off
    the UI thread, or await `plan_async()` in an asyncio loop."""
    def add_pose(self, pose: PoseSpec) -> int:
        """Appends a pose and returns its id. It raises `NovaError.InvalidInput`
        for a pose it can't use. It raises `NovaError.InvalidState` once no id
        is left, which happens after restoring an id of 2**53 - 1."""
        ...
    def cancel_plan(self) -> None:
        """Asks the running plan, or go-to, to give up at once. It raises
        `NovaError.Cancelled` and stores nothing. It does nothing when none
        runs, and it never cancels a later one."""
        ...
    def compute_iks(self, refetch_all: bool = False) -> None:
        """Fetches the IK of the poses that have none, or of all poses with
        `refetch_all`. It blocks. Ctrl+C ends the wait, and the fetch goes
        on."""
        ...
    async def compute_iks_async(self, refetch_all: bool = False) -> None:
        """Runs `compute_iks()` as an awaitable. Cancelling it gives the fetch
        up; the results that came in by then are not written back."""
        ...
    def current_joints(self) -> typing.List[float]:
        """Reads the robot's current joints from its controller. It blocks.
        Ctrl+C ends the wait."""
        ...
    async def current_joints_async(self) -> typing.List[float]:
        """Runs `current_joints()` as an awaitable."""
        ...
    def current_pose(self) -> Pose6:
        """Returns the robot's current TCP pose. It is the forward kinematics of
        the robot's current joints with the settings' TCP. A plan that starts
        where the robot is uses it as its first pose. It blocks. Ctrl+C ends
        the wait."""
        ...
    async def current_pose_async(self) -> Pose6:
        """Runs `current_pose()` as an awaitable."""
        ...
    def execute(self) -> Execution:
        """Executes the planned trajectory and returns the run at once. You can
        wait on the run, or follow the `execution_*` events.
        Ctrl+C as it returns stops the run."""
        ...
    def execution_state(self) -> ExecutionState:
        """Returns the executor's state alone. `state()` folds it in. It never
        waits, and it keeps the GIL."""
        ...
    def jump_to(self, target: GoToTarget) -> None:
        """Sets a virtual robot straight to `target`, given as for `move_to`.
        This is a jump, not a motion. It blocks. It is refused while an
        execution runs. Ctrl+C before it set the joints keeps the robot where
        it is. A jump that was already sent still lands."""
        ...
    async def jump_to_async(self, target: GoToTarget) -> None:
        """Runs `jump_to()` as an awaitable. Cancelled before it set the joints,
        the robot stays where it is."""
        ...
    def last_plan_failure(self) -> typing.Optional[PlanFailure]:
        """Returns why the last plan failed. It is `None` when the plan
        succeeded, while a plan runs and before any plan. It is set before
        `plan_failed` is published."""
        ...
    def move_pose(self, pose_id: int, index: int) -> None:
        """Moves the pose with `pose_id` to position `index` of the plan order.
        Its IK stays."""
        ...
    def move_to(self, target: GoToTarget) -> Execution:
        """Moves the robot from where it is to `target`, along a joint
        point-to-point move planned with the settings. It blocks while it
        plans. Then it returns the run, as `execute()` gives it. The poses and
        the plan stay.
    
        Ctrl+C, or `stop()` or `cancel_plan()` from another thread, while it
        plans means nothing moves. A run that started just before Ctrl+C is
        stopped. Ctrl+C as it returns stops the run."""
        ...
    async def move_to_async(self, target: GoToTarget) -> Execution:
        """Runs `move_to()` as an awaitable. It returns the run once the run
        started. Cancelled while it plans, nothing moves. The poses and the
        plan stay."""
        ...
    def pause(self) -> None:
        """Pauses the running execution."""
        ...
    def plan(self, cancel: typing.Optional[CallCancel] = ...) -> JointTrajectory:
        """Plans the poses from the first one and returns the trajectory. It
        blocks, often for long and especially for collision-free planning.
        Progress arrives as `plan_progress` events. A pose or settings edit
        made meanwhile is kept and the stale plan is discarded. The call
        raises a `NovaError` with "the poses or settings changed while
        planning".
    
        `cancel` gives this plan up, see `CallCancel`. Ctrl+C gives it up
        too. `last_plan_failure()` says why a plan failed, and
        `plan_explained` says it for this plan's own."""
        ...
    async def plan_async(self) -> JointTrajectory:
        """Runs `plan()` as an awaitable. It runs on the SDK's runtime, from the
        first await on.
    
        Cancelling the awaiting task gives the plan up. Its request is
        closed, nothing is stored, and `last_plan_failure()` says cancelled.
        If the plan ended before the cancel reached it, the task raises
        `CancelledError` while the plan stays stored, and
        `planned_trajectory()` returns it. It raises as `plan()` does."""
        ...
    def plan_explained(self, start: PlanStart, cancel: typing.Optional[CallCancel] = ...) -> PlanResult:
        """Runs `plan()` (`PlanStart.FIRST_POSE`) or `plan_from_current()`
        (`PlanStart.CURRENT`) without raising. It returns a `PlanResult` with
        the trajectory, or with the error and this plan's own failure. Ctrl+C
        still raises `KeyboardInterrupt` and gives the plan up."""
        ...
    async def plan_explained_async(self, start: PlanStart) -> PlanResult:
        """Runs `plan_explained()` as an awaitable, in the way `plan_async()`
        does."""
        ...
    def plan_from_current(self, cancel: typing.Optional[CallCancel] = ...) -> JointTrajectory:
        """Plans from where the robot stands. Its current joints are the start
        and every pose, the first one too, is a target, so one pose is
        enough. Otherwise it works as `plan()`."""
        ...
    async def plan_from_current_async(self) -> JointTrajectory:
        """Runs `plan_from_current()` as an awaitable, in the way `plan_async()`
        does."""
        ...
    def planned_trajectory(self) -> typing.Optional[JointTrajectory]:
        """Returns the planned trajectory. It is `None` until a plan succeeded,
        and again after any edit."""
        ...
    def pose(self, pose_id: int) -> typing.Optional[PlannedPose]:
        """Returns the pose with `pose_id`, or `None`."""
        ...
    def pose_index(self, pose_id: int) -> typing.Optional[int]:
        """Returns where the pose with `pose_id` is in the plan order, or
        `None`."""
        ...
    def poses(self) -> typing.List[PlannedPose]:
        """Returns every pose in plan order, with its id and IK."""
        ...
    def remove_pose(self, pose_id: int) -> None:
        """Removes the pose with `pose_id`."""
        ...
    def restore_plan(self, trajectory: JointTrajectory, tcp: typing.Optional[str] = ...) -> None:
        """Restores a trajectory planned before, for example from a saved
        configuration, without planning again. `tcp` is the TCP the trajectory
        was planned with. It raises `NovaError.InvalidInput` for a trajectory
        that can't be executed."""
        ...
    def restore_poses(self, poses: typing.List[PlannedPose]) -> typing.List[int]:
        """Replaces every pose with the `PlannedPose`s from `poses()` and keeps
        their ids and IK. It returns their ids. A pose with id 0 gets a fresh
        one."""
        ...
    def resume(self) -> None:
        """Resumes a paused execution."""
        ...
    def select_joint_config(self, pose_id: int, config_index: int) -> None:
        """Selects the IK solution `config_index` of the pose with `pose_id`."""
        ...
    def set_event_bus(self, bus: typing.Optional[EventBus]) -> None:
        """Publishes planner and execution events on `bus`. `None` detaches the
        bus."""
        ...
    def set_poses(self, poses: typing.List[PoseSpec]) -> typing.List[int]:
        """Replaces every pose and returns their ids, in order. Their IK is
        unknown until `compute_iks`. It invalidates the plan. It raises
        `NovaError.InvalidInput` and changes nothing for a pose it can't use."""
        ...
    def set_settings(self, settings: PlannerSettings) -> None:
        """Replaces all the settings. A field you leave out takes its default,
        not its current value. To change one setting, read `settings()`,
        change it and pass it back. It invalidates the plan. It raises
        `NovaError.InvalidInput` and changes nothing for a value that can't be
        planned with, such as NaN, a limit that is not positive, or a
        percentage outside 0 to 100."""
        ...
    def set_target(self, target: MotionGroupTarget, scene_ref: str = '') -> None:
        """Sets the motion group to plan and execute against: `target`, whose
        `secure` selects TLS and whose `token` is sent as a bearer token.
        `scene_ref` tags the events. Another motion group clears every pose's
        IK and the plan, and publishes `plan_invalidated`. Pose ids stay. It
        raises `NovaError.InvalidInput` for a target it can't use."""
        ...
    def settings(self) -> PlannerSettings:
        """Returns the settings."""
        ...
    def state(self) -> PlannerState:
        """Returns the one state a UI renders from. One pose is `READY_TO_PLAN`
        (or `NEEDS_IK`). `plan_from_current` plans from it, while `plan` wants
        two. It never waits, and it keeps the GIL."""
        ...
    def stop(self) -> None:
        """Stops the running execution. A go-to that is still planning or
        jumping is cancelled too, so the robot does not start moving after a
        stop."""
        ...
    def update_pose(self, pose_id: int, pose: PoseSpec) -> None:
        """Replaces the spec of the pose with `pose_id`. Its IK is dropped when
        the pose or its TCP changed."""
        ...

class EventCallback(typing.Protocol):
    """A subscriber.

    `on_event` is called with every event published from its subscription on.
    In Python a plain function `callback(event)` is enough."""
    def on_event(self, event: Event) -> None:
        """Receives one event.
    
        An exception it raises comes out of the `dispatch()` that ran it. On
        the bus's own thread it is reported as unraisable."""
        ...

class SignInCallback(typing.Protocol):
    """Receives the device code during a sign-in, to show the user.

    The user opens `verification_uri` and enters `user_code`. Alternatively
    the user opens `verification_uri_complete`, which has the code filled in,
    when the provider gives one.

    In Python a plain function
    `on_code(verification_uri, user_code, verification_uri_complete)` is
    enough."""
    def on_code(self, verification_uri: str, user_code: str, verification_uri_complete: typing.Optional[str]) -> None:
        """Runs when the code is in. An exception it raises ends the sign-in and
        comes out of it."""
        ...

class ConnectorFactory(typing.Protocol):
    """Makes the sources of a registered connector kind.

    In Python, a plain function `factory(target, joint_threshold)` will do."""
    def connect(self, target: MotionGroupTarget, joint_threshold: float) -> JointSource:
        """Returns a source for this motion group.
    
        It is called by the call that starts the source (`start`, `begin`), and
        what it raises comes out of that call."""
        ...

__all__ = ['InternalError', 'AuthProvider', 'CloudInstanceStatus', 'CollisionFreeAlgorithm', 'EventKind', 'StreamReason', 'EventCode', 'EventSource', 'ExecutionResult', 'PlanFailureReason', 'StorageKind', 'NovaConnectionError', 'NovaError', 'NovaAuthError', 'NovaTimeoutError', 'IoValue', 'IoDirection', 'IoValueType', 'ModbusArea', 'ModbusByteOrder', 'Snap7Area', 'BusAddress', 'NovaSupport', 'MotionType', 'Blending', 'ProviderFailureReason', 'SafetyZoneShape', 'SafetyZoneGeometry', 'SkipReason', 'StreamState', 'SubscriptionState', 'Delivery', 'ExecutionState', 'GoToTarget', 'InstanceStatus', 'NovaInstance', 'PlanStart', 'PlannerState', 'ReadSource', 'AuthConfigEntry', 'CloudInstance', 'SkippedCloudEntry', 'CloudInstanceList', 'CollisionFree', 'NovaTarget', 'ControllerTarget', 'CustomInstance', 'DiscoveredMotionGroup', 'DiscoveredController', 'DiscoveredCell', 'DiscoveredInstance', 'Event', 'JointTrajectory', 'PlanFailure', 'ExecutionOutcome', 'ExecutionSettings', 'IoChange', 'IoController', 'ProfinetAddress', 'ModbusAddress', 'Snap7Address', 'IoDescription', 'JointCommand', 'JointState', 'LimitsOverride', 'MotionGroupTarget', 'NovaFeature', 'NovaCompatibility', 'Payload', 'PlanResult', 'Pose6', 'PoseSpec', 'PoseIk', 'PlannedPose', 'PlannerSettings', 'ProviderCount', 'ProviderFailure', 'Reconnect', 'ReloadReport', 'Rgb', 'SafetyZonePart', 'SafetyZone', 'SkippedZone', 'SafetyZones', 'StartOptions', 'StreamStatus', 'SubscriptionStatus', 'SupportedNova', 'TomlReport', 'ValidHost', 'check_nova', 'check_nova_async', 'classify_nova_version', 'decimate_indices', 'default_auth_config_entry', 'discover_cells', 'discover_cells_async', 'discover_instance', 'discover_instance_async', 'is_cloud_host', 'list_cloud_instances', 'list_cloud_instances_async', 'normalize_host', 'prepare_external_control', 'prepare_external_control_async', 'probe_version', 'probe_version_async', 'safety_zones', 'safety_zones_async', 'segment_speeds', 'set_controller_mode', 'set_controller_mode_async', 'set_instance_status', 'set_instance_status_async', 'set_runtime_threads', 'set_user_agent', 'shutdown', 'speeds_to_colors', 'supported_nova', 'user_agent', 'validate_host', 'weighted_joint_distance', 'AuthConfig', 'AuthConfigProtocol', 'AuthConfigStore', 'AuthConfigStoreProtocol', 'CallCancel', 'CallCancelProtocol', 'EventStream', 'EventStreamProtocol', 'EventBus', 'EventBusProtocol', 'CredentialStore', 'CredentialStoreProtocol', 'Execution', 'ExecutionProtocol', 'ExternalControl', 'ExternalControlProtocol', 'ExternalJointsResponder', 'ExternalJointsResponderProtocol', 'ExternalJointsStream', 'ExternalJointsStreamProtocol', 'InstanceRegistry', 'InstanceRegistryProtocol', 'IoSubscription', 'IoSubscriptionProtocol', 'IoService', 'IoServiceProtocol', 'JointSource', 'JointStream', 'JointStreamProtocol', 'MotionGroupConnector', 'MotionGroupConnectorProtocol', 'PollSet', 'PollSetProtocol', 'SignIn', 'SignInProtocol', 'MotionGroupRegistry', 'MotionGroupRegistryProtocol', 'ProviderResolver', 'ProviderResolverProtocol', 'Session', 'SessionProtocol', 'TrajectoryPlanner', 'TrajectoryPlannerProtocol', 'EventCallback', 'SignInCallback', 'ConnectorFactory']
