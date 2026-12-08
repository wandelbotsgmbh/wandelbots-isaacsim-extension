"""Tree of a dataset's poses and command routines, on the stage (export) or in NOVA (import).

Frames and routines carry a checkbox, and so do the stage's poses in the export; what
stays ticked is what gets published or imported. Every row shows its details in a
tooltip.
"""

from __future__ import annotations

from typing import Any, Callable, Iterator, Optional, Sequence

import omni.kit.app
import omni.ui as ui
import omni.usd
from omni.kit.async_engine import run_coroutine
from pxr import Usd

from wandelbots_api_client.v2.models import (
    CommandRoutine,
    DatasetFrame,
    DatasetPose,
    KinematicConfiguration,
)

from wandelbots.omni.core.teaching_datasets import (
    PoseSource,
    PrimFrame,
    PostureResolution,
    known_postures,
)
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    configuration_of,
    frame_id_of,
)
from wandelbots.omni.core.teaching_datasets.pose_export import PRIM_PATH_KEY
from wandelbots.omni.core.teaching_datasets.routine_builder import (
    RunSetup,
    group_poses_by_setup,
    routine_part_name,
    run_setup,
)
from wandelbots.omni.core.teaching_datasets.routine_models import (
    is_motion_command,
    unwrap,
)
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    COMMAND_ICONS,
    POSE_ICON,
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.wb_theme import (
    FONT_SIZE_SM,
    INDENT_STEP,
    SPACING_SM,
    TOOLTIP_RESET,
    TREEVIEW_STYLE,
    build_detail_tooltip,
)
from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.utils.math import relative_pose
from wandelbots.omni.utils.scene import SceneUtils

_ROW_HEIGHT = 24
# Matches the expander the Isaac Sim stage tree draws.
_EXPANDER_SIZE = 10
_CHECKBOX_SIZE = 16
_ICON_SIZE = 15
_WORLD_LABEL = "world"
_NO_VALUE = "--"
_ZERO_POSE = [0.0] * 6


class PreviewNode(ui.AbstractItem):
    """One row: a frame, a pose, a routine or one of its command lines."""

    def __init__(
        self,
        kind: str,  # "frame" | "pose" | "routine" | "command"
        label: str,
        detail: str = "",
        *,
        children: Optional[list["PreviewNode"]] = None,
        checkable: bool = False,
        command_type: str = "",
        prim_path: Optional[str] = None,
        issue: str = "",
        payload: Any = None,
        details: Optional[list[tuple[str, str | list[str]]]] = None,
        frame_id: Optional[str] = None,
    ) -> None:
        super().__init__()
        self.kind = kind
        self.label = label
        #: The grey right-hand column, the six-tuple for anything with a pose.
        self.detail = detail
        self.children: list["PreviewNode"] = children or []
        #: Ticked or not; None for a row without a checkbox, which follows its parent.
        self.check_model: Optional[ui.SimpleBoolModel] = (
            ui.SimpleBoolModel(True) if checkable else None
        )
        #: For a command row, which kind it is - the icon and nothing else uses it.
        self.command_type = command_type
        #: The stage prim this row stands for, selected on the stage when clicked.
        self.prim_path = prim_path
        #: Why something the pose needs is missing. Drawn in the warning colour.
        self.issue = issue
        #: What the tooltip calls the issue.
        self.issue_heading = "Missing"
        #: What the row was built from: a PoseSource, DatasetPose, routine or skill.
        self.payload = payload
        #: The rows of the detail tooltip.
        self.details = details or []
        #: For a frame row of a dataset, the frame it stands for.
        self.frame_id = frame_id
        #: Builds the right-hand column in place of ``detail``, such as an editor.
        self.detail_builder: Optional[Callable[[], None]] = None

    @property
    def checked(self) -> bool:
        return self.check_model is None or self.check_model.get_value_as_bool()


# -- values --------------------------------------------------------------------


def _num(value: float) -> str:
    """Six decimals, trailing zeros dropped: 0.516655, 1.2, 0."""
    text = f"{value:.6f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def _values(values: Sequence[float]) -> str:
    return ", ".join(_num(float(value)) for value in values)


def pose_text(pose_mm: Sequence[float], stage: Optional[Usd.Stage]) -> str:
    """A NOVA pose (mm, rotation vector) as ``(x, y, z, rx, ry, rz)`` in stage units."""
    position = [
        SceneUtils.millimeters_to_stage_value(float(value), stage)
        for value in pose_mm[:3]
    ]
    return f"({_values(position)}, {_values(pose_mm[3:6])})"


def _coordinates_caption(stage: Optional[Usd.Stage]) -> str:
    return f"Coordinates [{SceneUtils.get_unit_label(stage)}, rad]"


def configuration_text(configuration: KinematicConfiguration) -> str:
    """Shoulder, elbow and wrist branch, e.g. ``FRONT / DOWN / NO_FLIP``."""
    branch = configuration.kinematic_branch
    if branch is None:
        return "no branch"
    return " / ".join(
        str(getattr(part, "value", part))
        for part in (branch.shoulder_branch, branch.elbow_branch, branch.wrist_branch)
    )


def _nova_pose(
    position: Optional[Sequence[float]], orientation: Optional[Sequence[float]]
) -> list[float]:
    return list(position or [0.0, 0.0, 0.0]) + list(orientation or [0.0, 0.0, 0.0])


def _frame_node(
    label: str,
    pose_mm: Optional[Sequence[float]],
    stage: Optional[Usd.Stage],
    children: list[PreviewNode],
    prim_path: Optional[str] = None,
    frame_id: Optional[str] = None,
) -> PreviewNode:
    pose = list(pose_mm) if pose_mm is not None else _ZERO_POSE
    return PreviewNode(
        kind="frame",
        label=label,
        detail=pose_text(pose, stage),
        children=children,
        checkable=True,
        prim_path=prim_path,
        frame_id=frame_id,
        details=[
            ("type", "frame"),
            (_coordinates_caption(stage), pose_text(pose, stage)),
        ],
    )


def _pose_details(
    kind: str,
    pose_mm: Sequence[float],
    stage: Optional[Usd.Stage],
    configuration: str,
    tcp: str,
    joints: Optional[Sequence[float]] = None,
) -> list[tuple[str, str | list[str]]]:
    rows: list[tuple[str, str | list[str]]] = [
        ("type", kind),
        (_coordinates_caption(stage), pose_text(pose_mm, stage)),
        ("TCP", tcp),
    ]
    if joints:
        rows.append(("Joints [rad]", _values(joints)))
    rows.append(("Kinematic configuration", configuration))
    return rows


# -- export: what is on the stage ----------------------------------------------


def _source_configuration(source: PoseSource, postures: PostureResolution) -> str:
    configuration = postures.configurations.get(source.prim_path)
    if configuration is not None:
        return configuration_text(configuration)
    if source.prim_path in postures.missing:
        return f"missing - {postures.missing[source.prim_path]}"
    if source.prim_path in postures.pending:
        return "computed once an instance and a cell are selected"
    return _NO_VALUE


def _source_node(
    source: PoseSource, postures: PostureResolution, stage: Optional[Usd.Stage]
) -> PreviewNode:
    pose = _in_frame(source.frame_prim, source.world_pose)
    return PreviewNode(
        kind="pose",
        label=source.name or "(unnamed)",
        detail=pose_text(pose, stage),
        checkable=True,
        prim_path=source.prim_path,
        issue=postures.missing.get(source.prim_path, ""),
        payload=source,
        details=_pose_details(
            "ghost pose" if source.is_ghost else "pose",
            pose,
            stage,
            _source_configuration(source, postures),
            source.tcp or FLANGE_TCP,
            source.joint_values,
        ),
    )


def build_source_nodes(
    sources: list[PoseSource],
    postures: Optional[PostureResolution] = None,
    stage: Optional[Usd.Stage] = None,
) -> list[PreviewNode]:
    """The stage's poses under ``world``, nested in the prims that hold them.

    Every prim that holds poses is a frame, and so is every prim above it. Frames and
    poses are shown relative to the frame they are in, which is what the dataset stores.
    """
    if not sources:
        return []
    if postures is None:
        postures = known_postures(sources)
    members: dict[str, list[PoseSource]] = {}
    frames: dict[str, PrimFrame] = {}
    for source in sources:
        frame = source.frame_prim
        members.setdefault(frame.prim_path if frame else "", []).append(source)
        # The frames above it hold no poses but keep the stage's nesting.
        while frame is not None and frame.prim_path not in frames:
            frames[frame.prim_path] = frame
            frame = frame.parent_frame
    children_of: dict[str, list[PrimFrame]] = {}
    for frame in frames.values():
        parent = frame.parent_frame_path
        children_of.setdefault(parent if parent in frames else "", []).append(frame)

    def pose_nodes(path: str) -> list[PreviewNode]:
        return [
            _source_node(source, postures, stage)
            for source in sorted(members.get(path, []), key=lambda s: s.name or "")
        ]

    def frame_nodes(path: str) -> list[PreviewNode]:
        return [
            _frame_node(
                frame.name,
                _in_frame(frames.get(frame.parent_frame_path or ""), frame.world_pose),
                stage,
                frame_nodes(frame.prim_path) + pose_nodes(frame.prim_path),
                prim_path=frame.prim_path,
            )
            for frame in sorted(children_of.get(path, []), key=lambda f: f.prim_path)
        ]

    children = frame_nodes("") + pose_nodes("")
    return [cascade_ticks(_frame_node(_WORLD_LABEL, None, stage, children))]


def _in_frame(frame: Optional[PrimFrame], world_pose: WSPose) -> list[float]:
    """*world_pose* relative to *frame*, or in the world without one."""
    if frame is None:
        return list(world_pose.pose)
    return relative_pose(list(frame.world_pose.pose), list(world_pose.pose))


# -- import: what is in the dataset --------------------------------------------


def _dataset_pose_node(pose: DatasetPose, stage: Optional[Usd.Stage]) -> PreviewNode:
    values = _nova_pose(pose.pose.position, pose.pose.orientation)
    kinematic_configuration = configuration_of(pose.kinematic_configuration)
    configuration = (
        configuration_text(kinematic_configuration)
        if kinematic_configuration is not None
        else _NO_VALUE
    )
    return PreviewNode(
        kind="pose",
        label=pose.name or "(unnamed)",
        detail=pose_text(values, stage),
        prim_path=(pose.metadata or {}).get(PRIM_PATH_KEY),
        payload=pose,
        details=_pose_details("pose", values, stage, configuration, pose.tcp),
    )


def build_pose_nodes(
    poses: list[DatasetPose],
    frames: Optional[list[DatasetFrame]] = None,
    stage: Optional[Usd.Stage] = None,
) -> list[PreviewNode]:
    """The dataset's frames nested by reference frame under ``world``, poses beneath.

    Poses in the ``world`` frame sit directly under ``world``.
    """
    if not poses and not frames:
        return []
    by_frame: dict[str, list[DatasetPose]] = {}
    for pose in poses:
        by_frame.setdefault(frame_id_of(pose.frame) or "", []).append(pose)

    def pose_children(frame_id: str) -> list[PreviewNode]:
        return [
            _dataset_pose_node(pose, stage)
            for pose in sorted(by_frame.get(frame_id, []), key=lambda p: p.name or "")
        ]

    frame_list = list(frames or [])
    children_of: dict[str, list[DatasetFrame]] = {}
    for frame in frame_list:
        children_of.setdefault(frame.reference_frame or "", []).append(frame)

    def frame_node(frame: DatasetFrame, seen: frozenset[str]) -> PreviewNode:
        nested = [
            frame_node(child, seen | {frame.frame})
            for child in children_of.get(frame.frame, [])
            if child.frame not in seen
        ]
        return _frame_node(
            frame.name or frame.frame,
            _nova_pose(frame.pose.position, frame.pose.orientation),
            stage,
            nested + pose_children(frame.frame),
            frame_id=frame.frame,
        )

    children = [frame_node(f, frozenset()) for f in children_of.get("", [])]
    # Frames the dataset references but does not define.
    defined = {f.frame for f in frame_list}
    for frame_id in by_frame:
        if frame_id and frame_id not in defined:
            children.append(
                _frame_node(
                    frame_id, None, stage, pose_children(frame_id), frame_id=frame_id
                )
            )
    children += pose_children("")
    return [cascade_ticks(_frame_node(_WORLD_LABEL, None, stage, children))]


def _routine_node(
    label: str, payload: Any, lines: list[PreviewNode], detail: str = ""
) -> PreviewNode:
    return PreviewNode(
        kind="routine",
        label=label,
        detail=detail,
        children=lines,
        checkable=True,
        payload=payload,
        details=[
            ("type", "command routine"),
            ("Number of command lines", str(len(lines))),
            ("Command lines", [line.label for line in lines] or [_NO_VALUE]),
        ],
    )


def _command_line(
    label: str,
    *,
    command_type: str,
    motion_type: str,
    pose_mm: Optional[Sequence[float]],
    configuration: str,
    velocity: str,
    tcp: str,
    stage: Optional[Usd.Stage],
    prim_path: Optional[str] = None,
) -> PreviewNode:
    coordinates = pose_text(pose_mm, stage) if pose_mm is not None else _NO_VALUE
    return PreviewNode(
        kind="command",
        label=label,
        detail=coordinates if pose_mm is not None else "",
        command_type=command_type,
        prim_path=prim_path,
        details=[
            ("type", "command line"),
            ("Motion type", motion_type or _NO_VALUE),
            (_coordinates_caption(stage), coordinates),
            ("Kinematic configuration", configuration),
            ("Velocity", velocity),
            ("TCP", tcp or _NO_VALUE),
        ],
    )


def _velocity(limits: Any) -> str:
    value = getattr(limits, "tcp_velocity_limit", None)
    if value is None and isinstance(limits, dict):
        value = limits.get("tcp_velocity_limit")
    return f"{_num(float(value))} mm/s" if value is not None else _NO_VALUE


def build_routine_nodes(
    routines: list[CommandRoutine],
    poses: Optional[list[DatasetPose]] = None,
    stage: Optional[Usd.Stage] = None,
) -> list[PreviewNode]:
    """One node per command routine, a line per command beneath it.

    A motion to a dataset pose shows that pose's coordinates and configuration.
    """
    by_id = {pose.dataset_pose: pose for pose in poses or []}
    nodes: list[PreviewNode] = []
    for routine in routines:
        lines: list[PreviewNode] = []
        for wrapped in routine.commands:
            command = unwrap(wrapped)
            command_type = getattr(command, "type", "") or ""
            if not is_motion_command(command):
                lines.append(
                    _command_line(
                        command_type,
                        command_type=command_type,
                        motion_type="",
                        pose_mm=None,
                        configuration=_NO_VALUE,
                        velocity=_NO_VALUE,
                        tcp=routine.tcp or "",
                        stage=stage,
                    )
                )
                continue
            target = unwrap(getattr(command, "target", None))
            pose = by_id.get(getattr(target, "dataset_pose", ""))
            kinematic_configuration = (
                configuration_of(pose.kinematic_configuration)
                if pose is not None
                else None
            )
            path_type = unwrap(getattr(command, "path_type", None))
            settings = getattr(command, "motion_settings", None)
            lines.append(
                _command_line(
                    pose.name if pose is not None and pose.name else command_type,
                    command_type=command_type,
                    motion_type=(
                        path_type.path_definition_name
                        if path_type is not None
                        else "generated path"
                    ),
                    pose_mm=(
                        _nova_pose(pose.pose.position, pose.pose.orientation)
                        if pose is not None
                        else None
                    ),
                    configuration=(
                        configuration_text(kinematic_configuration)
                        if kinematic_configuration is not None
                        else _NO_VALUE
                    ),
                    velocity=_velocity(getattr(settings, "limits_override", None)),
                    tcp=(pose.tcp if pose is not None else routine.tcp) or "",
                    stage=stage,
                )
            )
        nodes.append(
            cascade_ticks(
                _routine_node(routine.name or routine.command_routine, routine, lines)
            )
        )
    return nodes


def build_local_routine_nodes(
    routines: list[Any], stage: Optional[Usd.Stage] = None
) -> list[PreviewNode]:
    """One node per routine of the stage, a line per pose or command beneath it.

    *routines* are the stage's ``LocalRoutine`` entries. The lines point at the prims
    the routine moves to, which is all a routine that was never published has. A
    routine the export splits shows one row per part, with the part's lines beneath.
    """
    nodes: list[PreviewNode] = []
    for routine in routines:
        config = routine.config
        lines = _local_command_lines(config, stage)
        parts = _local_part_nodes(config, lines)
        node = _routine_node(config.name, routine, parts or lines, detail="local")
        if parts:
            node.details.append(("Published as", f"{len(parts)} command routines"))
        nodes.append(cascade_ticks(node))
    return nodes


def _local_part_nodes(
    config: CommandRoutinePlannerConfig, lines: list[PreviewNode]
) -> list[PreviewNode]:
    """A row per part the export publishes *config* as; none for a routine that
    stays whole. *lines* are its command lines, one per command."""
    runs = group_poses_by_setup(config.poses, config)
    if len(runs) < 2:
        return []
    part_of_pose = {index: part for part, run in enumerate(runs) for index in run}
    part_lines: list[list[PreviewNode]] = [[] for _ in runs]
    # The start pose and what comes before the first target go with the first part,
    # and a command that is no motion with the motion before it, as in the export.
    part = 0
    motion = -1
    for command, line in zip(config.commands, lines):
        if command.type == "motion_command":
            motion += 1
            part = part_of_pose.get(motion, part)
        part_lines[part].append(line)
    return [
        _part_node(
            routine_part_name(config.name, index, len(runs)),
            run_setup(config.poses[run[0]], config),
            part_lines[index],
        )
        for index, run in enumerate(runs)
    ]


def _part_node(label: str, setup: RunSetup, lines: list[PreviewNode]) -> PreviewNode:
    """One part of a split routine. It has no checkbox: it goes with its routine."""
    tcp = setup.tcp or _NO_VALUE
    collision_setup = setup.collision_setup or _NO_VALUE
    payload = setup.payload_name or _NO_VALUE
    return PreviewNode(
        kind="part",
        label=label,
        detail=f"TCP {tcp}, collision setup {collision_setup}, payload {payload}",
        children=lines,
        details=[
            ("type", "command routine part"),
            ("TCP", tcp),
            ("Collision setup", collision_setup),
            ("Payload", payload),
            ("Command lines", [line.label for line in lines] or [_NO_VALUE]),
        ],
    )


def _local_command_lines(config: Any, stage: Optional[Usd.Stage]) -> list[PreviewNode]:
    """A line per command of the stage routine *config*."""
    lines: list[PreviewNode] = []
    for command in config.commands:
        prim_path = getattr(command, "prim_path", None)
        if prim_path is None:
            lines.append(
                _command_line(
                    command.type,
                    command_type=command.type,
                    motion_type="",
                    pose_mm=None,
                    configuration=_NO_VALUE,
                    velocity=_NO_VALUE,
                    tcp=config.tcp_name or "",
                    stage=stage,
                )
            )
            continue
        lines.append(
            _command_line(
                prim_path.rsplit("/", 1)[-1],
                command_type="motion_command",
                motion_type=command.motion_type or "",
                pose_mm=None,
                configuration=_NO_VALUE,
                velocity=_velocity(command.limits_override),
                tcp=command.tcp_name or config.tcp_name or "",
                stage=stage,
                prim_path=prim_path,
            )
        )
    return lines


# -- selection -------------------------------------------------------------------


def cascade_ticks(node: PreviewNode) -> PreviewNode:
    """Ticking or clearing a row does the same to every row beneath it."""
    for child in node.children:
        cascade_ticks(child)
    if node.check_model is None:
        return node
    descendants = [d for d in walk_nodes(node.children) if d.check_model is not None]

    def _apply(model: ui.AbstractValueModel) -> None:
        value = model.get_value_as_bool()
        for descendant in descendants:
            if descendant.check_model is not None:
                descendant.check_model.set_value(value)

    node.check_model.add_value_changed_fn(_apply)
    return node


def walk_nodes(nodes: list[PreviewNode]) -> Iterator[PreviewNode]:
    for node in nodes:
        yield node
        yield from walk_nodes(node.children)


def _identity(node: PreviewNode) -> str:
    routine = getattr(node.payload, "command_routine", None) or getattr(
        node.payload, "location", None
    )
    return node.prim_path or node.frame_id or routine or node.label


def _identified(
    nodes: list[PreviewNode], ancestry: tuple = ()
) -> Iterator[tuple[tuple, PreviewNode]]:
    """Each node with a key for what it stands for and where it sits."""
    for node in nodes:
        key = ancestry + ((node.kind, _identity(node)),)
        yield key, node
        yield from _identified(node.children, key)


def tick_choices(nodes: list[PreviewNode]) -> dict[tuple, bool]:
    """Whether each row with a checkbox is ticked."""
    return {
        key: node.check_model.get_value_as_bool()
        for key, node in _identified(nodes)
        if node.check_model is not None
    }


def restore_ticks(nodes: list[PreviewNode], choices: dict[tuple, bool]) -> None:
    """Tick and clear *nodes* as *choices* say; rows it does not know stay ticked.

    Parents come first, so a row ticked again under a cleared parent ends up ticked.
    """
    for key, node in _identified(nodes):
        model = node.check_model
        if model is None or key not in choices:
            continue
        if model.get_value_as_bool() != choices[key]:
            model.set_value(choices[key])


def included_payloads(nodes: list[PreviewNode], kind: str) -> list[Any]:
    """The payloads of the *kind* rows whose every ticked ancestor is still ticked."""
    found: list[Any] = []

    def visit(items: list[PreviewNode]) -> None:
        for node in items:
            if not node.checked:
                continue
            if node.kind == kind and node.payload is not None:
                found.append(node.payload)
            visit(node.children)

    visit(nodes)
    return found


def ticked_payloads(nodes: list[PreviewNode], kind: str) -> list[Any]:
    """The payloads of the *kind* rows whose own checkbox is ticked.

    Unlike :func:`included_payloads` a cleared frame does not hide a pose ticked again
    beneath it: in the export the frame box only ticks or clears its poses at once.
    """
    return [
        node.payload
        for node in walk_nodes(nodes)
        if node.kind == kind
        and node.payload is not None
        and node.check_model is not None
        and node.check_model.get_value_as_bool()
    ]


def tick_rows(nodes: list[PreviewNode], prim_paths: set[str]) -> None:
    """Tick every row with a checkbox that stands for one of *prim_paths*."""
    for node in walk_nodes(nodes):
        if node.check_model is not None and node.prim_path in prim_paths:
            node.check_model.set_value(True)


def count_rows(nodes: list[PreviewNode], kind: str) -> int:
    """How many *kind* rows the tree holds; the ``world`` root is not a frame, and a
    routine split into parts counts once per part, as it is published."""
    if kind == "routine":
        return sum(
            max(1, sum(1 for child in node.children if child.kind == "part"))
            for node in walk_nodes(nodes)
            if node.kind == "routine"
        )
    count = sum(1 for node in walk_nodes(nodes) if node.kind == kind)
    if kind == "frame":
        count -= sum(1 for node in nodes if node.label == _WORLD_LABEL)
    return count


def _clone_node(node: PreviewNode, children: list[PreviewNode]) -> PreviewNode:
    clone = PreviewNode(
        kind=node.kind,
        label=node.label,
        detail=node.detail,
        children=children,
        command_type=node.command_type,
        prim_path=node.prim_path,
        issue=node.issue,
        payload=node.payload,
        details=node.details,
        frame_id=node.frame_id,
    )
    clone.detail_builder = node.detail_builder
    clone.issue_heading = node.issue_heading
    # The filtered view shares the tick with the full tree, so a search never
    # changes what gets published.
    clone.check_model = node.check_model
    return clone


def filter_nodes(nodes: list[PreviewNode], query: str) -> list[PreviewNode]:
    """Keep nodes matching *query* (whole subtree) or containing a match (pruned).

    An empty query leaves the tree untouched.
    """
    if not query:
        return nodes
    result: list[PreviewNode] = []
    for node in nodes:
        if query in node.label.lower():
            result.append(node)
        else:
            kept = filter_nodes(node.children, query)
            if kept:
                result.append(_clone_node(node, kept))
    return result


# -- view ------------------------------------------------------------------------


def _icon_for(node: PreviewNode) -> str:
    if node.kind in ("frame", "routine", "part"):
        return get_icon("userFrame.svg")
    if node.kind == "command":
        return get_icon(COMMAND_ICONS.get(node.command_type, POSE_ICON))
    return get_icon(POSE_ICON)


def _prim_paths(nodes: Sequence[ui.AbstractItem]) -> list[str]:
    """The stage prims behind *nodes*, each once, in selection order."""
    paths: list[str] = []
    for node in nodes:
        path = getattr(node, "prim_path", None)
        if path and path not in paths:
            paths.append(path)
    return paths


class PreviewTreeModel(ui.AbstractItemModel):
    def __init__(self) -> None:
        super().__init__()
        self._all_roots: list[PreviewNode] = []
        self._roots: list[PreviewNode] = []
        self._search: str = ""

    @property
    def all_roots(self) -> list[PreviewNode]:
        """The unfiltered tree, so what is ticked does not depend on the search."""
        return self._all_roots

    def set_nodes(self, roots: list[PreviewNode]) -> None:
        self._all_roots = roots
        self._apply()

    def set_search(self, text: str) -> None:
        self._search = (text or "").strip().lower()
        self._apply()

    def _apply(self) -> None:
        self._roots = filter_nodes(self._all_roots, self._search)
        self._item_changed(None)

    def get_item_children(self, item=None):
        if item is None:
            return self._roots
        if isinstance(item, PreviewNode):
            return item.children
        return []

    def get_item_value_model_count(self, item: ui.AbstractItem | None = None) -> int:
        return 2

    def get_item_value_model(
        self, item: ui.AbstractItem | None = None, column_id: int = 0
    ) -> ui.SimpleStringModel:
        if isinstance(item, PreviewNode):
            return ui.SimpleStringModel(item.label if column_id == 0 else item.detail)
        return ui.SimpleStringModel("")


class PreviewTreeDelegate(ui.AbstractItemDelegate):
    """Draws a row: checkbox, expander, icon, name, and the pose on the right."""

    def build_branch(self, model, item, column_id, level, expanded):
        """Indent, checkbox and the +/- expander of the Isaac Sim stage tree."""
        if column_id != 0 or not isinstance(item, PreviewNode):
            return
        with ui.HStack(width=0, height=_ROW_HEIGHT, spacing=SPACING_SM):
            ui.Spacer(width=SPACING_SM + level * INDENT_STEP)
            with ui.VStack(width=_CHECKBOX_SIZE):
                ui.Spacer()
                if item.check_model is not None:
                    styled_checkbox(
                        item.check_model, width=_CHECKBOX_SIZE, height=_CHECKBOX_SIZE
                    )
                else:
                    ui.Spacer(height=_CHECKBOX_SIZE)
                ui.Spacer()
            with ui.VStack(width=_EXPANDER_SIZE):
                ui.Spacer()
                if item.children:
                    ui.Image(
                        get_icon(
                            "tree_collapse.svg" if expanded else "tree_expand.svg"
                        ),
                        width=_EXPANDER_SIZE,
                        height=_EXPANDER_SIZE,
                        style={"color": NOVAColor.TEXT_SECONDARY.color},
                    )
                else:
                    ui.Spacer(height=_EXPANDER_SIZE)
                ui.Spacer()

    def build_widget(self, model, item, column_id, level, expanded):
        if not isinstance(item, PreviewNode):
            return
        warning = NOVAColor.WARNING_MAIN.color

        def tooltip(node: PreviewNode = item) -> None:
            rows = list(node.details)
            if node.issue:
                rows.append((node.issue_heading, node.issue))
            build_detail_tooltip(node.label, rows)

        if column_id == 0:
            with ui.HStack(height=_ROW_HEIGHT, spacing=6, style=TOOLTIP_RESET):
                with ui.VStack(width=_ICON_SIZE):
                    ui.Spacer()
                    ui.Image(
                        _icon_for(item),
                        width=_ICON_SIZE,
                        height=_ICON_SIZE,
                        style={
                            "color": (
                                warning
                                if item.issue
                                else NOVAColor.PRIMARY_CONTRAST_TEXT.color
                            )
                        },
                    )
                    ui.Spacer()
                ui.Label(
                    item.label,
                    alignment=ui.Alignment.LEFT_CENTER,
                    elided_text=True,
                    tooltip_fn=tooltip,
                    style={
                        "color": warning
                        if item.issue
                        else NOVAColor.TEXT_PRIMARY.color,
                        "font_size": FONT_SIZE_SM,
                    },
                )
        elif column_id == 1 and item.detail_builder is not None:
            item.detail_builder()
        elif column_id == 1:
            ui.Label(
                item.detail,
                alignment=ui.Alignment.RIGHT_CENTER,
                elided_text=True,
                tooltip_fn=tooltip,
                style={
                    "color": warning if item.issue else NOVAColor.TEXT_SECONDARY.color,
                    "font_size": FONT_SIZE_SM,
                    **TOOLTIP_RESET,
                },
            )


class PosePreviewTree:
    """Owns the model/delegate and a rebuildable frame hosting the TreeView.

    Selecting a row selects the prim behind it in the stage, so a pose can be looked at
    before it is published.
    """

    def __init__(self, empty_text: str = "Nothing to show.") -> None:
        self._model = PreviewTreeModel()
        self._delegate = PreviewTreeDelegate()
        self._frame: Optional[ui.Frame] = None
        self._search = ""
        self._empty_text = empty_text

    @property
    def roots(self) -> list[PreviewNode]:
        return self._model.all_roots

    def build(self) -> ui.Frame:
        """Create the hosting frame (place it inside a layout container)."""
        self._frame = ui.Frame()
        self._frame.set_build_fn(self._build)
        return self._frame

    def _build(self) -> None:
        if not self._model.get_item_children(None):
            message = (
                f"Nothing matches '{self._search}'."
                if self._search
                else self._empty_text
            )
            with ui.VStack():
                ui.Spacer(height=12)
                # No word wrap: inside the ScrollingFrame the label has no width
                # to wrap against and would collapse to nothing.
                ui.Label(
                    message,
                    height=0,
                    alignment=ui.Alignment.CENTER,
                    style={"color": NOVAColor.TEXT_SECONDARY.color},
                )
            return
        tree = ui.TreeView(
            self._model,
            delegate=self._delegate,
            root_visible=False,
            header_visible=False,
            columns_resizable=True,
            column_widths=[ui.Fraction(1), ui.Fraction(1)],
            selection_changed_fn=self._select_on_stage,
            style=TREEVIEW_STYLE,
        )

        # Every group open, so the hierarchy is visible at a glance. Deferred by a
        # frame: setting it on a TreeView that has not been realised yet does not stick.
        async def _expand(view=tree):
            await omni.kit.app.get_app().next_update_async()
            for node in walk_nodes(self._model.get_item_children(None)):
                if node.kind == "frame":
                    view.set_expanded(node, True, False)

        run_coroutine(_expand())

    @staticmethod
    def _select_on_stage(selection: Sequence[ui.AbstractItem]) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        paths = [
            path
            for path in _prim_paths(selection)
            if stage.GetPrimAtPath(path).IsValid()
        ]
        if paths:
            omni.usd.get_context().get_selection().set_selected_prim_paths(paths, True)

    def set_nodes(self, nodes: list[PreviewNode], keep_choices: bool = False) -> None:
        """Show *nodes*; with *keep_choices* the rows the user cleared stay cleared.

        Rows are matched by what they stand for, so a tree built again from the same
        source keeps the choices made on the one it replaces.
        """
        if keep_choices:
            restore_ticks(nodes, tick_choices(self._model.all_roots))
        self._model.set_nodes(nodes)
        if self._frame is not None:
            self._frame.rebuild()

    def set_search(self, text: str) -> None:
        self._search = (text or "").strip().lower()
        self._model.set_search(text)
        if self._frame is not None:
            self._frame.rebuild()

    def clear_search(self) -> None:
        """Reset the filter without touching the (about-to-be-rebuilt) frame."""
        self._search = ""
        self._model.set_search("")

    def included(self, kind: str) -> list[Any]:
        """The payloads of the ticked *kind* rows, regardless of the search."""
        return included_payloads(self._model.all_roots, kind)

    def ticked(self, kind: str) -> list[Any]:
        """The payloads of the *kind* rows ticked themselves, regardless of the search."""
        return ticked_payloads(self._model.all_roots, kind)

    def tick(self, prim_paths: set[str]) -> None:
        """Tick the rows that stand for *prim_paths*."""
        tick_rows(self._model.all_roots, prim_paths)

    def count(self, kind: str) -> int:
        return count_rows(self._model.all_roots, kind)
