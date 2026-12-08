"""TreeView model and delegate for trajectory pose items with motion type selection."""

from __future__ import annotations

from typing import Callable

import carb
import omni.ui as ui
import wandelbots_api_client.v2.models as wb_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import get_icon, weak_cb
from wandelbots.omni.ui.widgets.icon_button import ICON_BUTTON_SIZE, IconButton
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    PathOptions,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    EXPANDER_SLOT,
    LABEL_STYLE,
    MOTION_TYPE_WIDTH,
    POSE_COLUMN_GAP,
    POSE_ICON_SIZE,
    POSE_NAME_STYLE,
    POSE_ROW_HEIGHT,
    ROW_ICON_GAP,
)
from wandelbots.omni.ui.wb_theme import (
    FONT_SIZE_SM,
    SPACING_SM,
    TOOLTIP_STYLE,
    build_tooltip,
)
from wandelbots.omni.utils.kinematics import padded_kinematic_configurations

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    COMMAND_ICONS,
    COMMAND_LABELS,
    POSE_ICON,
)
from wandelbots.omni.ui.tool.command_routine_planner.commands import (
    command_note,
    summarize_command,
)
from wandelbots.omni.ui.tool.command_routine_planner.cells import (
    build_name_cell,
    build_motion_type_cell,
    build_edit_buttons_cell,
    build_tcp_detail,
    build_joint_config_detail,
    build_joint_config_selector,
    joint_config_column_width,
    is_joint_config_editable,
    MOTION_TYPES,
)

ROW_HEIGHT = POSE_ROW_HEIGHT
# The label and field columns of an overlay row. Stated rather than fitted so every
# command type lines up, however long its name.
# Wide enough for the longest command name ("Pause on I/O") so no label is clipped
# and every row's name ends at the same x, the way the pose names above them do.
_OVERLAY_LABEL_WIDTH = 92
#: Every second row, the first one included: #1F2124 at 20%, as the design has it.
STRIPE_COLOR = ui.color("#1F212433")
#: The selected row: primary/main at 12%, as the design has it.
SELECTED_COLOR = ui.color("#8E56FC1F")

_DETAILROW_HEIGHT = 28


class PoseDetailItem(ui.AbstractItem):
    """Child item shown when a PoseItem is expanded (TCP or joint config)."""

    def __init__(self, detail_type: str, parent: "PoseItem"):
        super().__init__()
        self.detail_type = detail_type  # "tcp" or "joint_config"
        self.parent = parent


class PoseItem(ui.AbstractItem):
    def __init__(
        self,
        prim_path: str,
        name: str,
        pose: WSPose,
        visible: bool = True,
        is_ghost_object: bool = False,
    ):
        super().__init__()
        # Which command this row is. A motion command is a taught pose; the overlay
        # types carry their settings in ``command_config`` instead of a prim.
        self.command_type: str = "motion_command"
        self.command_config: dict = {}
        self.prim_path: str = prim_path
        self.name_model = ui.SimpleStringModel(name)
        self.pose: WSPose = pose
        self.pose_model = ui.SimpleStringModel(str(pose))
        self.is_visible: bool = visible
        self.is_ghost_object: bool = is_ghost_object
        self.motion_type: str = MOTION_TYPES[0]
        self.reachable: bool | None = None
        self.planned: bool | None = None
        self.joint_configs: list[list[float]] = []
        # NOVA branch per IK solution, parallel to joint_configs (None = unknown).
        self.kinematic_configurations: list[
            wb_models.KinematicConfiguration | None
        ] = []
        self.selected_config_idx: int = 0
        self.ik_loading: bool = False
        self.tcp_name: str | None = None  # per-pose TCP override (None = use global)
        self.blending: dict | None = None  # MotionCommandBlending.to_dict()
        self.limits_override: dict | None = None  # LimitsOverride.to_dict()
        # Per-segment overrides of the skill defaults (None = use the default).
        self.collision_setup: str | None = None
        # False opts this segment out of the collision scene altogether.
        self.collision_check: bool = True
        self.payload_name: str | None = None
        self.path_options = PathOptions()
        # Seconds the planned motion into this pose takes; None until planned
        # and for the start pose.
        self.cycle_time_s: float | None = None
        # Cached child items to prevent GC by C++ TreeView
        self._detail_children: list[PoseDetailItem] = [
            PoseDetailItem("tcp", self),
            PoseDetailItem("joint_config", self),
            PoseDetailItem("overrides", self),
        ]

    @property
    def detail_children(self) -> list[PoseDetailItem]:
        """The detail rows of the pose, every kind, whether shown or not."""
        return self._detail_children

    @property
    def is_motion(self) -> bool:
        return self.command_type == "motion_command"

    @property
    def selected_joint_config(self) -> list[float] | None:
        if self.joint_configs and self.selected_config_idx < len(self.joint_configs):
            return self.joint_configs[self.selected_config_idx]
        return None

    @property
    def selected_kinematic_configuration(
        self,
    ) -> wb_models.KinematicConfiguration | None:
        if 0 <= self.selected_config_idx < len(self.kinematic_configurations):
            return self.kinematic_configurations[self.selected_config_idx]
        return None

    def set_ik_solutions(
        self,
        joint_configs: list[list[float]],
        kinematic_configurations: (
            list[wb_models.KinematicConfiguration | None] | None
        ) = None,
    ) -> None:
        self.joint_configs = list(joint_configs)
        self.kinematic_configurations = padded_kinematic_configurations(
            kinematic_configurations, len(self.joint_configs)
        )

    def clear_ik_solutions(self) -> None:
        self.joint_configs = []
        self.kinematic_configurations = []
        self.selected_config_idx = 0

    def effective_collision_setup(self, default: str | None) -> str | None:
        """Scene the motion into this pose is searched through: its own, else
        the routine's, unless the segment opts out."""
        return (self.collision_setup or default) if self.collision_check else None

    def planned_collision_free(self, default: str | None) -> bool:
        return self.effective_collision_setup(default) is not None

    def update_pose(self, pose: WSPose) -> None:
        self.pose = pose
        self.pose_model.set_value(str(pose))

    def set_name(self, name: str) -> None:
        self.name_model.set_value(name)


# Name, type, joint configuration. The TreeView builds as many columns as the
# model reports, so the width list must stay this long.
POSE_TREE_COLUMN_COUNT = 3


def pose_tree_column_widths(items: list[PoseItem]) -> list:
    """Name and type share what the joint-config column, fitted to its longest label,
    leaves, so widening the panel shows more of a command's value and note."""
    return [
        ui.Fraction(1),
        ui.Fraction(1),
        ui.Pixel(POSE_COLUMN_GAP + joint_config_column_width(items)),
    ]


def pose_tree_min_column_widths(items: list[PoseItem]) -> list:
    """The type column never gets narrower than a pose's motion type combo."""
    return [
        ui.Pixel(0),
        ui.Pixel(POSE_COLUMN_GAP + MOTION_TYPE_WIDTH),
        ui.Pixel(POSE_COLUMN_GAP + joint_config_column_width(items)),
    ]


class PoseModel(ui.AbstractItemModel):
    def __init__(self) -> None:
        super().__init__()
        self._items: list[PoseItem] = []
        # The skill's collision scene; decides per pose whether it is planned
        # collision-free (see PoseItem.effective_collision_setup).
        self.default_collision_setup: str | None = None
        # Drag-and-drop reordering is only offered while the list is in edit
        # mode; the delegate's ``edit_mode`` flag is mirrored here so the model's
        # drop hooks can gate accordingly.
        self.edit_mode: bool = False
        # Invoked with the moved item after a drag reorder so the owner can
        # invalidate the plan / refresh the tree, mirroring move_up/move_down.
        self.on_reordered: Callable[[PoseItem], None] | None = None
        # Set by the widget: it owns the stage lookup a dropped prim needs.
        self.on_external_drop: Callable[[str, int], None] | None = None

    def get_item_children(self, item=None):
        if item is None:
            return self._items
        if isinstance(item, PoseItem):
            # The joint-configuration row is shown for every pose and motion type,
            # the overrides row only when the pose overrides something.
            collision_free = item.planned_collision_free(self.default_collision_setup)
            return [
                child
                for child in item.detail_children
                if child.detail_type != "overrides"
                or override_parts(item, collision_free)
            ]
        return []

    def get_item_value_model_count(self, item: ui.AbstractItem | None = None) -> int:
        return POSE_TREE_COLUMN_COUNT

    def get_item_value_model(
        self, item: PoseItem | PoseDetailItem | None = None, column_id: int = 0
    ) -> ui.AbstractValueModel:
        if item is None:
            return ui.SimpleStringModel("")
        if isinstance(item, PoseDetailItem):
            return ui.SimpleStringModel("")
        if column_id == 0:
            return item.name_model
        if column_id == 1:
            return item.pose_model
        return ui.SimpleStringModel("")

    def add_pose(
        self,
        prim_path: str,
        name: str,
        pose: WSPose,
        is_ghost_object: bool = False,
        tcp_name: str | None = None,
        index: int | None = None,
    ) -> PoseItem:
        """Add a pose row at the end, or before the row at *index*."""
        item = PoseItem(
            prim_path=prim_path, name=name, pose=pose, is_ghost_object=is_ghost_object
        )
        item.tcp_name = tcp_name
        if index is None or not 0 <= index <= len(self._items):
            self._items.append(item)
        else:
            self._items.insert(index, item)
        self._item_changed(None)
        return item

    def add_command(
        self, command_type: str, config: dict | None = None, index: int | None = None
    ) -> PoseItem:
        """Insert an overlay command - an I/O write, a wait, a marker.

        It is a row like any other because the order of the list *is* the order of
        execution; an overlay sitting between two moves happens between them.
        """
        item = PoseItem(
            prim_path="",
            name=COMMAND_LABELS.get(command_type, command_type),
            pose=WSPose(pose=[0.0] * 6),
        )
        item.command_type = command_type
        item.command_config = dict(config or {})
        if index is None or not 0 <= index <= len(self._items):
            self._items.append(item)
        else:
            self._items.insert(index, item)
        self._item_changed(None)
        return item

    def move_item(self, item: PoseItem, index: int) -> None:
        """Move a row, which changes when its command runs."""
        if item not in self._items:
            return
        self._items.remove(item)
        self._items.insert(max(0, min(index, len(self._items))), item)
        self._item_changed(None)

    def remove_item(self, item: PoseItem) -> None:
        if item in self._items:
            self._items.remove(item)
            self._item_changed(None)

    def remove_pose(self, prim_path: str) -> None:
        self._items = [i for i in self._items if i.prim_path != prim_path]
        self._item_changed(None)

    def get_item_by_path(self, prim_path: str) -> PoseItem | None:
        for item in self._items:
            if item.prim_path == prim_path:
                return item
        return None

    def get_items_by_path(self, prim_path: str) -> list["PoseItem"]:
        return [item for item in self._items if item.prim_path == prim_path]

    def get_item_index(self, item: PoseItem) -> int:
        try:
            return self._items.index(item)
        except ValueError:
            return -1

    def move_up(self, item: PoseItem) -> None:
        idx = self.get_item_index(item)
        if idx <= 0:
            return
        self._items[idx - 1], self._items[idx] = self._items[idx], self._items[idx - 1]
        self._item_changed(None)

    def move_down(self, item: PoseItem) -> None:
        idx = self.get_item_index(item)
        if idx < 0 or idx >= len(self._items) - 1:
            return
        self._items[idx], self._items[idx + 1] = self._items[idx + 1], self._items[idx]
        self._item_changed(None)

    # -- Drag-and-drop reordering -----------------------------------------
    # omni.ui drives TreeView reordering through these three hooks when the view
    # is created with ``drop_between_items=True``. Only top-level PoseItems are
    # reorderable, only while editing, and only for "between item" drops (root
    # target, drop_location >= 0) so a pose can't be dropped into another pose.

    def get_drag_mime_data(self, item):
        if self.edit_mode and isinstance(item, PoseItem):
            return str(self.get_item_index(item))
        return ""

    def drop_accepted(
        self,
        target_item: ui.AbstractItem | None,
        source: ui.AbstractItem | str,
        drop_location: int = -1,
    ) -> bool:
        if target_item is not None or drop_location < 0:
            return False
        # A prim dragged in from the stage arrives as its path. Adding a waypoint is an
        # ordinary action, so it does not wait for edit mode the way reordering does.
        if isinstance(source, str):
            return bool(source.startswith("/")) and self.on_external_drop is not None
        return self.edit_mode and isinstance(source, PoseItem)

    def drop(
        self,
        target_item: ui.AbstractItem | None,
        source: ui.AbstractItem | str,
        drop_location: int = -1,
    ) -> None:
        if not self.drop_accepted(target_item, source, drop_location):
            return
        if isinstance(source, str):
            on_external_drop = self.on_external_drop
            if on_external_drop is None:
                return
            # Dropped where the user pointed: the list order is the execution order.
            for prim_path in [p for p in source.split("\n") if p.startswith("/")]:
                on_external_drop(prim_path, drop_location)
                drop_location += 1
            return
        src = self.get_item_index(source)
        if src < 0:
            return
        # drop_location is the gap index among root children; once the source is
        # removed, every gap after it shifts down by one.
        dst = drop_location - 1 if src < drop_location else drop_location
        if dst == src:
            return
        item = self._items.pop(src)
        self._items.insert(dst, item)
        self._item_changed(None)
        if self.on_reordered:
            self.on_reordered(item)

    def clear(self) -> None:
        self._items = []
        self._item_changed(None)

    @property
    def items(self) -> list[PoseItem]:
        return self._items

    @property
    def motions(self) -> list[PoseItem]:
        """The rows that are waypoints.

        An overlay command is a step in the program, not a place in space: it has no
        pose, no IK and no prim. Everything that reasons about the trajectory counts
        these, not the rows.
        """
        return [item for item in self._items if item.is_motion]

    def motion_index(self, item: PoseItem) -> int:
        """Where a row sits among the waypoints, which is what a trajectory counts.

        A planned trajectory numbers its locations by motion command, so a row index
        cannot address it once commands sit between the waypoints.
        """
        motions = self.motions
        return motions.index(item) if item in motions else -1

    def motion_row_index(self, motion_index: int) -> int:
        """The row a waypoint occupies, for anything that paints or selects rows."""
        motions = self.motions
        if not 0 <= motion_index < len(motions):
            return -1
        return self._items.index(motions[motion_index])

    def notify_item_changed(
        self, item: PoseItem | PoseDetailItem | None = None
    ) -> None:
        """Notify the TreeView that an item has changed.

        This is the public API that external code should call instead
        of the inherited ``_item_changed`` private method.
        """
        self._item_changed(item)

    def get_ordered_paths(self) -> list[str]:
        return [item.prim_path for item in self._items]


class PoseDelegate(ui.AbstractItemDelegate):
    def __init__(
        self,
        visibility_fn: Callable[[PoseItem], None],
        remove_fn: Callable[[PoseItem], None],
        copy_fn: Callable[[PoseItem], None],
        move_up_fn: Callable[[PoseItem], None],
        move_down_fn: Callable[[PoseItem], None],
        motion_type_changed_fn: Callable[[PoseItem, str], None] | None = None,
        joint_config_changed_fn: Callable[[PoseItem, int], None] | None = None,
        refresh_ik_fn: Callable[[PoseItem], None] | None = None,
        get_selected_tcp: Callable[[], str | None] | None = None,
        command_changed_fn: Callable[[PoseItem], None] | None = None,
        command_settings_fn: Callable[[PoseItem], None] | None = None,
    ) -> None:
        super().__init__()
        self._visibility_fn = visibility_fn
        self._remove_fn = remove_fn
        self._copy_fn = copy_fn
        self._move_up_fn = move_up_fn
        self._move_down_fn = move_down_fn
        self._motion_type_changed_fn = motion_type_changed_fn
        self._joint_config_changed_fn = joint_config_changed_fn
        self._refresh_ik_fn = refresh_ik_fn
        self._get_selected_tcp = get_selected_tcp
        self._command_changed_fn = command_changed_fn
        self._command_settings_fn = command_settings_fn
        # What the cell being built keeps alive; see _hold_for_cell().
        self._widgets: list = []
        self._subs: list = []
        self._cells: dict[tuple[int, int], tuple[list, list]] = {}
        self._building: bool = False
        self.default_collision_setup: str | None = None
        self.edit_mode: bool = False
        #: The row the user selected; drawn here rather than by the TreeView, so
        #: the stripe of a dark row does not lie on top of it.
        self.selected_item: PoseItem | None = None

    def _make_triangle(self, collapsed: bool) -> ui.Triangle:
        if collapsed:
            alignment = ui.Alignment.RIGHT_CENTER
            width, height = 5, 7
        else:
            alignment = ui.Alignment.CENTER_BOTTOM
            width, height = 7, 5
        return ui.Triangle(
            style={
                "background_color": NOVAColor.COLLAPSIBLE_SECTION_HEADER_ICON.color,
                "color": NOVAColor.COLLAPSIBLE_SECTION_HEADER_ICON.color,
            },
            width=width,
            height=height,
            alignment=alignment,
        )

    def build_branch(self, model, item, column_id, level, expanded):
        if column_id != 0:
            return
        if isinstance(item, PoseItem):
            with ui.ZStack(width=EXPANDER_SLOT, height=ROW_HEIGHT):
                # The expander slot is part of the row, so its stripe runs through.
                self._build_row_background(model, item)
                if not item.is_motion:
                    # An overlay has no TCP, joint config or overrides to unfold.
                    ui.Spacer(width=EXPANDER_SLOT)
                    return
                with ui.VStack(width=EXPANDER_SLOT, height=ROW_HEIGHT):
                    ui.Spacer()
                    with ui.HStack(height=0):
                        ui.Spacer()
                        self._make_triangle(not expanded)
                        ui.Spacer()
                    ui.Spacer()
        elif isinstance(item, PoseDetailItem):
            ui.Spacer(width=EXPANDER_SLOT)

    def _build_row_background(self, model: PoseModel, item: PoseItem) -> None:
        """The row's tint: the selected row, one that cannot be reached, or every
        second row a faint stripe, so a long list stays easy to follow.

        Drawn per cell, as the TreeView offers no row background of its own.
        """
        row = model.get_item_index(item)
        if item is self.selected_item:
            ui.Rectangle(style={"background_color": SELECTED_COLOR})
            return
        if item.is_motion and (item.reachable is False or item.planned is False):
            ui.Rectangle(style={"background_color": ui.color("#EF535030")})
            return
        if row % 2 == 0:
            ui.Rectangle(style={"background_color": STRIPE_COLOR})

    def _build_overlay_widget(
        self, model: PoseModel | None, item: PoseItem, column_id: int
    ) -> None:
        """Render an overlay row across the same grid the pose rows use.

        Column 0 says what the step is, column 1 carries its one editable value --
        the column a pose row uses for its motion type. Sharing the grid is what
        keeps the two kinds of row readable together, and it is the only way the
        field gets a usable width: squeezed in behind the label it was clipped to
        eight characters.

        The remaining settings (comparator, timeout, I/O origin) live in the
        command's own editor; all of them in the row would drown the waypoints.
        """
        if column_id == 0:
            # Laid out like the name cell of a pose row (cells/name_cell.py): gap,
            # icon, gap, name. So the icons and names of both kinds of row line up.
            with ui.HStack(height=ROW_HEIGHT, spacing=0, style=TOOLTIP_STYLE):
                ui.Spacer(width=ROW_ICON_GAP)
                with ui.VStack(width=POSE_ICON_SIZE):
                    ui.Spacer()
                    ui.Image(
                        get_icon(COMMAND_ICONS.get(item.command_type, POSE_ICON)),
                        width=POSE_ICON_SIZE,
                        height=POSE_ICON_SIZE,
                        style={"color": NOVAColor.ACTION_ACTIVE.color},
                    )
                    ui.Spacer()
                ui.Spacer(width=ROW_ICON_GAP)
                # In the colour of the pose names: the icon tells a command apart.
                ui.Label(
                    COMMAND_LABELS.get(item.command_type, item.command_type),
                    width=_OVERLAY_LABEL_WIDTH,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=POSE_NAME_STYLE,
                )
                ui.Spacer()
            return

        if column_id == 2:
            self._build_overlay_edit_buttons(model, item)
            return

        if column_id != 1:
            return

        with ui.HStack(height=ROW_HEIGHT, spacing=0, style=TOOLTIP_STYLE):
            # Starts where the motion type of a pose row starts.
            ui.Spacer(width=POSE_COLUMN_GAP)
            with ui.HStack(height=ROW_HEIGHT, spacing=SPACING_SM):
                # A clipping Frame, not a plain Label: omni.ui hands a Label the width of
                # its full text and no Fraction takes it back, so a button beside one was
                # pushed out of the column. The Frame reports no content width, so the
                # button keeps its place and the summary is cut at the column edge.
                summary = summarize_command(item.command_type, item.command_config)
                note = command_note(item.command_type, item.command_config)
                quoted_note = f'"{note}"' if note else ""
                tooltip = f"{summary}\n{quoted_note}" if note else summary
                with ui.Frame(horizontal_clipping=True):
                    # Not elided: omni.ui only elides in the middle, which ate the I/O
                    # name and left "digi...rue". Cutting at the edge keeps the
                    # identifying part; the tooltip has the rest.
                    with ui.HStack(
                        height=ROW_HEIGHT,
                        spacing=SPACING_SM,
                        tooltip_fn=lambda text=tooltip: build_tooltip(text),
                    ):
                        ui.Label(
                            summary,
                            width=0,
                            alignment=ui.Alignment.LEFT_CENTER,
                            style=LABEL_STYLE,
                        )
                        if note:
                            ui.Spacer(width=SPACING_SM)
                            ui.Label(
                                quoted_note,
                                width=0,
                                alignment=ui.Alignment.LEFT_CENTER,
                                style={
                                    **LABEL_STYLE,
                                    "color": NOVAColor.TEXT_SECONDARY.color,
                                },
                            )
                        ui.Spacer()
                if self._command_settings_fn:
                    with ui.VStack(width=ICON_BUTTON_SIZE):
                        ui.Spacer()
                        IconButton(
                            "edit.svg",
                            tooltip="Edit command parameters",
                            clicked_fn=weak_cb(self, "_command_settings_fn", item),
                        )
                        ui.Spacer()
                ui.Spacer(width=SPACING_SM)

    def _build_overlay_edit_buttons(
        self, model: PoseModel | None, item: PoseItem
    ) -> None:
        """Reorder and remove work on a command exactly as they do on a waypoint.

        Without this the edit column stayed empty on command rows, so a command
        could be added but never moved or taken out again.
        """
        if not self.edit_mode:
            return
        with ui.HStack(height=ROW_HEIGHT):
            self._build_edit_buttons(model, item, show_visibility=False)
            ui.Spacer(width=4)

    def _build_edit_buttons(
        self, model: PoseModel | None, item: PoseItem, *, show_visibility: bool
    ) -> None:
        on_toggle_visibility = (
            weak_cb(self, "_visibility_fn", item) if show_visibility else lambda: None
        )
        build_edit_buttons_cell(
            item_index=model.get_item_index(item) if model is not None else -1,
            item_count=len(model.get_item_children(None)) if model is not None else 0,
            is_visible=item.is_visible,
            on_move_up=weak_cb(self, "_move_up_fn", item),
            on_move_down=weak_cb(self, "_move_down_fn", item),
            on_toggle_visibility=on_toggle_visibility,
            on_remove=weak_cb(self, "_remove_fn", item),
            widgets_out=self._widgets,
            show_visibility=show_visibility,
        )

    def release_cells(self) -> None:
        """Drop what every built cell keeps alive, before the rows are built anew."""
        self._cells.clear()

    def _hold_for_cell(self, item: object, column_id: int) -> None:
        """Collect what this cell keeps alive in lists of its own. The TreeView builds
        a cell again on every change of its row, and that drops what the cell held
        before instead of adding to it."""
        self._widgets, self._subs = [], []
        self._cells[(id(item), column_id)] = (self._widgets, self._subs)

    def build_widget(self, model, item, column_id, level, expanded):
        if item is None:
            return
        self._hold_for_cell(item, column_id)

        if isinstance(item, PoseDetailItem):
            self._build_detail_widget(model, item, column_id)
            return

        if isinstance(item, PoseItem) and not item.is_motion:
            with ui.ZStack(height=ROW_HEIGHT):
                self._build_row_background(model, item)
                self._build_overlay_widget(model, item, column_id)
            return

        # The cells fire their change callbacks while they are built; those are
        # no user edits.
        self._building = True
        try:
            self._build_pose_widget(model, item, column_id)
        finally:
            self._building = False

    def _build_pose_widget(
        self, model: PoseModel, item: PoseItem, column_id: int
    ) -> None:
        # Two different numbers: the row, for painting and reordering, and the place
        # among the waypoints, for anything that means "this is the start pose".
        motion_index = model.motion_index(item)
        collision_free = item.planned_collision_free(self.default_collision_setup)
        with ui.ZStack(height=ROW_HEIGHT, style=TOOLTIP_STYLE):
            # No border: the tint is drawn per cell, so a border would box each
            # column individually instead of the whole row.
            self._build_row_background(model, item)
            with ui.HStack(height=ROW_HEIGHT):
                if column_id == 0:
                    build_name_cell(
                        name=item.name_model.get_value_as_string(),
                        is_ghost_object=item.is_ghost_object,
                        cycle_time_s=item.cycle_time_s,
                        reachable=item.reachable,
                    )
                elif column_id == 1:
                    build_motion_type_cell(
                        motion_type=item.motion_type,
                        item_index=motion_index,
                        collision_free=collision_free,
                        on_changed=weak_cb(self, "_on_motion_type_changed", item),
                        widgets_out=self._widgets,
                        subs_out=self._subs,
                    )
                elif column_id == 2 and self.edit_mode:
                    self._build_edit_buttons(model, item, show_visibility=True)
                elif column_id == 2:
                    self._build_joint_config_column(item, motion_index, collision_free)

    def _build_joint_config_column(
        self, item: PoseItem, motion_index: int, collision_free: bool
    ) -> None:
        # The joint-config selector is shown for every pose and motion type (see
        # PoseModel.get_item_children).
        build_joint_config_selector(
            joint_configs=item.joint_configs,
            kinematic_configurations=item.kinematic_configurations,
            selected_config_index=item.selected_config_idx,
            is_ghost_object=item.is_ghost_object,
            ik_loading=item.ik_loading,
            prim_path=item.prim_path,
            on_config_changed=weak_cb(self, "_on_joint_config_changed", item),
            widgets_out=self._widgets,
            subs_out=self._subs,
            row_height=ROW_HEIGHT,
            editable=is_joint_config_editable(
                motion_index, item.motion_type, collision_free
            ),
        )

    def _build_detail_widget(
        self, model: ui.AbstractItemModel, item: PoseDetailItem, column_id: int
    ) -> None:
        parent = item.parent
        if column_id == 0:
            if item.detail_type == "tcp":
                tcp_label = (
                    parent.tcp_name
                    or (self._get_selected_tcp() if self._get_selected_tcp else None)
                    or "-"
                )
                build_tcp_detail(parent.pose, tcp_label=tcp_label)
            elif item.detail_type == "overrides":
                _build_overrides_detail(
                    parent, parent.planned_collision_free(self.default_collision_setup)
                )
            else:
                build_joint_config_detail(
                    joint_configs=parent.joint_configs,
                    selected_config_index=parent.selected_config_idx,
                    ik_loading=parent.ik_loading,
                )
        else:
            ui.Spacer(height=_DETAILROW_HEIGHT)

    def _on_motion_type_changed(self, item: PoseItem, type_index: int) -> None:
        if self._building:
            return
        if 0 <= type_index < len(MOTION_TYPES):
            new_type = MOTION_TYPES[type_index]
            if item.motion_type == new_type:
                return
            item.motion_type = new_type
            carb.log_info(
                f"Motion type changed: {item.name_model.get_value_as_string()} -> {new_type}"
            )
            if self._motion_type_changed_fn:
                self._motion_type_changed_fn(item, item.motion_type)

    def _on_joint_config_changed(self, item: PoseItem, config_index: int) -> None:
        if self._building:
            return
        if not 0 <= config_index < len(item.joint_configs):
            return
        if item.selected_config_idx == config_index:
            return
        item.selected_config_idx = config_index
        if self._joint_config_changed_fn:
            self._joint_config_changed_fn(item, config_index)

    def build_header(self, column_id):
        headers = ["Name", "Type", ""]
        with ui.HStack():
            ui.Spacer(width=4)
            ui.Label(
                headers[column_id] if column_id < len(headers) else "",
                alignment=ui.Alignment.LEFT_CENTER,
                style={
                    "color": NOVAColor.TEXT_SECONDARY.color,
                    "font_size": FONT_SIZE_SM,
                },
            )
            ui.Spacer(width=4)


def override_parts(item: PoseItem, collision_free: bool) -> list[str]:
    """Short labels of the segment settings this pose sets itself.

    Blending and limits are left out in collision-free mode, where the planner
    ignores them, so the row does not claim an effect it does not have.
    """
    parts: list[str] = []
    if not collision_free and item.blending:
        parts.append("custom blending")
    if not collision_free and item.limits_override:
        parts.append("limits applied")
    if not item.collision_check:
        parts.append("no collision check")
    options = item.path_options
    if options.via_pose_prim_path:
        parts.append(f"via: {options.via_pose_prim_path.rsplit('/', 1)[-1]}")
    if options.control_pose_prim_paths:
        parts.append(f"control poses: {len(options.control_pose_prim_paths)}")
    if options.direction_constraint is not None:
        parts.append("constrained direction")
    return parts


def _build_overrides_detail(item: PoseItem, collision_free: bool) -> None:
    """Show override indicators in expanded pose detail."""
    parts = override_parts(item, collision_free)
    if not parts:
        return
    text = ", ".join(parts)
    with ui.HStack(height=_DETAILROW_HEIGHT, spacing=4):
        ui.Label(
            text,
            alignment=ui.Alignment.LEFT_CENTER,
            style={
                "color": NOVAColor.PRIMARY_CONTRAST_TEXT.color,
                "font_size": FONT_SIZE_SM,
            },
        )
