"""Detail row cells for expanded TreeView items (TCP pose + Joint config)."""

from __future__ import annotations

from typing import TYPE_CHECKING, Callable

import omni.ui as ui
import omni.usd
import wandelbots_api_client.v2.models as wb_models

from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import (
    FONT_SIZE_SM,
    ICON_BTN_STYLE,
    TOOLTIP_STYLE,
    TOOLTIP_RESET,
    build_tooltip,
)
from wandelbots.omni.ui.tool.ghost_teaching.widgets.joint_config_selector import (
    JointConfigSelector,
)
from wandelbots.omni.ui.utils import copy_to_clipboard, get_icon
from wandelbots.omni.utils.kinematics import (
    padded_kinematic_configurations,
    solution_label,
)

from wandelbots.omni.ui.tool.command_routine_planner.cells.index_combo import (
    build_index_combo,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    POSE_COLUMN_GAP,
    TABLE_DISABLED_LABEL_STYLE,
    TABLE_LABEL_STYLE,
)

if TYPE_CHECKING:
    from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import (
        PoseItem,
    )

_DETAIL_ROW_HEIGHT = 28
_DETAIL_LABEL_STYLE = {
    "color": NOVAColor.TEXT_SECONDARY.color,
    "font_size": FONT_SIZE_SM,
}

# The joint-config column grows with its longest label so a branch like
# "1 Back Up NoFlip J4 +1" is not cut off, and stops growing where the name
# and type columns would become unreadable. omni.ui cannot measure text, so
# the width is estimated from the character count at the small font size.
JOINT_CONFIG_COLUMN_MIN_WIDTH = 108
JOINT_CONFIG_COLUMN_MAX_WIDTH = 260
_LABEL_CHARACTER_WIDTH = 7
_COMBO_CHROME_WIDTH = 30  # arrow plus padding of a ui.ComboBox


def joint_config_column_width(items: list[PoseItem]) -> int:
    """Pixel width that shows the longest solution label of *items* in full."""
    longest = max(
        (
            len(
                solution_label(index, item.joint_configs, item.kinematic_configurations)
            )
            for item in items
            for index in range(len(item.joint_configs))
        ),
        default=0,
    )
    width = longest * _LABEL_CHARACTER_WIDTH + _COMBO_CHROME_WIDTH
    return max(JOINT_CONFIG_COLUMN_MIN_WIDTH, min(JOINT_CONFIG_COLUMN_MAX_WIDTH, width))


def _build_copyable_row(text: str, tooltip_text: str, copy_tooltip: str) -> None:
    """*text* elided to the row, with a button that copies it in full."""
    ui.Label(
        text,
        alignment=ui.Alignment.LEFT_CENTER,
        elided_text=True,
        tooltip_fn=lambda: build_tooltip(tooltip_text),
        tooltip_offset_y=14,
        style={**_DETAIL_LABEL_STYLE, **TOOLTIP_RESET},
    )
    ui.Button(
        "",
        width=_DETAIL_ROW_HEIGHT,
        height=_DETAIL_ROW_HEIGHT,
        image_url=get_icon("copy.svg"),
        image_width=12,
        image_height=12,
        tooltip_fn=lambda: build_tooltip(copy_tooltip),
        clicked_fn=lambda: copy_to_clipboard(text),
        style={**ICON_BTN_STYLE, **TOOLTIP_RESET},
    )


def _build_disabled_label(text: str) -> None:
    ui.Label(
        text,
        alignment=ui.Alignment.LEFT_CENTER,
        style={"color": NOVAColor.TEXT_DISABLED.color, "font_size": FONT_SIZE_SM},
    )


def build_tcp_detail(pose: WSPose, tcp_label: str) -> None:
    values = pose.pose
    pose_text = (
        f"({values[0]:.1f}, {values[1]:.1f}, {values[2]:.1f}, "
        f"{values[3]:.3f}, {values[4]:.3f}, {values[5]:.3f})"
    )
    pose_tooltip = (
        f"x={values[0]:.1f} [mm], y={values[1]:.1f} [mm], z={values[2]:.1f} [mm], "
        f"rx={values[3]:.3f} [rad], ry={values[4]:.3f} [rad], rz={values[5]:.3f} [rad]"
    )
    with ui.VStack(spacing=2):
        with ui.HStack(height=_DETAIL_ROW_HEIGHT, spacing=4, style=TOOLTIP_STYLE):
            ui.Label(
                f"TCP: {tcp_label}",
                alignment=ui.Alignment.LEFT_CENTER,
                style=_DETAIL_LABEL_STYLE,
            )
        with ui.HStack(height=_DETAIL_ROW_HEIGHT, spacing=4, style=TOOLTIP_STYLE):
            _build_copyable_row(pose_text, pose_tooltip, "Copy pose to clipboard")


def build_joint_config_detail(
    joint_configs: list[list[float]],
    selected_config_index: int,
    ik_loading: bool,
) -> None:
    with ui.HStack(height=_DETAIL_ROW_HEIGHT, spacing=4, style=TOOLTIP_STYLE):
        if ik_loading:
            _build_disabled_label("Calculating IK...")
        elif not joint_configs:
            _build_disabled_label("No IK Solution")
        else:
            joint_config = joint_configs[selected_config_index]
            text = f"[{', '.join(f'{value:.2f}' for value in joint_config)}]"
            _build_copyable_row(text, text, "Copy joint config to clipboard")


def build_joint_config_selector(
    joint_configs: list[list[float]],
    selected_config_index: int,
    is_ghost_object: bool,
    ik_loading: bool,
    prim_path: str,
    on_config_changed: Callable[[int], None] | None,
    widgets_out: list,
    subs_out: list,
    row_height: int = 32,
    editable: bool = True,
    kinematic_configurations: (
        list[wb_models.KinematicConfiguration | None] | None
    ) = None,
) -> None:
    kinematic_configurations = padded_kinematic_configurations(
        kinematic_configurations, len(joint_configs)
    )
    with ui.HStack(height=row_height, spacing=0):
        ui.Spacer(width=POSE_COLUMN_GAP)
        with ui.VStack():
            ui.Spacer()
            with ui.HStack(height=0, spacing=4):
                if not editable:
                    _build_joint_config_label(
                        joint_configs,
                        kinematic_configurations,
                        selected_config_index,
                        ik_loading,
                    )
                elif is_ghost_object:
                    _build_ghost_config_selector(
                        prim_path,
                        joint_configs,
                        kinematic_configurations,
                        selected_config_index,
                        on_config_changed,
                        widgets_out,
                    )
                elif ik_loading:
                    ui.Label(
                        "...",
                        alignment=ui.Alignment.LEFT_CENTER,
                        style=TABLE_DISABLED_LABEL_STYLE,
                    )
                elif not joint_configs:
                    ui.Label(
                        "no IK",
                        alignment=ui.Alignment.LEFT_CENTER,
                        style=TABLE_LABEL_STYLE,
                    )
                else:
                    config_labels = [
                        solution_label(index, joint_configs, kinematic_configurations)
                        for index in range(len(joint_configs))
                    ]
                    build_index_combo(
                        max(0, min(selected_config_index, len(config_labels) - 1)),
                        config_labels,
                        on_config_changed,
                        widgets_out,
                        subs_out,
                    )
            ui.Spacer()


def _build_joint_config_label(
    joint_configs: list[list[float]],
    kinematic_configurations: list[wb_models.KinematicConfiguration | None],
    selected_config_index: int,
    ik_loading: bool,
) -> None:
    """Read-only joint-config display for poses whose config the planner derives."""
    if ik_loading:
        text, tooltip = "...", ""
    elif joint_configs and 0 <= selected_config_index < len(joint_configs):
        joint_config = joint_configs[selected_config_index]
        text = solution_label(
            selected_config_index, joint_configs, kinematic_configurations
        )
        tooltip = ", ".join(f"{v:.3f}" for v in joint_config)
    else:
        text, tooltip = "no IK", ""
    # No popup at all when there is nothing to show (an empty build_tooltip
    # would still render a tiny popup rectangle on hover).
    tooltip_kwargs = (
        {"tooltip_fn": lambda t=tooltip: build_tooltip(t)} if tooltip else {}
    )
    ui.Label(
        text,
        alignment=ui.Alignment.LEFT_CENTER,
        style=TABLE_LABEL_STYLE,
        **tooltip_kwargs,
    )


def _build_ghost_config_selector(
    prim_path: str,
    joint_configs: list[list[float]],
    kinematic_configurations: list[wb_models.KinematicConfiguration | None],
    selected_config_index: int,
    on_config_changed: Callable[[int], None] | None,
    widgets_out: list,
) -> None:
    stage = omni.usd.get_context().get_stage()
    if not stage:
        return
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        ui.Label(
            "Invalid",
            width=80,
            alignment=ui.Alignment.CENTER,
            style={"color": NOVAColor.TEXT_DISABLED.color, "font_size": 12},
        )
        return
    selector = JointConfigSelector(
        ghost_object_prim=prim,
        initial_joint_configs=joint_configs,
        initial_kinematic_configurations=kinematic_configurations,
        joint_config_changed_fn=on_config_changed,
        write_to_prim=False,
        selected_index=selected_config_index if joint_configs else None,
    )
    widgets_out.append(selector)
