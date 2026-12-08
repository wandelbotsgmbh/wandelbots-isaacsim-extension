"""Modal dialog editing the motion into one pose: path, blending, limits, its
TCP, its collision setup, whether it is planned collision-free, and its payload.

A segment with its own TCP, collision setup or payload starts a new part of the
routine: NOVA plans a command routine with one of each, so the parts run one
after another. Spline and direction-constrained paths are not offered.
"""

from __future__ import annotations

import copy
from typing import Callable

import omni.ui as ui
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Usd

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.cells import (
    motion_type_choices,
)
from wandelbots.omni.ui.tool.command_routine_planner.segment_settings import (
    SegmentSettings,
    blending_from_dict,
    blending_to_dict,
    limits_from_dict,
    limits_to_dict,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.blending_form import (
    BlendingForm,
)
from wandelbots.omni.ui.tool.command_routine_planner.widgets.limits_override_form import (
    LimitsOverrideForm,
)
from wandelbots.omni.ui.wb_theme import (
    TOOLTIP_STYLE,
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    BUTTON_STYLE,
    COMBOBOX_STYLE,
    FIELD_STYLE,
    FORM_SIDE_MARGIN,
    SECTION_TITLE_STYLE,
    SPACING_MD,
    SPACING_SM,
    SPACING_XL,
    TOOLTIP_RESET,
    build_tooltip,
)
from wandelbots.omni.ui.widgets.form_row import form_row, message_row
from wandelbots.omni.ui.widgets.prim_picker import (
    PrimPicker,
    PrimPickerDialogProperties,
)
from wandelbots.omni.ui.utils import ConfirmOnEnter, defer_call, weak_cb
from wandelbots.omni.ui.widgets.section_divider import section_divider
from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox

_FIELD_HEIGHT = 20
_WINDOW_HEIGHT = 820
_WINDOW_WIDTH = 620
_FIELD_STYLE = {**FIELD_STYLE, **TOOLTIP_RESET}
_PRIMARY_BUTTON_STYLE = {**BUTTON_PRIMARY_STYLE, **TOOLTIP_RESET}
_SECONDARY_BUTTON_STYLE = {**BUTTON_STYLE, **TOOLTIP_RESET}


_COLLISION_FREE_TOOLTIP = (
    "Plan the motion into this pose collision-free through its collision setup. "
    "Off plans it with its motion type and no collision search."
)
_NO_SCENE_TOOLTIP = (
    "Pick a collision setup for this segment, or a Default Collision Scene in "
    "the General Settings, first."
)
_COLLISION_SETUP_TOOLTIP = (
    "The scene the motion into this pose is searched through. Another one than "
    "the routine's starts a new part of the routine."
)
_TCP_TOOLTIP = (
    "The TCP the robot moves into this pose with. Another TCP than the routine's "
    "starts a new part of the routine."
)
_PAYLOAD_TOOLTIP = (
    "What the robot carries on the motion into this pose. Another payload than "
    "the routine's starts a new part of the routine."
)
_PARTS_NOTE = (
    "A TCP, collision setup or payload other than the routine's starts a new part. "
    "NOVA plans and runs the parts one after another; the robot stops between them."
)

CreateHelperPoseFn = Callable[[str], str | None]


def _section_title(text: str) -> None:
    ui.Label(text, style=SECTION_TITLE_STYLE, height=24)


def _with_current(choices: list[str] | None, current: str | None) -> list[str]:
    """*choices*, plus the segment's own value when the instance no longer lists
    it, so opening the dialog does not drop it."""
    listed = list(choices or [])
    return listed + [current] if current and current not in listed else listed


def _unlisted(choices: list[str] | None, current: str | None) -> str | None:
    """*current* when the instance lists its choices but not this one."""
    return current if choices and current and current not in choices else None


#: Marks a value the segment holds that the instance does not list.
MISSING_SUFFIX = " (not on this instance)"


def _choice_at(choices: list[str], index: int) -> str | None:
    """The choice at combo row *index*; row 0 is the routine default."""
    return choices[index - 1] if 1 <= index <= len(choices) else None


class MotionSettingsDialog:
    """Segment settings of one pose. Apply hands back a SegmentSettings."""

    def __init__(
        self,
        title: str,
        settings: SegmentSettings,
        on_apply: Callable[[SegmentSettings], None],
        motion_group_limits: dict | None = None,
        joint_count: int = 6,
        default_tcp_name: str | None = None,
        tcp_choices: list[str] | None = None,
        default_collision_setup: str | None = None,
        collision_setup_choices: list[str] | None = None,
        default_payload_name: str | None = None,
        payload_choices: list[str] | None = None,
        stage: Usd.Stage | None = None,
        create_helper_pose_fn: CreateHelperPoseFn | None = None,
    ) -> None:
        self._settings = copy.deepcopy(settings)
        self._on_apply = on_apply
        self._motion_group_limits = motion_group_limits or {}
        self._joint_count = joint_count
        self._default_tcp_name = default_tcp_name
        self._tcp_choices = _with_current(tcp_choices, settings.tcp_name)
        self._default_collision_setup = default_collision_setup
        self._collision_setup_choices = _with_current(
            collision_setup_choices, settings.collision_setup
        )
        # Planning refuses such a segment; the dialog says why beforehand.
        self._missing_collision_setup = _unlisted(
            collision_setup_choices, settings.collision_setup
        )
        self._default_payload_name = default_payload_name
        self._payload_choices = _with_current(payload_choices, settings.payload_name)
        self._missing_payload_name = _unlisted(payload_choices, settings.payload_name)
        self._stage = stage
        self._create_helper_pose_fn = create_helper_pose_fn
        self._window: ui.Window | None = None
        self._confirm_on_enter: ConfirmOnEnter | None = None
        self._path_options_frame: ui.Frame | None = None
        # Public so tests can drive the forms' rows.
        self.blending_form: BlendingForm | None = None
        self.limits_form: LimitsOverrideForm | None = None
        # Pickers hold only weak proxies of themselves in their buttons.
        self._pickers: list[object] = []
        self._subscriptions: list = []
        self.motion_type_combo: ui.ComboBox | None = None
        self.collision_free_checkbox: ui.CheckBox | None = None
        self.tcp_combo: ui.ComboBox | None = None
        self.collision_setup_combo: ui.ComboBox | None = None
        self.payload_combo: ui.ComboBox | None = None
        self._motion_types: list[str] = []
        self._show(title)

    @property
    def collision_free(self) -> bool:
        return (
            self._settings.effective_collision_setup(self._default_collision_setup)
            is not None
        )

    @property
    def settings(self) -> SegmentSettings:
        return copy.deepcopy(self._settings)

    # -- window ----------------------------------------------------------------

    def _show(self, title: str) -> None:
        self._window = ui.Window(
            title,
            width=_WINDOW_WIDTH,
            height=_WINDOW_HEIGHT,
            flags=ui.WINDOW_FLAGS_NO_COLLAPSE
            | ui.WINDOW_FLAGS_MODAL
            | ui.WINDOW_FLAGS_NO_SCROLLBAR,
        )
        self._window.visible = True
        self._confirm_on_enter = ConfirmOnEnter(
            self._window, weak_cb(self, "apply"), weak_cb(self, "close")
        )
        with self._window.frame:
            self._build_content()

    def _rebuild(self) -> None:
        """Redraw after a change that shows or hides whole sections."""
        if self._window is None:
            return
        self._subscriptions.clear()
        self._pickers.clear()
        self.collision_free_checkbox = None
        self.tcp_combo = None
        self.collision_setup_combo = None
        self.payload_combo = None
        self.blending_form = None
        self.limits_form = None
        self._window.frame.clear()
        with self._window.frame:
            self._build_content()

    def _build_content(self) -> None:
        with ui.VStack(spacing=0, style=TOOLTIP_STYLE):
            # Transparent, so the scrolled sections and the button row below
            # them read as one surface instead of Kit's lighter frame default.
            with ui.ScrollingFrame(
                height=ui.Fraction(1),
                vertical_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                horizontal_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                style={"ScrollingFrame": {"background_color": 0x00000000}},
            ):
                with ui.VStack(spacing=SPACING_SM, height=0):
                    ui.Spacer(height=SPACING_MD)
                    self._build_path_section()
                    section_divider()
                    self._build_blending_section()
                    section_divider()
                    self._build_limits_section()
                    section_divider()
                    self._build_tcp_section()
                    section_divider()
                    self._build_collision_section()
                    section_divider()
                    self._build_payload_section()
                    message_row(_PARTS_NOTE, NOVAColor.TEXT_SECONDARY.color)
                    ui.Spacer(height=SPACING_XL)
            self._build_buttons()
            ui.Spacer(height=SPACING_MD)

    # -- path --------------------------------------------------------------------

    def _build_path_section(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            _section_title("Path")
        if self.collision_free:
            message_row(
                "Searched collision-free through its collision setup; the motion "
                "type does not apply.",
                NOVAColor.TEXT_SECONDARY.color,
            )
            return
        types, labels, index = motion_type_choices(self._settings.motion_type)
        self._motion_types = types
        with form_row(
            "Motion Type",
            tooltip="How the robot moves from the previous pose into this one.",
        ):
            self.motion_type_combo = ui.ComboBox(
                index, *labels, height=_FIELD_HEIGHT, style=COMBOBOX_STYLE
            )
            self._subscriptions.append(
                self.motion_type_combo.model.subscribe_item_changed_fn(
                    weak_cb(self, "_on_motion_type_picked")
                )
            )
        self._path_options_frame = ui.Frame(height=0)
        self._rebuild_path_options()

    def _on_motion_type_picked(
        self, model: ui.AbstractItemModel, _item: ui.AbstractItem
    ) -> None:
        self._on_motion_type_changed(model.get_item_value_model().get_value_as_int())

    def _on_motion_type_changed(self, index: int) -> None:
        if not 0 <= index < len(self._motion_types):
            return
        self._settings.motion_type = self._motion_types[index]
        self._rebuild_path_options()

    def _rebuild_path_options(self) -> None:
        if self._path_options_frame is None:
            return
        self._path_options_frame.clear()
        self._pickers.clear()
        motion_type = self._settings.motion_type
        with self._path_options_frame:
            with ui.VStack(spacing=SPACING_SM, height=0):
                if motion_type == "PathCircle":
                    self._build_via_pose_row()

    def _build_via_pose_row(self) -> None:
        options = self._settings.path_options
        with form_row(
            "Via Pose",
            tooltip=(
                "Pose prim shaping the arc. The circle passes through the previous "
                "and this pose; the via pose bends it and is not reached itself."
            ),
        ):
            with ui.HStack(height=_FIELD_HEIGHT, spacing=SPACING_SM):
                self._build_prim_picker(
                    options.via_pose_prim_path,
                    "Select Via Pose",
                    weak_cb(self, "_on_via_pose_picked"),
                )
        self._build_create_pose_button(
            "Create via pose",
            "Create a pose prim next to this pose, beside the straight line from "
            "the previous pose, and use it as the via pose.",
            "via",
        )

    def _build_prim_picker(
        self,
        prim_path: str | None,
        title: str,
        prim_picked_fn: Callable[[Usd.Prim | None], None],
    ) -> None:
        prim = self._prim(prim_path)
        picker = PrimPicker(
            stage=self._stage,
            prim_picked_fn=prim_picked_fn,
            prim=prim,
            dialog_properties=PrimPickerDialogProperties(title=title),
        )
        self._pickers.append(picker)

    def _build_create_pose_button(self, text: str, tooltip: str, kind: str) -> None:
        if self._create_helper_pose_fn is None:
            return
        with ui.HStack(height=BUTTON_HEIGHT):
            ui.Spacer()
            ui.Button(
                text,
                width=0,
                height=BUTTON_HEIGHT,
                tooltip_fn=lambda t=tooltip: build_tooltip(t),
                clicked_fn=weak_cb(self, "create_helper_pose", kind),
                style=_SECONDARY_BUTTON_STYLE,
            )
            ui.Spacer(width=FORM_SIDE_MARGIN)

    def create_helper_pose(self, kind: str) -> None:
        """Create a via pose and take it over."""
        if self._create_helper_pose_fn is None:
            return
        prim_path = self._create_helper_pose_fn(kind)
        if not prim_path:
            return
        self._settings.path_options.via_pose_prim_path = prim_path
        self._rebuild_path_options()

    def _on_via_pose_picked(self, prim: Usd.Prim | None) -> None:
        self._set_path_option("via_pose_prim_path", _prim_path(prim))

    def _set_path_option(self, name: str, value: object) -> None:
        setattr(self._settings.path_options, name, value)

    def _prim(self, prim_path: str | None) -> Usd.Prim | None:
        if not prim_path or self._stage is None:
            return None
        prim = self._stage.GetPrimAtPath(prim_path)
        return prim if prim and prim.IsValid() else None

    # -- blending / limits -------------------------------------------------------

    def _build_blending_section(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            _section_title("Blending")
        self.blending_form = BlendingForm(
            blending_from_dict(self._settings.blending),
            on_changed=weak_cb(self, "_on_blending_changed"),
            tooltip=(
                "How the robot passes this pose. (default) is not offered here: "
                "None stops, Auto keeps speed, Position rounds the corner."
            ),
        )
        self.blending_form.build()

    def _on_blending_changed(
        self, blending: wb_v2_models.MotionCommandBlending | None
    ) -> None:
        self._settings.blending = blending_to_dict(blending)

    def _build_limits_section(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            _section_title("Limits Override")
        message_row(
            "Merged with the global limits; the stricter value applies.",
            NOVAColor.TEXT_SECONDARY.color,
        )
        self.limits_form = LimitsOverrideForm(
            limits_from_dict(self._settings.limits_override),
            motion_group_limits=self._motion_group_limits,
            joint_count=self._joint_count,
            on_changed=weak_cb(self, "_on_limits_changed"),
        )
        self.limits_form.build()

    def _on_limits_changed(self, limits: wb_v2_models.LimitsOverride | None) -> None:
        self._settings.limits_override = limits_to_dict(limits)

    # -- tcp ---------------------------------------------------------------------

    def _build_tcp_section(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            _section_title("Tool")
        with form_row("TCP", tooltip=_TCP_TOOLTIP):
            self.tcp_combo = self._override_combo(
                self._default_tcp_name,
                self._tcp_choices,
                self._settings.tcp_name,
                None,
                weak_cb(self, "_on_tcp_picked"),
            )

    def _on_tcp_picked(self, tcp_name: str | None) -> None:
        self._settings.tcp_name = tcp_name

    # -- collision ---------------------------------------------------------------

    def _build_collision_section(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            _section_title("Collision")
        with form_row("Collision Setup", tooltip=_COLLISION_SETUP_TOOLTIP):
            self.collision_setup_combo = self._override_combo(
                self._default_collision_setup,
                self._collision_setup_choices,
                self._settings.collision_setup,
                self._missing_collision_setup,
                weak_cb(self, "_on_collision_setup_picked"),
            )
        has_scene = (
            self._settings.collision_setup or self._default_collision_setup
        ) is not None
        with form_row(
            "Collision Free",
            tooltip=_COLLISION_FREE_TOOLTIP if has_scene else _NO_SCENE_TOOLTIP,
        ):
            with ui.HStack(height=18):
                checkbox = styled_checkbox(width=18, height=18)
                checkbox.model.set_value(self.collision_free)
                checkbox.enabled = has_scene
                checkbox.model.add_value_changed_fn(
                    weak_cb(self, "_on_collision_free_model_changed")
                )
                self.collision_free_checkbox = checkbox
                ui.Spacer()

    def _on_collision_setup_picked(self, scene: str | None) -> None:
        self._settings.collision_setup = scene
        # Whether the segment can be searched, and so the path section, follow.
        defer_call(self._rebuild)

    # -- payload -----------------------------------------------------------------

    def _build_payload_section(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            _section_title("Payload")
        with form_row("Payload", tooltip=_PAYLOAD_TOOLTIP):
            self.payload_combo = self._override_combo(
                self._default_payload_name,
                self._payload_choices,
                self._settings.payload_name,
                self._missing_payload_name,
                weak_cb(self, "_on_payload_picked"),
            )

    def _on_payload_picked(self, payload_name: str | None) -> None:
        self._settings.payload_name = payload_name

    def _override_combo(
        self,
        default: str | None,
        choices: list[str],
        current: str | None,
        missing_choice: str | None,
        on_pick: Callable[[str | None], None],
    ) -> ui.ComboBox:
        """A combo whose first entry keeps the routine's value; the others override
        it. *missing_choice* is marked as not on the instance. *on_pick* gets None
        for the first entry."""
        labels = [
            f"Routine default ({default or 'none'})",
            *(
                choice + MISSING_SUFFIX if choice == missing_choice else choice
                for choice in choices
            ),
        ]
        index = choices.index(current) + 1 if current in choices else 0
        combo = ui.ComboBox(index, *labels, height=_FIELD_HEIGHT, style=COMBOBOX_STYLE)
        self._subscriptions.append(
            combo.model.subscribe_item_changed_fn(
                lambda model, _item: on_pick(
                    _choice_at(choices, model.get_item_value_model().get_value_as_int())
                )
            )
        )
        return combo

    def _on_collision_free_model_changed(self, model: ui.AbstractValueModel) -> None:
        self._on_collision_free_toggled(model.get_value_as_bool())

    def _on_collision_free_toggled(self, collision_free: bool) -> None:
        self._settings.collision_check = collision_free
        # The path section shows the motion type only for a segment that is not
        # searched; the checkbox that fired lives in the frame being redrawn.
        defer_call(self._rebuild)

    # -- buttons -----------------------------------------------------------------

    def _build_buttons(self) -> None:
        with ui.HStack(height=BUTTON_HEIGHT, spacing=SPACING_MD):
            ui.Spacer(width=FORM_SIDE_MARGIN)
            ui.Button(
                "Reset to defaults",
                width=0,
                height=BUTTON_HEIGHT,
                clicked_fn=weak_cb(self, "reset_to_defaults"),
                tooltip_fn=lambda: build_tooltip(
                    "Drop every override of this segment: the skill defaults apply."
                ),
                style=_SECONDARY_BUTTON_STYLE,
            )
            ui.Spacer()
            ui.Button(
                "Cancel",
                width=0,
                height=BUTTON_HEIGHT,
                clicked_fn=weak_cb(self, "close"),
                style=_SECONDARY_BUTTON_STYLE,
            )
            ui.Button(
                "Apply",
                width=0,
                height=BUTTON_HEIGHT,
                clicked_fn=weak_cb(self, "apply"),
                style=_PRIMARY_BUTTON_STYLE,
            )
            ui.Spacer(width=FORM_SIDE_MARGIN)

    def reset_to_defaults(self) -> None:
        """Keep the path, drop every override, and apply."""
        self._settings = SegmentSettings(
            motion_type=self._settings.motion_type,
            path_options=copy.deepcopy(self._settings.path_options),
        )
        self.apply()

    def apply(self) -> None:
        self._on_apply(copy.deepcopy(self._settings))
        self.close()

    def close(self) -> None:
        if self._confirm_on_enter is not None:
            self._confirm_on_enter.close()
        if self._window:
            window, self._window = self._window, None
            window.visible = False


def _prim_path(prim: Usd.Prim | None) -> str | None:
    if prim is None or not prim.IsValid():
        return None
    path: str = prim.GetPath().pathString
    return path
