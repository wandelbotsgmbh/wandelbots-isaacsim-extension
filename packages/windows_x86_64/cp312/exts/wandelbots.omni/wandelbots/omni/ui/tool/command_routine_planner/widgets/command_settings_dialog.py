"""Modal dialog for editing every parameter of an overlay command.

A command row shows only a summary, because the row sits between waypoints and has
to stay readable next to them. The full parameter set lives here: the comparator of
a wait, its timeout, the origin of an I/O signal -- fields that have no room in a
list but that the format needs.
"""

from __future__ import annotations

import contextlib
import copy
from dataclasses import dataclass
from typing import Any, Callable, Iterator

import omni.ui as ui
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import ConfirmOnEnter, get_icon, weak_cb
from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox
from wandelbots.omni.io import IOEntry, IOValueType
from wandelbots.omni.ui.tool.command_routine_planner.commands import (
    match_ios,
    resolve_io,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    COMMAND_LABELS,
)
from wandelbots.omni.ui.wb_theme import (
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    BUTTON_STYLE,
    COMBOBOX_STYLE,
    CORNER_RADIUS,
    FIELD_STYLE,
    FONT_SIZE_SM,
    FORM_LABEL_WIDTH,
    FORM_SIDE_MARGIN,
    LINE_STYLE,
    SPACING_LG,
    SPACING_MD,
    TOOLTIP_RESET,
    build_tooltip,
)

# Every row is two columns -- label, control -- so a text field, a combo box, the
# signal picker and the buttons all begin and end on the same two lines. A unit
# belongs in the label, "Timeout [ms]", not in a column of its own.
_ROW_HEIGHT = 26
_FIELD_HEIGHT = 22
#: Room for the picker's two columns next to the label column.
_DIALOG_WIDTH = 500

#: Title bar, margins, the divider above the note, and the button row.
_CHROME_HEIGHT = 118

#: How many signals the picker shows at once. More than this and the dialog is a list
#: with a form attached rather than a form.
_IO_LIST_HEIGHT = 108
#: What the picker shrinks to once a signal is settled: one line of confirmation.
_IO_SETTLED_HEIGHT = 26

#: How many matches are drawn. A controller reports thousands of signals -- a real
#: Yaskawa answers with 8192 -- and one row per match froze the dialog. The cap is
#: what makes the search the way in rather than scrolling.
_IO_MATCH_LIMIT = 40

#: Width of the identifier column in the picker. Fixed, so the names line up in a
#: second column instead of starting wherever the address happened to end.
_IO_ID_WIDTH = 120

#: The type picker and the editor below it, rebuilt together.
_VALUE_SECTION_HEIGHT = _ROW_HEIGHT * 2 + SPACING_MD

#: What the picker says when it has no signals to show.
_IO_STATE_MESSAGES = {
    "idle": "",
    "loading": "Loading signals ...",
    "empty": "No signals reported - type the name",
}

#: The API's own origins, so a value the dialog stores is always one the routine
#: accepts.
_IO_ORIGINS = [
    wb_v2_models.IOOrigin.CONTROLLER.value,
    wb_v2_models.IOOrigin.BUS_IO.value,
]
_IO_ORIGIN_LABELS = ["Controller", "Bus I/O"]
_ORIGIN_LABELS = dict(zip(_IO_ORIGINS, _IO_ORIGIN_LABELS))

_COMPARATORS = [
    "COMPARATOR_EQUALS",
    "COMPARATOR_NOT_EQUALS",
    "COMPARATOR_GREATER",
    "COMPARATOR_GREATER_EQUAL",
    "COMPARATOR_LESS",
    "COMPARATOR_LESS_EQUAL",
]
_COMPARATOR_LABELS = [
    "equals",
    "not equals",
    "greater than",
    "greater or equal",
    "less than",
    "less or equal",
]

#: The value of an I/O is a oneOf in the API. The type is picked explicitly rather
#: than guessed from the text: "1" is a valid integer and a valid boolean, and the
#: controller treats them differently.
_VALUE_TYPES = [IOValueType.BOOL, IOValueType.INTEGER, IOValueType.FLOAT]
_VALUE_TYPE_LABELS = ["Boolean", "Integer", "Float"]

#: Per value type: the widget, how to read it back, and how to carry a value across
#: a type change.
_VALUE_EDITORS: dict[
    IOValueType, tuple[Callable[[], Any], Callable[[Any], Any], Callable[[Any], Any]]
] = {
    IOValueType.BOOL: (
        lambda: styled_checkbox(width=_FIELD_HEIGHT),
        lambda model: model.get_value_as_bool(),
        bool,
    ),
    IOValueType.INTEGER: (
        lambda: ui.IntField(height=_FIELD_HEIGHT, style=FIELD_STYLE),
        lambda model: model.get_value_as_int(),
        lambda raw: int(raw) if isinstance(raw, (int, float)) else 0,
    ),
    IOValueType.FLOAT: (
        lambda: ui.FloatField(height=_FIELD_HEIGHT, style=FIELD_STYLE),
        lambda model: model.get_value_as_float(),
        lambda raw: float(raw) if isinstance(raw, (int, float)) else 0.0,
    ),
}

#: Which fields each command owns, in the order they are shown. Adding a command type
#: to the planner means adding a line here, not a new dialog.
_FIELDS: dict[str, tuple[str, ...]] = {
    # Origin first: it decides where the signals are read from.
    "set_io": ("io_origin", "io", "value"),
    "wait_for_io": ("io_origin", "io", "value", "comparator", "timeout_ms"),
    "pause_on_io": ("io_origin", "io", "value", "comparator"),
    "wait_for_time": ("duration_ms",),
    "marker": ("name",),
}

#: Rows a field occupies, where it is not one.
_FIELD_ROWS = {"value": 2}


@dataclass
class IOCatalog:
    """Where the dialog gets the signals it offers.

    The loaders answer through a callback: the dialog is modal and has to open on the
    first frame, then fill in when the cell replies.
    """

    load_controllers: Callable[[Callable[[list[str]], None]], None]
    #: (origin, controller or None for a fieldbus, callback)
    load_ios: Callable[[str, "str | None", Callable[[list], None]], None]
    default_controller: str | None = None


def _value_type_of(value: object) -> IOValueType:
    if isinstance(value, bool):
        return IOValueType.BOOL
    if isinstance(value, int):
        return IOValueType.INTEGER
    return IOValueType.FLOAT


class CommandSettingsDialog:
    """Edit one overlay command. Changes are applied on Apply, not while typing."""

    def __init__(
        self,
        command_type: str,
        config: dict,
        on_apply: Callable[[dict], None],
        io_catalog: IOCatalog | None = None,
        title: str | None = None,
    ) -> None:
        self._command_type = command_type
        # A copy, so Cancel really cancels: the row keeps its values until Apply.
        self._config = copy.deepcopy(config)
        self._on_apply = on_apply
        self._io_catalog = io_catalog
        self._title = title
        self._window: ui.Window | None = None
        self._confirm_on_enter: ConfirmOnEnter | None = None
        self._value_type = _value_type_of(self._config.get("value", False))
        self._value_frame: ui.Frame | None = None
        self._timeout_field: ui.IntField | None = None
        self._io_field: ui.StringField | None = None
        self._io_list_frame: ui.Frame | None = None
        self._height_settled = 0
        self._controller_frame: ui.Frame | None = None
        self._controllers: list[str] = []
        self._controller: str | None = None
        self._ios: list = []
        self._io_state = "idle"
        self._show()
        if self._offers_io_picker():
            self._reload_catalog()

    @property
    def window(self) -> ui.Window | None:
        return self._window

    # -- Layout ---------------------------------------------------------------

    def _show(self) -> None:
        label = COMMAND_LABELS.get(self._command_type, self._command_type)
        fields = _FIELDS.get(self._command_type, ())
        rows = sum(_FIELD_ROWS.get(field, 1) for field in fields) + 1
        height = _CHROME_HEIGHT + rows * (_ROW_HEIGHT + SPACING_MD)
        if self._offers_io_picker():
            height += _ROW_HEIGHT + SPACING_MD
            self._height_settled = height + _IO_SETTLED_HEIGHT + SPACING_MD
            height += _IO_LIST_HEIGHT + SPACING_MD
        self._window = ui.Window(
            self._title or f"Command Settings - {label}",
            width=_DIALOG_WIDTH,
            height=height,
            flags=ui.WINDOW_FLAGS_NO_COLLAPSE
            | ui.WINDOW_FLAGS_MODAL
            | ui.WINDOW_FLAGS_NO_SCROLLBAR,
        )
        self._window.visible = True
        self._confirm_on_enter = ConfirmOnEnter(
            self._window, weak_cb(self, "_on_apply_clicked"), weak_cb(self, "_close")
        )
        with self._window.frame:
            with ui.VStack(spacing=0):
                ui.Spacer(height=FORM_SIDE_MARGIN)
                with ui.HStack():
                    ui.Spacer(width=FORM_SIDE_MARGIN)
                    with ui.VStack(spacing=SPACING_MD, height=0):
                        for field in fields:
                            self._build_field(field)
                        ui.Spacer(height=0)
                        ui.Line(height=1, style=LINE_STYLE)
                        ui.Spacer(height=0)
                        self._build_intent()
                    ui.Spacer(width=FORM_SIDE_MARGIN)
                ui.Spacer()
                self._build_buttons()
                ui.Spacer(height=FORM_SIDE_MARGIN)

    @contextlib.contextmanager
    def _row(
        self,
        label: str,
        tooltip: str,
        toggle: Callable[[], None] | None = None,
    ) -> Iterator[None]:
        """One form row: label column, control column."""
        with ui.HStack(height=_ROW_HEIGHT, spacing=0):
            with ui.HStack(width=FORM_LABEL_WIDTH, spacing=6):
                if toggle is not None:
                    toggle()
                ui.Label(
                    label,
                    alignment=ui.Alignment.LEFT_CENTER,
                    tooltip_fn=lambda t=tooltip: build_tooltip(t),
                    style=TOOLTIP_RESET,
                )
            ui.Spacer(width=SPACING_LG)
            yield

    @contextlib.contextmanager
    def _under_control(self, height: int) -> Iterator[None]:
        """A block indented to the control column, the way help text sits under its
        input."""
        with ui.HStack(height=height, spacing=0):
            ui.Spacer(width=FORM_LABEL_WIDTH + SPACING_LG)
            yield

    # -- Fields ---------------------------------------------------------------

    def _build_field(self, field: str) -> None:
        if field == "io":
            self._build_io()
        elif field == "value":
            self._build_value()
        elif field == "timeout_ms":
            self._build_timeout()
        elif field == "io_origin":
            self._build_combo(
                "Origin",
                "io_origin",
                _IO_ORIGINS,
                _IO_ORIGIN_LABELS,
                "Where the signal lives: a robot controller, or a fieldbus that "
                "belongs to the cell. This is also where the picker searches.",
                on_changed=self._on_origin_changed,
            )
        elif field == "comparator":
            self._build_combo(
                "Comparator",
                "comparator",
                _COMPARATORS,
                _COMPARATOR_LABELS,
                "How the signal is compared against the value",
            )
        elif field == "duration_ms":
            self._build_int("Duration [ms]", "duration_ms", "How long to wait")
        elif field == "name":
            self._build_string(
                "Name", "name", "Name reported when execution passes this marker"
            )

    def _bind(
        self,
        field: ui.AbstractField,
        key: str,
        read: Callable[[ui.AbstractValueModel], Any],
    ) -> None:
        """Write the widget's value back into the config under ``key``."""
        field.model.add_value_changed_fn(
            lambda model, k=key: self._config.__setitem__(k, read(model))
        )

    @staticmethod
    def _combo(labels: list[str], index: int, on_index: Callable[[int], None]) -> None:
        combo = ui.ComboBox(index, *labels, height=_FIELD_HEIGHT, style=COMBOBOX_STYLE)
        combo.model.add_item_changed_fn(
            lambda model, _item: on_index(
                model.get_item_value_model().get_value_as_int()
            )
        )

    def _build_string(self, label: str, key: str, tooltip: str) -> None:
        with self._row(label, tooltip):
            field = ui.StringField(height=_FIELD_HEIGHT, style=FIELD_STYLE)
            # Empty, not the word "None": an unset optional field is str(None).
            value = self._config.get(key)
            field.model.set_value("" if value is None else str(value))
            self._bind(field, key, lambda model: model.get_value_as_string())

    def _build_int(self, label: str, key: str, tooltip: str) -> None:
        with self._row(label, tooltip):
            field = ui.IntField(height=_FIELD_HEIGHT, style=FIELD_STYLE)
            field.model.set_value(int(self._config.get(key, 0) or 0))
            self._bind(field, key, lambda model: model.get_value_as_int())

    def _build_combo(
        self,
        label: str,
        key: str,
        values: list[str],
        labels: list[str],
        tooltip: str,
        on_changed: Callable[[], None] | None = None,
    ) -> None:
        current = str(self._config.get(key, values[0]))
        index = values.index(current) if current in values else 0
        with self._row(label, tooltip):
            self._combo(
                labels,
                index,
                lambda chosen: self._on_combo_changed(key, values[chosen], on_changed),
            )

    def _on_combo_changed(
        self, key: str, value: str, on_changed: Callable[[], None] | None
    ) -> None:
        self._config[key] = value
        if on_changed is not None:
            on_changed()

    def _build_value(self) -> None:
        """The type picker and its editor, rebuilt together: picking a signal can
        change the type, and a combo built once kept saying "Boolean"."""
        self._value_frame = ui.Frame(height=_VALUE_SECTION_HEIGHT)
        self._rebuild_value_editor()

    def _rebuild_value_editor(self) -> None:
        if self._value_frame is None:
            return
        widget, read, _ = _VALUE_EDITORS[self._value_type]
        # Keeps widget and stored value the same kind; a missing value would reach
        # a FloatField as None.
        self._coerce_value()
        with self._value_frame:
            with ui.VStack(spacing=SPACING_MD):
                with self._row("Value type", "Which of the API value types to send"):
                    self._combo(
                        _VALUE_TYPE_LABELS,
                        _VALUE_TYPES.index(self._value_type),
                        self._on_value_type_changed,
                    )
                with self._row("Value", "What the command writes or waits for"):
                    field = widget()
                    field.model.set_value(self._config.get("value"))
                    self._bind(field, "value", read)
                    if self._value_type == IOValueType.BOOL:
                        ui.Spacer()

    def _on_value_type_changed(self, index: int) -> None:
        self._value_type = _VALUE_TYPES[index]
        self._coerce_value()
        self._rebuild_value_editor()

    def _coerce_value(self) -> None:
        """Carry the value across a type change: integer 1 becomes 1.0, not 0.0."""
        _, _, coerce = _VALUE_EDITORS[self._value_type]
        self._config["value"] = coerce(self._config.get("value"))

    def _build_timeout(self) -> None:
        """An optional timeout; unticked means wait forever, the API's own default.

        The tick sits in the label column so the field stays lined up with the others.
        """

        def _toggle() -> None:
            checkbox = styled_checkbox(width=_FIELD_HEIGHT)
            checkbox.model.set_value(self._config.get("timeout_ms") is not None)
            checkbox.model.add_value_changed_fn(
                lambda m: self._on_timeout_toggled(m.get_value_as_bool())
            )

        with self._row(
            "Timeout [ms]", "Give up waiting after this long", toggle=_toggle
        ):
            self._timeout_field = ui.IntField(height=_FIELD_HEIGHT, style=FIELD_STYLE)
            self._timeout_field.model.set_value(
                int(self._config.get("timeout_ms") or 0)
            )
            self._timeout_field.model.add_value_changed_fn(
                lambda m: (
                    self._config.__setitem__("timeout_ms", m.get_value_as_int())
                    if self._config.get("timeout_ms") is not None
                    else None
                )
            )

    def _on_timeout_toggled(self, enabled: bool) -> None:
        if not enabled:
            self._config["timeout_ms"] = None
            return
        if self._timeout_field is None:
            return
        self._config["timeout_ms"] = self._timeout_field.model.get_value_as_int()

    def _build_intent(self) -> None:
        self._build_string(
            "Note",
            "intent",
            "Free text on why this command is here. It survives export and import.",
        )

    # -- The signal and its picker --------------------------------------------

    def _offers_io_picker(self) -> bool:
        return self._io_catalog is not None and "io" in _FIELDS.get(
            self._command_type, ()
        )

    def _build_io(self) -> None:
        """The signal: a controller to browse, a name to type, and the matches.

        Typeable rather than a pure dropdown, so a signal the cell does not report
        yet can still be authored.
        """
        if self._offers_io_picker():
            self._controller_frame = ui.Frame()
            self._rebuild_controller_row()
        with self._row(
            "I/O",
            "Name of the signal, for example digital_out[0]. Typing filters the list.",
        ):
            self._io_field = ui.StringField(height=_FIELD_HEIGHT, style=FIELD_STYLE)
            self._io_field.model.set_value(str(self._config.get("io", "")))
            self._io_field.model.add_value_changed_fn(self._on_io_typed)
        if self._offers_io_picker():
            self._io_list_frame = ui.Frame(height=_IO_LIST_HEIGHT)
            self._rebuild_io_list()

    def _on_io_typed(self, model: ui.AbstractValueModel) -> None:
        self._config["io"] = model.get_value_as_string()
        self._rebuild_io_list()

    def _resolved_entry(self):
        return resolve_io(self._ios, self._config.get("io", ""), self._outputs_only())

    def _rebuild_controller_row(self) -> None:
        if self._controller_frame is None:
            return
        if self._config.get("io_origin") == wb_v2_models.IOOrigin.BUS_IO:
            self._controller_frame.height = ui.Pixel(0)
            self._controller_frame.clear()
            return
        self._controller_frame.height = ui.Pixel(_ROW_HEIGHT)
        with self._controller_frame:
            # A Frame keeps only its last child, so the row needs a stack of its own.
            with ui.VStack():
                with self._row(
                    "Controller",
                    "Which controller's signals to browse. It is not stored on the "
                    "command: the motion group decides that at execution time.",
                ):
                    if not self._controllers:
                        ui.Label(
                            "Loading ..."
                            if self._io_state == "loading"
                            else "No controller in this cell",
                            alignment=ui.Alignment.LEFT_CENTER,
                            style={"color": NOVAColor.TEXT_SECONDARY.color},
                        )
                    else:
                        index = (
                            self._controllers.index(self._controller)
                            if self._controller in self._controllers
                            else 0
                        )
                        self._combo(
                            self._controllers, index, self._on_controller_changed
                        )

    def _on_controller_changed(self, index: int) -> None:
        if not 0 <= index < len(self._controllers):
            return
        self._controller = self._controllers[index]
        self._ios = []
        self._load_controller_ios()

    def _on_controllers_loaded(self, controllers: list[str]) -> None:
        if self._window is None:
            return
        self._controllers = list(controllers)
        if not self._controllers:
            self._io_state = "empty"
            self._rebuild_controller_row()
            self._rebuild_io_list()
            return
        preferred = self._io_catalog.default_controller if self._io_catalog else None
        self._controller = (
            preferred if preferred in self._controllers else self._controllers[0]
        )
        self._rebuild_controller_row()
        self._load_controller_ios()

    def _load_controller_ios(self) -> None:
        """List the IOs of the selected controller; loading until they arrive."""
        self._io_state = "loading"
        self._rebuild_io_list()
        if self._io_catalog is not None:
            self._io_catalog.load_ios(
                wb_v2_models.IOOrigin.CONTROLLER, self._controller, self._on_ios_loaded
            )

    def _on_ios_loaded(self, entries: list) -> None:
        if self._window is None:
            return
        self._ios = list(entries)
        self._io_state = "loaded" if self._ios else "empty"
        self._rebuild_io_list()

    def _matching_ios(self) -> list:
        return match_ios(self._ios, self._config.get("io", ""), self._outputs_only())

    def _outputs_only(self) -> bool:
        # A set writes, so only an output can be its target; a wait reads either.
        return self._command_type == "set_io"

    def _settled_entry(self):
        """The signal the field already holds, exactly; then there is nothing to pick."""
        typed = str(self._config.get("io", "")).strip()
        if not typed:
            return None
        entry = resolve_io(self._ios, typed, self._outputs_only())
        return entry if entry is not None and entry.io == typed else None

    def _rebuild_io_list(self) -> None:
        if self._io_list_frame is None:
            return
        settled = self._settled_entry()
        block_height = _IO_SETTLED_HEIGHT if settled else _IO_LIST_HEIGHT
        self._io_list_frame.height = ui.Pixel(block_height)
        # The window follows the picker instead of leaving empty dialog above the
        # buttons.
        if self._window is not None:
            self._window.height = (
                self._height_settled
                if settled
                else self._height_settled - _IO_SETTLED_HEIGHT + _IO_LIST_HEIGHT
            )
        with self._io_list_frame:
            with self._under_control(block_height):
                with ui.VStack(spacing=0):
                    if settled is not None:
                        self._build_settled_row(settled)
                    elif self._io_state != "loaded":
                        self._build_note(_IO_STATE_MESSAGES[self._io_state])
                    else:
                        self._build_matches()

    def _build_matches(self) -> None:
        """The matches, under one line saying where the search stands.

        Only the line that is true: a partial search with 4096 hits is not an unknown
        signal, and saying so over a list of matches read as a fault.
        """
        matches = self._matching_ios()
        if not matches:
            self._build_note(
                "No match - the signal is stored as typed",
                NOVAColor.WARNING_MAIN.color,
            )
            return
        shown = matches[:_IO_MATCH_LIMIT]
        resolved = self._resolved_entry()
        typed = str(self._config.get("io", "")).strip()
        if resolved is not None and resolved.io != typed:
            # Say what Apply will store, rather than deciding it silently.
            self._build_note(
                f"{typed} -> {resolved.io} ({resolved.name})",
                NOVAColor.PRIMARY_MAIN.color,
            )
        elif len(matches) > len(shown):
            self._build_note(
                f"{len(matches)} signals, showing {len(shown)} - keep typing"
            )
        else:
            self._build_note(f"{len(matches)} signals")
        with ui.ScrollingFrame(
            vertical_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
            horizontal_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
            style={
                "background_color": NOVAColor.TREEVIEW_BACKGROUND.color,
                "border_radius": CORNER_RADIUS,
            },
        ):
            with ui.VStack(height=0):
                for entry in shown:
                    self._build_io_row(entry)

    def _build_note(self, text: str, color: int | None = None) -> None:
        """A line of explanation, left-aligned like everything in this column.

        Elided, because a label asks for the width of its whole text and a long
        note would push every row past the window's edge.
        """
        ui.Label(
            text,
            height=18,
            elided_text=True,
            alignment=ui.Alignment.LEFT_CENTER,
            style={
                "color": color or NOVAColor.TEXT_SECONDARY.color,
                "font_size": FONT_SIZE_SM,
            },
        )

    def _build_settled_row(self, entry: IOEntry) -> None:
        """Confirm the chosen signal in one line: what it is, and where it comes from."""
        with ui.HStack(height=_IO_SETTLED_HEIGHT, spacing=6):
            with ui.VStack(width=14):
                ui.Spacer()
                ui.Image(
                    get_icon("checkmark_circle.svg"),
                    width=14,
                    height=14,
                    style={"color": NOVAColor.SUCCESS_MAIN.color},
                )
                ui.Spacer()
            ui.Label(
                entry.name,
                width=_IO_ID_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                style={"color": NOVAColor.TEXT_PRIMARY.color},
            )
            ui.Label(
                self._source_label(),
                elided_text=True,
                alignment=ui.Alignment.LEFT_CENTER,
                style={
                    "color": NOVAColor.TEXT_SECONDARY.color,
                    "font_size": FONT_SIZE_SM,
                },
            )

    def _source_label(self) -> str:
        origin = self._config.get("io_origin")
        name = _ORIGIN_LABELS.get(str(origin), "")
        if origin == wb_v2_models.IOOrigin.BUS_IO or not self._controller:
            return name
        return f"{name} - {self._controller}"

    def _build_io_row(self, entry: IOEntry) -> None:
        """One pickable signal, as its identifier and its name.

        A Rectangle with Labels on top, not a Button: omni.ui centres a Button's text
        and honours neither the alignment argument nor the style key.
        """
        with ui.ZStack(height=_FIELD_HEIGHT):
            background = ui.Rectangle(
                style={
                    "background_color": 0x00000000,
                    ":hovered": {"background_color": NOVAColor.BUTTON_HOVER.color},
                    "border_radius": CORNER_RADIUS,
                }
            )
            background.set_mouse_pressed_fn(
                lambda x, y, button, modifier, e=entry: (
                    self._on_io_picked(e) if button == 0 else None
                )
            )
            with ui.HStack():
                ui.Spacer(width=8)
                ui.Label(
                    entry.io,
                    width=_IO_ID_WIDTH,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style={"color": NOVAColor.TEXT_PRIMARY.color},
                )
                ui.Label(
                    entry.name,
                    elided_text=True,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style={"color": NOVAColor.TEXT_SECONDARY.color},
                )

    def _on_io_picked(self, entry: IOEntry) -> None:
        """Take the signal and the value type the cell reports for it.

        The type comes along because getting it wrong is silent: a boolean written to
        an analog output is accepted and does nothing on the robot.
        """
        self._config["io"] = entry.io
        if self._io_field is not None:
            self._io_field.model.set_value(entry.io)
        if entry.value_type != self._value_type:
            self._value_type = entry.value_type
            self._coerce_value()
            self._rebuild_value_editor()
        self._rebuild_io_list()

    def _on_origin_changed(self) -> None:
        """Search where the signal is said to live, discarding the other source's list.

        The signal goes too: it names one of the other source's signals, and kept as
        the filter it hid the whole list of the new source behind "No match".
        """
        self._controllers = []
        self._controller = None
        self._ios = []
        self._config["io"] = ""
        if self._io_field is not None:
            self._io_field.model.set_value("")
        self._rebuild_controller_row()
        self._reload_catalog()

    def _reload_catalog(self) -> None:
        if self._io_catalog is None:
            return
        self._io_state = "loading"
        self._rebuild_io_list()
        if self._config.get("io_origin") == wb_v2_models.IOOrigin.BUS_IO:
            self._rebuild_controller_row()
            self._io_catalog.load_ios(
                wb_v2_models.IOOrigin.BUS_IO, None, self._on_ios_loaded
            )
            return
        self._io_catalog.load_controllers(self._on_controllers_loaded)

    # -- Closing --------------------------------------------------------------

    def _build_buttons(self) -> None:
        with ui.HStack(height=BUTTON_HEIGHT, spacing=SPACING_MD):
            ui.Spacer()
            ui.Button(
                "Cancel",
                width=88,
                height=BUTTON_HEIGHT,
                clicked_fn=self._close,
                style=BUTTON_STYLE,
            )
            ui.Button(
                "Apply",
                width=88,
                height=BUTTON_HEIGHT,
                clicked_fn=self._on_apply_clicked,
                style=BUTTON_PRIMARY_STYLE,
            )
            ui.Spacer(width=FORM_SIDE_MARGIN)

    def _on_apply_clicked(self) -> None:
        # A name typed and never clicked is still stored as the controller
        # addresses it.
        entry = self._resolved_entry()
        if entry is not None:
            self._config["io"] = entry.io
            if entry.value_type != self._value_type:
                self._value_type = entry.value_type
                self._coerce_value()
        # An empty note is no note: "" would export as an empty intent.
        if not str(self._config.get("intent") or "").strip():
            self._config["intent"] = None
        self._on_apply(copy.deepcopy(self._config))
        self._close()

    def _close(self) -> None:
        if self._confirm_on_enter is not None:
            self._confirm_on_enter.close()
        if self._window:
            window, self._window = self._window, None
            window.visible = False
