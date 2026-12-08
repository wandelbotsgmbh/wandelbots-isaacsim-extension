"""Motion group, TCP, and collision scene setup widget."""

from __future__ import annotations

import weakref
from typing import Callable

import carb
import omni.kit.notification_manager as nm
import omni.ui as ui
import omni.usd
from omni.kit.async_engine import run_coroutine
from pxr import Usd

import wandelbots_api_client.v2 as wb_v2

from wandelbots.omni.core.payload.payload_store import (
    STORE_ERRORS,
    list_payload_names,
    load_payload,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    RoutineCollisionSetup,
    routine_entry_label,
    without_link_chain,
)
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    get_motion_group_configuration_from_prim,
    get_motion_group_service,
)
from wandelbots.omni.ui.tool.collision_setup.collision_setup_window import (
    WINDOW_TITLE as COLLISION_SETUP_WINDOW_TITLE,
)
from wandelbots.omni.ui.tool.payload_calculator.payload_calculator_window import (
    WINDOW_TITLE as PAYLOAD_CALCULATOR_WINDOW_TITLE,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    COMBO_STYLE,
    CONTROL_HEIGHT,
    DISABLED_LABEL_STYLE,
    SECONDARY_BUTTON_STYLE,
    general_row,
)
from wandelbots.omni.ui.wb_theme import (
    SPACING_SM,
    build_tooltip,
)
from wandelbots.omni.ui.widgets.tcp_selector import TcpSelector
from wandelbots.omni.utils.api import (
    ApiConfiguration,
    describe_api_error,
    get_api_client_from_config,
)


def motion_group_labels(prim_paths: list[str]) -> list[str]:
    """Prim names for the dropdown; a name used twice falls back to the full path."""
    names = [prim_path.rsplit("/", 1)[-1] for prim_path in prim_paths]
    return [
        prim_path if names.count(name) > 1 else name
        for name, prim_path in zip(names, prim_paths)
    ]


def _connection_of(
    config: MotionGroupConfiguration | None,
) -> tuple[str, str, str, str] | None:
    if config is None:
        return None
    stream = config.motion_stream_configuration
    return (
        stream.get_api_configuration().host,
        stream.cell,
        stream.controller,
        stream.motion_group,
    )


class MotionGroupSetup:
    """Groups the Motion Group dropdown and the skill defaults: TCP, collision
    scene and payload."""

    def __init__(
        self,
        on_motion_group_changed: Callable[[MotionGroupConfiguration | None], None]
        | None = None,
        on_tcp_changed: Callable[[str | None], None] | None = None,
        on_collision_setup_changed: Callable[[str | None], None] | None = None,
        on_payload_changed: Callable[[str | None], None] | None = None,
    ) -> None:
        self._on_motion_group_changed = on_motion_group_changed
        self._on_tcp_changed = on_tcp_changed
        self._on_collision_setup_changed = on_collision_setup_changed
        self._on_payload_changed = on_payload_changed

        self._robot_prim = None
        self._motion_group_configuration: MotionGroupConfiguration | None = None
        self._motion_group_frame: ui.Frame | None = None
        self._motion_group_prim_paths: list[str] = []
        self.motion_group_combo: ui.ComboBox | None = None

        self._tcp_selector: TcpSelector | None = None
        self._tcp_frame: ui.Frame | None = None
        self._pending_tcp_name: str | None = None

        self._collision_frame: ui.Frame | None = None
        self._collision_setups: list[str] = []
        self._selected_collision_setup: str | None = None

        self._payload_frame: ui.Frame | None = None
        self._payload_names: list[str] = []
        self._selected_payload_name: str | None = None
        # The routine's own copies, listed under their label before the stored
        # entries, and the contents of the selected stored entries, which are
        # stored with the routine.
        self._routine_collision_setup: RoutineCollisionSetup | None = None
        self._segment_collision_setups: list[RoutineCollisionSetup] = []
        self._routine_payload: dict | None = None
        self._stored_collision_copy: RoutineCollisionSetup | None = None
        self._stored_payload_copy: dict | None = None
        self.payload_combo: ui.ComboBox | None = None
        # Shown instead of the combo while the store holds no payload.
        self.payload_calculator_button: ui.Button | None = None
        self._combo_subscriptions: dict[str, object] = {}

    @property
    def robot_prim(self):
        return self._robot_prim

    @property
    def mg_config(self) -> MotionGroupConfiguration | None:
        return self._motion_group_configuration

    @property
    def selected_tcp(self) -> str | None:
        if self._tcp_selector:
            return self._tcp_selector.selected_tcp
        return None

    @property
    def tcp_names(self) -> list[str]:
        if self._tcp_selector and self._tcp_selector._tcp_names_model:
            return self._tcp_selector._tcp_names_model.tcp_names
        return []

    @property
    def nova_tcps(self) -> dict:
        if self._tcp_selector:
            return self._tcp_selector._nova_tcps
        return {}

    @property
    def selected_collision_setup(self) -> str | None:
        return self._selected_collision_setup

    @property
    def collision_setup_names(self) -> list[str]:
        return list(self._collision_setups)

    @property
    def selected_payload_name(self) -> str | None:
        return self._selected_payload_name

    @property
    def payload_names(self) -> list[str]:
        return list(self._payload_names)

    def get_api_configuration(self) -> ApiConfiguration | None:
        if not self._motion_group_configuration:
            return None
        return self._motion_group_configuration.motion_stream_configuration.get_api_configuration()

    def set_robot_prim(self, prim: Usd.Prim) -> None:
        self._robot_prim = prim
        if prim:
            self._motion_group_configuration = get_motion_group_configuration_from_prim(
                prim
            )
        else:
            self._motion_group_configuration = None
        self._rebuild_motion_group_row()

    def set_pending_tcp(self, tcp_name: str | None) -> None:
        self._pending_tcp_name = tcp_name

    def set_collision_setup(self, setup: str | None) -> None:
        self._selected_collision_setup = setup

    def set_payload_name(self, name: str | None) -> None:
        self._selected_payload_name = name

    def set_routine_entries(
        self,
        collision_setup: RoutineCollisionSetup | None,
        payload: dict | None,
        segment_collision_setups: list[RoutineCollisionSetup] | None = None,
    ) -> None:
        """The routine's own collision setup and payload, from its file or a
        dataset import, and the copies of the setups its segments use."""
        self._routine_collision_setup = collision_setup
        self._routine_payload = payload
        self._segment_collision_setups = list(segment_collision_setups or [])

    @property
    def segment_collision_setups(self) -> list[RoutineCollisionSetup]:
        return list(self._segment_collision_setups)

    def collision_setups_override(self, scene: str | None = None) -> dict | None:
        """One of the routine's own collision setups by name, when *scene* (by
        default the selected scene) is its label; requests then carry it instead
        of naming a stored one."""
        scene = scene if scene is not None else self._selected_collision_setup
        copy = next(
            (
                copy
                for copy in self._own_collision_setups()
                if scene == routine_entry_label(copy.name)
            ),
            None,
        )
        if copy is None:
            return None
        return {copy.name: wb_v2.models.CollisionSetup.from_dict(copy.setup)}

    def _own_collision_setups(self) -> list[RoutineCollisionSetup]:
        own = [self._routine_collision_setup] if self._routine_collision_setup else []
        return own + self._segment_collision_setups

    def collision_setup_to_save(self) -> RoutineCollisionSetup | None:
        """The contents of the selected scene, which Save writes into the file."""
        copy = self._routine_collision_setup
        if copy is not None and self._selected_collision_setup == routine_entry_label(
            copy.name
        ):
            return copy
        stored = self._stored_collision_copy
        if stored is not None and stored.name == self._selected_collision_setup:
            return stored
        return None

    def payload_to_save(self) -> dict | None:
        """The contents of the selected payload, which Save writes into the file."""
        copy = self._routine_payload
        if copy and self._selected_payload_name == routine_entry_label(
            copy.get("name", "")
        ):
            return copy
        stored = self._stored_payload_copy
        if stored and stored.get("name") == self._selected_payload_name:
            return stored
        return None

    def collision_choices(self) -> list[str]:
        own = [routine_entry_label(copy.name) for copy in self._own_collision_setups()]
        return list(dict.fromkeys(own)) + self._collision_setups

    def payload_choices(self) -> list[str]:
        own = self._routine_payload
        label = [routine_entry_label(own.get("name", ""))] if own else []
        return label + self._payload_names

    def refresh(self) -> None:
        """Relist the motion groups and refetch the TCPs, collision setups and
        payloads of the selected one; pick the robot if the scene has exactly one."""
        self._rebuild_motion_group_row()
        if self._robot_prim is None:
            self._auto_select_if_single()
            return
        # The configuration is read when the robot is picked; a robot assigned
        # to another instance since then is picked again so every request
        # goes to the new one.
        current = get_motion_group_configuration_from_prim(self._robot_prim)
        if _connection_of(current) != _connection_of(self._motion_group_configuration):
            self._on_robot_picked(self._robot_prim)
            return
        self._rebuild_default_rows()

    def build(self) -> None:
        with general_row(
            "Motion Group",
            tooltip=(
                "Robot this skill plans for. Lists every motion group in the "
                "scene that is assigned to a NOVA controller."
            ),
        ):
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACING_SM):
                self._motion_group_frame = ui.Frame()
                self._rebuild_motion_group_row()

        with general_row(
            "Default TCP",
            tooltip="TCP used for every pose that does not pick its own.",
        ):
            with ui.HStack(height=CONTROL_HEIGHT):
                self._tcp_frame = ui.Frame()
                self._rebuild_tcp_row()

        with general_row(
            "Default Collision Scene",
            tooltip=(
                "Stored collision setup. With a scene selected the IK is filtered "
                "by it and every segment is planned collision-free through it; a "
                "segment can pick another scene or none in its settings. Without "
                "a scene the motion types are planned unchecked."
            ),
        ):
            self._collision_frame = ui.Frame(height=0)
            self._rebuild_collision_row()

        with general_row(
            "Default Payload",
            tooltip=(
                "Stored payload the robot carries on every segment that does "
                "not pick its own. Payloads come from the Payload Calculator."
            ),
        ):
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACING_SM):
                self._payload_frame = ui.Frame()
                self._rebuild_payload_row()

        self._auto_select_if_single()

    def _rebuild_motion_group_row(self) -> None:
        if self._motion_group_frame is None:
            return
        self._motion_group_frame.clear()
        self.motion_group_combo = None
        self._motion_group_prim_paths = (
            get_motion_group_service().get_connectable_motion_group_prim_paths()
        )
        with self._motion_group_frame:
            if not self._motion_group_prim_paths:
                ui.Label(
                    "No motion group assigned to a controller",
                    style=DISABLED_LABEL_STYLE,
                )
                return
            labels = motion_group_labels(self._motion_group_prim_paths)
            self.motion_group_combo = self._build_none_or_names_combo(
                labels,
                self._selected_motion_group_label(labels),
                "_on_motion_group_selected",
            )

    def _selected_prim_path(self) -> str | None:
        if self._robot_prim is None:
            return None
        return self._robot_prim.GetPath().pathString

    def _selected_motion_group_label(self, labels: list[str]) -> str | None:
        prim_path = self._selected_prim_path()
        if prim_path not in self._motion_group_prim_paths:
            return None
        return labels[self._motion_group_prim_paths.index(prim_path)]

    def _on_motion_group_selected(self, index: int) -> None:
        prim_path = None if index == 0 else self._motion_group_prim_paths[index - 1]
        if prim_path == self._selected_prim_path():
            return
        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(prim_path) if stage and prim_path else None
        self._on_robot_picked(prim if prim and prim.IsValid() else None)

    def _auto_select_if_single(self) -> None:
        """Select the motion group when exactly one in the scene is assigned."""
        if self._robot_prim is not None:
            return
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return
        prim_paths = (
            get_motion_group_service().get_connectable_motion_group_prim_paths()
        )
        if len(prim_paths) != 1:
            return
        prim = stage.GetPrimAtPath(prim_paths[0])
        if not prim or not prim.IsValid():
            return
        self._on_robot_picked(prim)
        self._rebuild_motion_group_row()

    def _forget_stored_choices(self) -> None:
        self._selected_collision_setup = None
        self._selected_payload_name = None
        self._stored_collision_copy = None
        self._stored_payload_copy = None
        self._collision_setups = []
        self._payload_names = []

    def _on_robot_picked(self, prim: Usd.Prim | None) -> None:
        previous_connection = _connection_of(self._motion_group_configuration)
        self._robot_prim = prim
        self._motion_group_configuration = None
        self._tcp_selector = None

        picked_configuration = (
            get_motion_group_configuration_from_prim(prim) if prim else None
        )
        # Names stored on one cell mean nothing on another, so a pick that
        # moves to another cell or host drops the selection and its copies.
        if previous_connection is not None and previous_connection != _connection_of(
            picked_configuration
        ):
            self._forget_stored_choices()

        if prim is None:
            self._rebuild_default_rows()
            if self._on_motion_group_changed:
                self._on_motion_group_changed(None)
            return

        config = picked_configuration
        if config is None:
            nm.post_notification(
                "Prim does not have MotionGroupAPI.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            self._rebuild_default_rows()
            if self._on_motion_group_changed:
                self._on_motion_group_changed(None)
            return

        self._motion_group_configuration = config
        self._rebuild_default_rows()
        if self._on_motion_group_changed:
            self._on_motion_group_changed(config)

    def _rebuild_default_rows(self) -> None:
        self._rebuild_tcp_row()
        self._rebuild_collision_row()
        self._rebuild_payload_row()

    def _rebuild_tcp_row(self) -> None:
        if self._tcp_frame is None:
            return
        self._tcp_frame.clear()
        self._tcp_selector = None

        if not self._motion_group_configuration:
            with self._tcp_frame:
                ui.Label("Select a motion group first", style=DISABLED_LABEL_STYLE)
            return

        stream_configuration = (
            self._motion_group_configuration.motion_stream_configuration
        )
        api_config = stream_configuration.get_api_configuration()

        with self._tcp_frame:
            self._tcp_selector = TcpSelector(
                api_configuration=api_config,
                cell=stream_configuration.cell,
                controller=stream_configuration.controller,
                motion_group=stream_configuration.motion_group,
                selected_tcp=self._pending_tcp_name,
                select_first_tcp_fallback=True,
                tcp_changed_fn=self._on_tcp_selection_changed,
                combo_style=COMBO_STYLE,
                label_style=DISABLED_LABEL_STYLE,
            )

    def _on_tcp_selection_changed(self, tcp_name: str) -> None:
        self._pending_tcp_name = tcp_name
        if self._on_tcp_changed:
            self._on_tcp_changed(tcp_name)

    def _rebuild_collision_row(self) -> None:
        if self._collision_frame is None:
            return
        self._collision_frame.clear()

        if not self._motion_group_configuration:
            with self._collision_frame:
                with ui.HStack(height=CONTROL_HEIGHT):
                    ui.Label("Select a motion group first", style=DISABLED_LABEL_STYLE)
            return

        run_coroutine(self._fetch_collision_setups())

    async def _fetch_collision_setups(self) -> None:
        api_config = self.get_api_configuration()
        if not api_config or not self._motion_group_configuration:
            return
        stream_configuration = (
            self._motion_group_configuration.motion_stream_configuration
        )
        connection = _connection_of(self._motion_group_configuration)
        try:
            async with get_api_client_from_config(api_config) as api:
                collision_setups = await wb_v2.StoreCollisionSetupsApi(
                    api
                ).list_stored_collision_setups_keys(cell=stream_configuration.cell)
        except STORE_ERRORS as error:
            carb.log_warn(
                f"Failed to fetch collision setups: {describe_api_error(error)}"
            )
            collision_setups = []
        if connection != _connection_of(self._motion_group_configuration):
            return
        self._collision_setups = collision_setups
        self._build_collision_ui()
        await self._fetch_stored_collision_copy()

    async def _fetch_stored_collision_copy(self) -> None:
        name = self._selected_collision_setup
        api_config = self.get_api_configuration()
        if (
            name not in self._collision_setups
            or not api_config
            or not self._motion_group_configuration
        ):
            return
        if self._stored_collision_copy and self._stored_collision_copy.name == name:
            return
        cell = self._motion_group_configuration.motion_stream_configuration.cell
        connection = _connection_of(self._motion_group_configuration)
        try:
            async with get_api_client_from_config(api_config) as api:
                setup = await wb_v2.StoreCollisionSetupsApi(
                    api
                ).get_stored_collision_setup(cell=cell, setup=name)
        except STORE_ERRORS as error:
            carb.log_warn(
                f"Failed to read collision setup '{name}': {describe_api_error(error)}"
            )
            return
        # The selection or the robot may have moved on while the request ran.
        if self._selected_collision_setup == name and connection == _connection_of(
            self._motion_group_configuration
        ):
            self._stored_collision_copy = RoutineCollisionSetup(
                name=name, setup=without_link_chain(setup.to_dict())
            )

    def _build_collision_ui(self) -> None:
        if self._collision_frame is None:
            return
        self._collision_frame.clear()

        with self._collision_frame:
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACING_SM):
                if self.collision_choices():
                    self._build_collision_combo()
                else:
                    self._build_empty_state(
                        COLLISION_SETUP_WINDOW_TITLE,
                        "Open the Collision Setup window to create one.",
                    )

    @staticmethod
    def _build_empty_state(window_title: str, tooltip: str) -> ui.Button:
        """Label the row as empty and offer, on the right, the tool window
        that creates one."""
        ui.Label("None available", style=DISABLED_LABEL_STYLE)
        ui.Spacer()
        return ui.Button(
            f"Open {window_title}",
            width=0,
            height=CONTROL_HEIGHT,
            tooltip_fn=lambda: build_tooltip(tooltip),
            clicked_fn=lambda: _show_workspace_window(window_title),
            style=SECONDARY_BUTTON_STYLE,
        )

    def _build_collision_combo(self) -> None:
        self._build_none_or_names_combo(
            self.collision_choices(),
            self._selected_collision_setup,
            "_on_collision_setup_selected",
        )

    def _build_none_or_names_combo(
        self, names: list[str], selected: str | None, handler_name: str
    ) -> ui.ComboBox:
        """Combo of "None" plus *names*; an index change calls the named method."""
        current_index = names.index(selected) + 1 if selected in names else 0
        combo = ui.ComboBox(current_index, "None", *names, style=COMBO_STYLE)
        # Subscriptions die with their handle, so every live combo keeps one
        # here; a rebuilt combo replaces the one stored under its handler name.
        self._combo_subscriptions[handler_name] = combo.model.subscribe_item_changed_fn(
            lambda model, _, ws=weakref.ref(self), name=handler_name: (
                getattr(ws(), name)(model.get_item_value_model().get_value_as_int())
                if ws()
                else None
            )
        )
        return combo

    def _rebuild_payload_row(self) -> None:
        if self._payload_frame is None:
            return
        self._payload_frame.clear()
        self.payload_combo = None

        if not self._motion_group_configuration:
            with self._payload_frame:
                ui.Label("Select a motion group first", style=DISABLED_LABEL_STYLE)
            return

        run_coroutine(self._fetch_payload_names())

    async def _fetch_payload_names(self) -> None:
        api_config = self.get_api_configuration()
        if not api_config or not self._motion_group_configuration:
            return
        cell = self._motion_group_configuration.motion_stream_configuration.cell
        connection = _connection_of(self._motion_group_configuration)
        try:
            async with get_api_client_from_config(api_config) as api_client:
                payload_names = await list_payload_names(
                    wb_v2.StoreObjectApi(api_client), cell
                )
        except STORE_ERRORS as error:
            carb.log_warn(f"Failed to list payloads: {describe_api_error(error)}")
            payload_names = []
        if connection != _connection_of(self._motion_group_configuration):
            return
        self._payload_names = payload_names
        self._build_payload_ui()
        await self._fetch_stored_payload_copy()

    async def _fetch_stored_payload_copy(self) -> None:
        name = self._selected_payload_name
        api_config = self.get_api_configuration()
        if (
            name not in self._payload_names
            or not api_config
            or not self._motion_group_configuration
        ):
            return
        if self._stored_payload_copy and self._stored_payload_copy.get("name") == name:
            return
        cell = self._motion_group_configuration.motion_stream_configuration.cell
        connection = _connection_of(self._motion_group_configuration)
        try:
            async with get_api_client_from_config(api_config) as api_client:
                payload = await load_payload(
                    wb_v2.StoreObjectApi(api_client), cell, name
                )
        except STORE_ERRORS as error:
            carb.log_warn(
                f"Failed to read payload '{name}': {describe_api_error(error)}"
            )
            return
        if self._selected_payload_name == name and connection == _connection_of(
            self._motion_group_configuration
        ):
            self._stored_payload_copy = payload.to_dict()

    def _build_payload_ui(self) -> None:
        if self._payload_frame is None:
            return
        self._payload_frame.clear()
        self.payload_combo = None
        self.payload_calculator_button = None
        with self._payload_frame:
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACING_SM):
                if self.payload_choices():
                    self.payload_combo = self._build_none_or_names_combo(
                        self.payload_choices(),
                        self._selected_payload_name,
                        "_on_payload_selected",
                    )
                else:
                    self.payload_calculator_button = self._build_empty_state(
                        PAYLOAD_CALCULATOR_WINDOW_TITLE,
                        "Open the Payload Calculator to measure and store one.",
                    )

    def _on_payload_selected(self, index: int) -> None:
        new_value = None if index == 0 else self.payload_choices()[index - 1]
        if new_value == self._selected_payload_name:
            return
        self._selected_payload_name = new_value
        run_coroutine(self._fetch_stored_payload_copy())
        if self._on_payload_changed:
            self._on_payload_changed(new_value)

    def _on_collision_setup_selected(self, idx: int) -> None:
        new_value = None if idx == 0 else self.collision_choices()[idx - 1]
        if new_value == self._selected_collision_setup:
            return
        self._selected_collision_setup = new_value
        run_coroutine(self._fetch_stored_collision_copy())
        if self._on_collision_setup_changed:
            self._on_collision_setup_changed(self._selected_collision_setup)


def _show_workspace_window(title: str) -> None:
    window = ui.Workspace.get_window(title)
    if window is None:
        carb.log_warn(f"{title} window not found.")
        return
    window.visible = True
