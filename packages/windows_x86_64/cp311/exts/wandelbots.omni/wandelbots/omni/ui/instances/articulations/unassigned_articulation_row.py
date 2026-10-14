from __future__ import annotations

import asyncio
import weakref
from typing import Any, Callable, Optional

import omni.kit.notification_manager as nm
import omni.ui as ui
from omni.kit.async_engine import run_coroutine
from pxr import Usd

from wandelbots.omni.instances.events import push_ui_busy_changed
from wandelbots.omni.instances.instances_service import NOVAInstancesService
from wandelbots.omni.instances.models import (
    NOVAControllerData,
    NOVAInstance,
    NOVAMotionGroupData,
)
from wandelbots.omni.instances.stage_discovery import model_name_from_prim
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.manufacturers import manufacturers_from_controller_types
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.form_row import labeled_row
from wandelbots.omni.ui.widgets.progress_status_bar import ProgressStatusBar
from wandelbots.omni.ui.widgets.styled_checkbox import styled_checkbox
from wandelbots.omni.ui.wb_theme import (
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    BUTTON_STYLE,
    COMBOBOX_STYLE,
    FIELD_STYLE,
    TOOLTIP_RESET,
    build_tooltip,
)
from wandelbots.omni.ui.instances.articulations.motion_group_widget import (
    MotionGroupWidget,
)
from wandelbots.omni.ui.widgets.type_icon import TypeIcon
from wandelbots.omni.ui.instances.articulations.virtual_controller_service import (
    create_and_connect_virtual_controller,
    fetch_cells,
    fetch_configuration_for_motion_group,
    fetch_robot_configurations,
    normalize_name,
    preset_configuration_from_prim,
    preset_manufacturer_from_prim,
)

_LABEL_WIDTH = 150


class UnassignedArticulationRow(ui.VStack):
    """Level 5 widget for a single unassigned articulation.

    Shows a collapsible row with the articulation name. When expanded,
    displays an inline form to create a virtual controller in NOVA.
    Only one row can be expanded at a time (controlled by parent).
    """

    def __init__(
        self,
        prim: Usd.Prim,
        instances: list[NOVAInstance],
        instances_service: NOVAInstancesService,
        on_expand: Optional[Callable[["UnassignedArticulationRow"], None]] = None,
        on_created: Optional[Callable[[], None]] = None,
        **kwargs: Any,
    ) -> None:
        kwargs.setdefault("height", 0)
        super().__init__(**kwargs)

        self._prim = prim
        # The target instance is chosen per row via the instance combo; until then
        # there is no instance, so cells/configs/pairs are deferred (see _instance).
        self._instances = instances
        self._selected_instance_idx = 0
        self._instances_service = instances_service
        # Existing-but-unconnected NOVA (controller, motion group) pairs on the
        # selected instance that the user can connect to instead of creating a new
        # controller. Recomputed whenever the selected instance changes.
        self._available_pairs: list[tuple[NOVAControllerData, NOVAMotionGroupData]] = []
        self._instance_combo_sub = None
        self._controller_frame: Optional[ui.Frame] = None
        self._on_expand = on_expand
        self._on_created = on_created

        # The prim name is the last resort: a wrong model name goes into the
        # configuration lookup and the kinematics (type icon) request, and both
        # then miss.
        self._model_name = model_name_from_prim(prim) or prim.GetName()
        self._prim_path = prim.GetPrimPath().pathString

        # Manufacturer and robot configuration can be provided via prim custom
        # data. With both the controller can be created without user input, so
        # the combos are hidden; otherwise the user must pick them before
        # creating. The manufacturer alone still preselects its combo.
        self._preset_configuration = preset_configuration_from_prim(prim)
        self._has_presets = self._preset_configuration is not None
        self._preset_manufacturer = preset_manufacturer_from_prim(prim)

        self._cells: list[str] = []
        self._selected_cell_idx = 0
        self._controller_name = self._model_name.lower().replace("_", "-")
        self._cells_task: Optional[asyncio.Task] = None
        self._create_task: Optional[asyncio.Task] = None
        self._type_icon: Optional[TypeIcon] = None

        # All robot configuration type strings fetched from NOVA (e.g.
        # "universalrobots-ur10e"). The manufacturer combo lists friendly labels and
        # the type combo lists the types whose prefix matches the selected
        # manufacturer. Both selection indices are combo indices where 0 is the
        # "Please select..." placeholder.
        self._all_types: list[str] = []
        self._selected_manufacturer_idx = 0
        self._selected_type_idx = 0
        self._manufacturer_frame: Optional[ui.Frame] = None
        self._type_frame: Optional[ui.Frame] = None
        self._manufacturer_combo_sub = None
        self._type_combo_sub = None
        self._configs_task: Optional[asyncio.Task] = None

        # Configuration auto-resolved from the model name via
        # getConfigurationForMotionGroup, tried before falling back to the
        # manual manufacturer/type combos (see _resolve_configuration). None
        # while unresolved, or when the lookup misses / the endpoint isn't
        # available on this NOVA instance.
        self._auto_resolved_config: Optional[str] = None
        self._auto_resolve_pending = False
        self._auto_resolve_attempted = False
        self._config_frame: Optional[ui.Frame] = None

        # Index into the controller picker: 0 == placeholder (no content shown yet),
        # 1 == "Create new virtual controller", 2..N map to
        # self._available_pairs[idx - 2].
        self._selected_pair_idx = 0
        self._controller_combo_sub = None
        self._content_frame: Optional[ui.Frame] = None
        self._mg_widget: Optional[MotionGroupWidget] = None

        self._section: Optional[CollapsibleSection] = None
        self._cell_frame: Optional[ui.Frame] = None
        self._cell_combo_sub = None
        self._name_field_model: Optional[ui.SimpleStringModel] = None
        # When checked, the robot's mounting pose is defined in NOVA for the new
        # controller. Defaults to on, preserving the previous always-on behaviour.
        self._mounting_in_nova = True
        self._mounting_checkbox_model: Optional[ui.SimpleBoolModel] = None
        self._progress_container: Optional[ui.VStack] = None
        self._form_stack: Optional[ui.VStack] = None
        self._progress = ProgressStatusBar(name=self._model_name)

        self._build()

    @property
    def _instance(self) -> Optional[NOVAInstance]:
        # Index 0 is the "Select an option..." placeholder; instances start at 1.
        if self._selected_instance_idx <= 0:
            return None
        return self._instances[
            min(self._selected_instance_idx - 1, len(self._instances) - 1)
        ]

    @property
    def collapsed(self) -> bool:
        return self._section.collapsed if self._section else True

    @collapsed.setter
    def collapsed(self, value: bool) -> None:
        if self._section:
            self._section.collapsed = value

    def collapse(self):
        self.collapsed = True
        self._cancel_ui_tasks()

    def _build(self):
        def build_leading(section: CollapsibleSection) -> None:
            self._build_type_icon()

        with self:
            self._section = CollapsibleSection(
                title=self._model_name,
                # Several robots of the same model only differ by their prim path.
                subtitle=self._prim_path,
                collapsed=True,
                title_color=NOVAColor.TEXT_PRIMARY_CONTRAST,
                build_leading_fn=build_leading,
                on_collapsed_changed=weak_cb(self, "_on_collapsed_changed"),
            )
            with self._section.body:
                self._build_body()

    def _build_type_icon(self):
        # Kinematics are model-based, so any reachable instance can resolve the
        # glyph; the row's target instance is not chosen yet at build time. Prefer
        # a confirmed-reachable instance so the lookup is not fired at a dead host
        # during the is_reachable=True probe window, where it would otherwise waste
        # the full per-call timeout on an icon that can never resolve.
        instance = next(
            (inst for inst in (self._instances or []) if inst.is_reachable),
            None,
        )
        self._type_icon = TypeIcon(instance, self._model_name)

    def _build_body(self):
        # Breathing room between the section header and the first row.
        ui.Spacer(height=8)
        # The instance must be chosen first; the controller picker (and its
        # available pairs) and the rest of the form depend on it.
        self._build_instance_picker()
        ui.Spacer(height=6)
        self._controller_frame = ui.Frame()
        ui.Spacer(height=6)
        self._content_frame = ui.Frame()
        self._rebuild_controller_picker()
        self._rebuild_content()

    def _build_instance_picker(self):
        with ui.HStack(height=24):
            ui.Spacer(width=15)
            ui.Label("Instance", width=_LABEL_WIDTH)
            if not self._instances:
                combo = ui.ComboBox(0, "No reachable instances", style=COMBOBOX_STYLE)
                combo.enabled = False
                ui.Spacer(width=10)
                return
            labels = ["Select an option..."] + [
                inst.display_name for inst in self._instances
            ]
            combo = ui.ComboBox(
                self._selected_instance_idx,
                *labels,
                style=COMBOBOX_STYLE,
                tooltip_fn=lambda: build_tooltip(
                    "Select the NOVA instance to assign this articulation to."
                ),
            )
            self._instance_combo_sub = combo.model.subscribe_item_changed_fn(
                lambda model, _, ws=weakref.ref(self): (
                    ws()._on_instance_changed(model) if ws() else None
                )
            )
            ui.Spacer(width=10)

    def _on_instance_changed(self, model):
        idx = model.get_item_value_model().as_int
        if idx == self._selected_instance_idx:
            return
        self._selected_instance_idx = idx
        # Cells, configs and available pairs all belong to the chosen instance, so
        # reset the downstream selections before refetching.
        self._selected_pair_idx = 0
        self._cells = []
        self._selected_cell_idx = 0
        self._all_types = []
        self._selected_manufacturer_idx = 0
        self._selected_type_idx = 0
        self._auto_resolved_config = None
        self._auto_resolve_pending = False
        self._auto_resolve_attempted = False
        self._compute_available_pairs()
        self._rebuild_controller_picker()
        self._rebuild_content()
        if self._instance is not None:
            self._cells_task = run_coroutine(self._fetch_cells())
            if not self._has_presets:
                self._configs_task = run_coroutine(self._resolve_configuration())

    def _compute_available_pairs(self):
        instance = self._instance
        pairs: list[tuple[NOVAControllerData, NOVAMotionGroupData]] = []
        if instance is None:
            self._available_pairs = []
            return
        for cell in instance.cells or []:
            for controller in cell.controllers or []:
                for mg in controller.motion_groups or []:
                    if self._instances_service.find_connected_motion_group_by(
                        host=instance.host,
                        cell=controller.cell_name,
                        controller=controller.name,
                        motion_group=mg.name,
                    ):
                        continue
                    pairs.append((controller, mg))
        self._available_pairs = pairs

    def _rebuild_controller_picker(self):
        if not self._controller_frame:
            return
        self._controller_combo_sub = None
        self._controller_frame.clear()
        # No controller choices make sense until an instance is selected.
        if self._instance is None:
            return
        with self._controller_frame:
            self._build_controller_picker()

    def _build_controller_picker(self):
        with ui.HStack(height=24):
            ui.Spacer(width=15)
            ui.Label("Controller", width=_LABEL_WIDTH)
            labels = [
                "Select an option...",
                "Create new virtual controller",
            ] + [
                f"{controller.name} ({mg.name})"
                for controller, mg in self._available_pairs
            ]
            combo = ui.ComboBox(
                self._selected_pair_idx,
                *labels,
                style=COMBOBOX_STYLE,
                tooltip_fn=lambda: build_tooltip(
                    "Connect to an existing NOVA controller, or create a new one."
                ),
            )
            self._controller_combo_sub = combo.model.subscribe_item_changed_fn(
                lambda model, _, ws=weakref.ref(self): (
                    ws()._on_controller_changed(model) if ws() else None
                )
            )
            ui.Spacer(width=10)

    def _on_controller_changed(self, model):
        idx = model.get_item_value_model().as_int
        if idx == self._selected_pair_idx:
            return
        self._selected_pair_idx = idx
        self._rebuild_content()

    def _rebuild_content(self):
        if not self._content_frame:
            return
        # The form's cell row is recreated by _build_form; drop the stale handle so
        # a pending cell fetch does not write into a cleared frame.
        self._cell_frame = None
        self._manufacturer_frame = None
        self._type_frame = None
        self._config_frame = None
        self._mg_widget = None
        self._content_frame.clear()
        with self._content_frame:
            # Placeholder selected: show only the combo box until a real choice.
            if self._selected_pair_idx == 0:
                return
            if self._selected_pair_idx == 1:
                self._build_form()
                return
            instance = self._instance
            if instance is None:
                # The controller picker only offers pairs once an instance is
                # selected, so a pair index without one cannot be reached.
                return
            controller, mg = self._available_pairs[self._selected_pair_idx - 2]
            self._mg_widget = MotionGroupWidget(
                instances_service=self._instances_service,
                instance=instance,
                controller=controller,
                motion_group=mg,
                fixed_prim_path=self._prim_path,
                on_connection_changed=self._on_created,
            )

    def _on_collapsed_changed(self, collapsed: bool) -> None:
        # Cells and configs are fetched when an instance is picked (see
        # _on_instance_changed), not on expand, since there is no target instance
        # until the user selects one.
        if not collapsed and self._on_expand:
            self._on_expand(self)

    def _build_form(self):
        with ui.VStack(spacing=4):
            self._form_stack = ui.VStack(spacing=4)
            with self._form_stack:
                with labeled_row("Prim", label_width=_LABEL_WIDTH):
                    ui.Label(
                        self._prim_path,
                        style={"color": NOVAColor.TEXT_PRIMARY.color},
                    )

                with labeled_row("Cell", label_width=_LABEL_WIDTH):
                    self._cell_frame = ui.Frame()

                if not self._has_presets:
                    self._config_frame = ui.Frame()

                with labeled_row("Controller Name", label_width=_LABEL_WIDTH):
                    field = ui.StringField(
                        height=24,
                        style={**FIELD_STYLE, **TOOLTIP_RESET},
                        tooltip_fn=lambda: build_tooltip(
                            "Name for the virtual controller created in NOVA."
                        ),
                    )
                    field.model.set_value(self._controller_name)
                    self._name_field_model = field.model

                # Built manually rather than via labeled_row so the tooltip can
                # live on the label: the checkbox carries flat background/color
                # style keys that would otherwise bleed into the self-drawn
                # build_tooltip popup (see ExternalJointStreamCheckbox).
                with ui.HStack(height=24):
                    ui.Spacer(width=15)
                    ui.Label(
                        "Mounting in NOVA",
                        width=_LABEL_WIDTH,
                        alignment=ui.Alignment.LEFT_CENTER,
                        style=TOOLTIP_RESET,
                        tooltip_fn=lambda: build_tooltip(
                            "When enabled, the robot's mounting pose is "
                            "defined in NOVA for this controller."
                        ),
                    )
                    ui.Spacer()
                    # Wrap the fixed-height checkbox in a VStack with spacers so it
                    # centers vertically against the label.
                    with ui.VStack(width=20):
                        ui.Spacer()
                        checkbox = styled_checkbox(
                            width=20,
                            height=20,
                        )
                        ui.Spacer()
                    checkbox.model.set_value(self._mounting_in_nova)
                    self._mounting_checkbox_model = checkbox.model
                    ui.Spacer(width=10)

                ui.Spacer(height=2)

                with ui.HStack(height=BUTTON_HEIGHT, spacing=0):
                    ui.Spacer()
                    ui.Button(
                        "Cancel",
                        width=0,
                        height=BUTTON_HEIGHT,
                        style={**BUTTON_STYLE, **TOOLTIP_RESET},
                        clicked_fn=lambda _self=self: _self._on_cancel(),
                        tooltip_fn=lambda: build_tooltip(
                            "Discard this controller setup."
                        ),
                    )
                    ui.Spacer(width=8)
                    ui.Button(
                        "Add to NOVA",
                        width=0,
                        height=BUTTON_HEIGHT,
                        clicked_fn=lambda _self=self: _self._on_confirm(),
                        style={**BUTTON_PRIMARY_STYLE, **TOOLTIP_RESET},
                        tooltip_fn=lambda: build_tooltip(
                            "Create a virtual controller for this articulation in NOVA."
                        ),
                    )
                    ui.Spacer(width=10)
                ui.Spacer(height=2)

            self._progress_container = ui.VStack(visible=False, spacing=4)
            with self._progress_container:
                ui.Spacer(height=4)
                # Inset the progress block so its bar lines up with the form
                # labels on the left (15) and the combo boxes on the right (10).
                with ui.HStack(height=0):
                    ui.Spacer(width=15)
                    with ui.VStack(height=0, spacing=4):
                        self._progress.build()
                    ui.Spacer(width=10)
                ui.Spacer(height=4)

            ui.Spacer(height=4)

        self._rebuild_cell_row()
        if not self._has_presets:
            self._rebuild_config_frame()

    def _rebuild_cell_row(self):
        if not self._cell_frame:
            return
        self._cell_combo_sub = None
        self._cell_frame.clear()

        with self._cell_frame:
            if not self._cells:
                combo = ui.ComboBox(0, "Loading...", style=COMBOBOX_STYLE)
                combo.enabled = False
            else:
                idx = min(self._selected_cell_idx, len(self._cells) - 1)
                combo = ui.ComboBox(
                    idx,
                    *self._cells,
                    style=COMBOBOX_STYLE,
                    tooltip_fn=lambda: build_tooltip(
                        "Select the NOVA cell to create the controller in."
                    ),
                )

                def _on_cell_changed(model, _, ws=weakref.ref(self)):
                    obj = ws()
                    if obj is None:
                        return
                    obj._selected_cell_idx = model.get_item_value_model().as_int

                self._cell_combo_sub = combo.model.subscribe_item_changed_fn(
                    _on_cell_changed
                )

    async def _fetch_cells(self):
        instance = self._instance
        # Only started once an instance is selected (see _on_instance_changed).
        if instance is None:
            return
        self._cells = await fetch_cells(instance)
        self._rebuild_cell_row()

    def _manufacturer_options(self) -> dict[str, str]:
        """Display label -> controller-type prefix, derived from the types the
        instance actually offers - a manufacturer NOVA adds later shows up
        here without a code change."""
        return manufacturers_from_controller_types(self._all_types)

    def _available_manufacturers(self) -> list[str]:
        return list(self._manufacturer_options())

    def _filtered_types(self) -> list[str]:
        options = self._manufacturer_options()
        manufacturers = list(options)
        if self._selected_manufacturer_idx <= 0 or not manufacturers:
            return []
        label = manufacturers[
            min(self._selected_manufacturer_idx - 1, len(manufacturers) - 1)
        ]
        prefix = options[label]
        return sorted(
            t for t in self._all_types if t.split("-", 1)[0].lower() == prefix
        )

    async def _resolve_configuration(self):
        """Try the model-name lookup first, falling back to manual combos.

        The manual combos (built by _rebuild_config_frame) only need the
        full type list when the lookup misses - whether because the model
        isn't mapped to a configuration, or because the connected NOVA
        instance predates this endpoint entirely.
        """
        instance = self._instance
        # Only started once an instance is selected (see _on_instance_changed).
        if instance is None:
            return
        self._auto_resolve_pending = True
        config = await fetch_configuration_for_motion_group(instance, self._model_name)
        self._auto_resolve_pending = False
        self._auto_resolve_attempted = True
        if config:
            self._auto_resolved_config = config
        else:
            self._all_types = await fetch_robot_configurations(instance)
        self._rebuild_config_frame()

    def _rebuild_config_frame(self):
        if not self._config_frame:
            return
        self._config_frame.clear()
        if self._auto_resolved_config or not self._auto_resolve_attempted:
            # Resolved automatically (or still resolving/not started yet):
            # stay hidden, same as the existing preset path.
            self._manufacturer_frame = None
            self._type_frame = None
            return
        with self._config_frame:
            # A ui.Frame keeps only its last child, so both rows must live in a
            # shared VStack - building them directly into the frame silently
            # drops the Manufacturer row (leaving the type combo forever empty,
            # since no manufacturer can ever be selected to filter the types).
            with ui.VStack(spacing=4):
                with labeled_row("Manufacturer", label_width=_LABEL_WIDTH):
                    self._manufacturer_frame = ui.Frame()
                with labeled_row("Controller Type", label_width=_LABEL_WIDTH):
                    self._type_frame = ui.Frame()
        self._preselect_from_custom_data()
        self._rebuild_manufacturer_row()
        self._rebuild_type_row()

    def _preselect_from_custom_data(self):
        # Preselect the manufacturer combo from the prim's custom data, and the
        # type combo when the model name normalizes to exactly one offered
        # configuration - so the fallback combos usually need no manual input.
        # Runs only while nothing is selected yet, so it never overrides a
        # user's choice on rebuild.
        if self._selected_manufacturer_idx != 0 or not self._all_types:
            return
        preset_prefix = (self._preset_manufacturer or "").strip().lower()
        if not preset_prefix:
            return
        for index, prefix in enumerate(self._manufacturer_options().values()):
            if prefix == preset_prefix:
                self._selected_manufacturer_idx = index + 1
                break
        else:
            return
        if self._selected_type_idx == 0:
            normalized_model = normalize_name(self._model_name)
            matches = [
                index
                for index, type_str in enumerate(self._filtered_types())
                if normalize_name(type_str) == normalized_model
            ]
            if len(matches) == 1:
                self._selected_type_idx = matches[0] + 1

    def _rebuild_manufacturer_row(self):
        if not self._manufacturer_frame:
            return
        self._manufacturer_combo_sub = None
        self._manufacturer_frame.clear()

        manufacturers = self._available_manufacturers()
        with self._manufacturer_frame:
            if not manufacturers:
                combo = ui.ComboBox(0, "Loading...", style=COMBOBOX_STYLE)
                combo.enabled = False
                return

            items = ["Please select the manufacturer"] + manufacturers
            idx = min(self._selected_manufacturer_idx, len(items) - 1)
            combo = ui.ComboBox(
                idx,
                *items,
                style=COMBOBOX_STYLE,
                tooltip_fn=lambda: build_tooltip("Select the robot manufacturer."),
            )

            def _on_manufacturer_changed(model, _, ws=weakref.ref(self)):
                obj = ws()
                if obj is None:
                    return
                new_idx = model.get_item_value_model().as_int
                if new_idx == obj._selected_manufacturer_idx:
                    return
                obj._selected_manufacturer_idx = new_idx
                obj._selected_type_idx = 0
                obj._rebuild_type_row()

            self._manufacturer_combo_sub = combo.model.subscribe_item_changed_fn(
                _on_manufacturer_changed
            )

    def _rebuild_type_row(self):
        if not self._type_frame:
            return
        self._type_combo_sub = None
        self._type_frame.clear()

        types = self._filtered_types()
        with self._type_frame:
            if not self._all_types:
                combo = ui.ComboBox(0, "Loading...", style=COMBOBOX_STYLE)
                combo.enabled = False
                return

            items = ["Please select the controller type"] + types
            idx = min(self._selected_type_idx, len(items) - 1)
            combo = ui.ComboBox(
                idx,
                *items,
                style=COMBOBOX_STYLE,
                tooltip_fn=lambda: build_tooltip(
                    "Select the controller type to create."
                ),
            )
            # Disabled until a manufacturer is chosen so the user picks in order.
            combo.enabled = bool(types)

            def _on_type_changed(model, _, ws=weakref.ref(self)):
                obj = ws()
                if obj is None:
                    return
                obj._selected_type_idx = model.get_item_value_model().as_int

            self._type_combo_sub = combo.model.subscribe_item_changed_fn(
                _on_type_changed
            )

    def _on_cancel(self):
        # Explicit user cancel, so the create/connect sequence goes too.
        self._cancel_all_tasks()
        self.collapsed = True

    def _on_confirm(self):
        if self._instance is None:
            nm.post_notification(
                "Select an instance first.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return

        if not self._cells:
            nm.post_notification(
                "No cells available yet. Please wait for cells to load.",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return

        if self._name_field_model:
            self._controller_name = self._name_field_model.as_string

        if self._mounting_checkbox_model:
            self._mounting_in_nova = self._mounting_checkbox_model.as_bool

        self._show_progress(True)
        self._progress.show(0.0)
        self._progress.set_hint("Creating controller...")
        self._create_task = run_coroutine(self._do_create())

    def _show_progress(self, show: bool) -> None:
        # Both stacks only exist while the create form is built, so a row that
        # shows an existing controller instead has neither.
        if self._form_stack is not None:
            self._form_stack.visible = not show
        if self._progress_container is not None:
            self._progress_container.visible = show

    def _on_progress(self, value: float, text: str) -> None:
        self._progress.update(value)
        if text:
            self._progress.set_hint(text)

    async def _do_create(self):
        push_ui_busy_changed(True, "Creating virtual controller in NOVA...")
        created = False
        try:
            configuration = self._selected_configuration()
            # _on_confirm refuses to start without a selected instance.
            instance = self._instance
            if configuration is not None and instance is not None:
                manufacturer_str, robot_configuration = configuration
                created = await create_and_connect_virtual_controller(
                    instances_service=self._instances_service,
                    instance=instance,
                    prim=self._prim,
                    cell=self._cells[self._selected_cell_idx],
                    controller_name=self._controller_name,
                    robot_configuration=robot_configuration,
                    manufacturer_str=manufacturer_str,
                    define_mounting=self._mounting_in_nova,
                    on_progress=self._on_progress,
                )
        finally:
            push_ui_busy_changed(False)
            self._show_progress(False)
            self._progress.hide()
        if created and self._on_created:
            self._on_created()

    def _selected_configuration(self) -> Optional[tuple[str, str]]:
        """(manufacturer, robot configuration) from the presets, the automatic
        lookup or the manual combos; None, after a notification, when unresolved."""
        if self._preset_configuration:
            return self._preset_configuration
        if self._auto_resolved_config:
            return self._auto_resolved_config.split("-", 1)[
                0
            ], self._auto_resolved_config
        if self._auto_resolve_pending:
            nm.post_notification(
                "Still resolving robot configuration, please wait...",
                duration=4.0,
                status=nm.NotificationStatus.WARNING,
            )
            return None
        options = self._manufacturer_options()
        manufacturers = list(options)
        types = self._filtered_types()
        if (
            self._selected_manufacturer_idx <= 0
            or self._selected_type_idx <= 0
            or not types
        ):
            nm.post_notification(
                "Select a manufacturer and controller type first.",
                duration=5.0,
                status=nm.NotificationStatus.WARNING,
            )
            return None
        manufacturer_label = manufacturers[
            min(self._selected_manufacturer_idx - 1, len(manufacturers) - 1)
        ]
        robot_configuration = types[min(self._selected_type_idx - 1, len(types) - 1)]
        return options[manufacturer_label], robot_configuration

    def _cancel_ui_tasks(self):
        """Cancel the lookups that only feed this row's widgets.

        Leaves ``_create_task`` running: unrelated events rebuild this row while
        it is in flight, and cancelling it left the virtual controller created
        server-side but the prim unconfigured.
        """
        if self._cells_task is not None:
            self._cells_task.cancel()
            self._cells_task = None
        if self._configs_task is not None:
            self._configs_task.cancel()
            self._configs_task = None

    def _cancel_all_tasks(self):
        """Also abort the create/connect sequence - only on explicit user cancel."""
        self._cancel_ui_tasks()
        if self._create_task is not None:
            self._create_task.cancel()
            self._create_task = None

    def destroy(self):
        # The type icon keeps running its kinematics lookup independently, so
        # cancel it here (not in _cancel_ui_tasks, which runs on mere collapse
        # where the icon must persist in the collapsed header).
        if self._type_icon is not None:
            self._type_icon.destroy()
            self._type_icon = None
        self._instance_combo_sub = None
        self._controller_combo_sub = None
        self._cell_combo_sub = None
        self._manufacturer_combo_sub = None
        self._type_combo_sub = None
        self._mg_widget = None
        self._cancel_ui_tasks()
