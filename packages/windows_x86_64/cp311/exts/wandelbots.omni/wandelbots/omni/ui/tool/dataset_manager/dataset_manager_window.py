"""Dataset Exchange window: publish the stage's poses, import stored datasets.

Layout and wiring only; the work is done by the services and :class:`DatasetManagerController`.
"""

from __future__ import annotations

from dataclasses import replace

from datetime import datetime
from functools import partial
import asyncio
import weakref
from typing import Any, Callable, Coroutine, Optional

import carb
import omni.kit.actions.core
import omni.usd
import omni.kit.menu.utils
import omni.kit.notification_manager as nm
import omni.ui as ui
from pxr import Usd

from wandelbots_api_client.v2.models import (
    CommandRoutine,
    Dataset,
    GetDatasetResponse,
)
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.core.teaching_datasets import (
    EXPECTED_FAILURES,
    PoseDiff,
    PoseSource,
    PostureResolution,
    PrimFrame,
    within_frames,
)
from wandelbots.omni.ui.base import BaseUIBuilder
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.menu_layout import MENU_ROOT
from wandelbots.omni.constants import EXTENSION_ID
from wandelbots.omni.ui.tool.tabbed_tool_window import (
    add_toggle_menu_item,
    paint_tool_window_ground,
    toggle_action_id,
)
from wandelbots.omni.ui.utils import spawn, weak_cb
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection
from wandelbots.omni.ui.widgets.placeholder_combo import fill_placeholder_combo
from wandelbots.omni.ui.widgets.placeholder_field import placeholder_field
from wandelbots.omni.ui.widgets.segmented_tab_bar import SegmentedTabBar
from wandelbots.omni.ui.wb_theme import (
    BUTTON_HEIGHT,
    BUTTON_PRIMARY_STYLE,
    BUTTON_STYLE,
    COMBOBOX_STYLE,
    FONT_SIZE_LG,
    FONT_SIZE_SM,
    FORM_LABEL_WIDTH,
    SPACING_LG,
    SPACING_MD,
    SPACING_SM,
    TOOLTIP_RESET,
    TOOLTIP_STYLE,
    build_tooltip,
)
from wandelbots.omni.ui.widgets import (
    IconButton,
    PrimPicker,
    PrimPickerDialogProperties,
    inset_box,
)
from wandelbots.omni.ui.widgets.form_row import labeled_row
from wandelbots.omni.ui.widgets.section_divider import section_divider
from wandelbots.omni.ui.widgets.status_line import StatusKind, status_line
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    collect_pose_sources,
    imported_pose_prims,
    store_postures,
)
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    dataset_pose_of_import_path,
    find_import_to_replace,
    frame_anchors_of,
    imported_revision,
    import_dataset,
)
from wandelbots.omni.ui.tool.dataset_manager.merge_dialog import MergeDialog
from wandelbots.omni.ui.tool.dataset_manager.routine_targets import (
    dataset_reader,
    with_routine_targets_as_poses,
)
from wandelbots.omni.ui.tool.dataset_manager.merge_service import (
    apply_merge,
    diff_import,
)
from wandelbots.omni.core.teaching_datasets import Kinematics, slugify
from wandelbots.omni.core.teaching_datasets.slugs import DATASET_PREFIX
from wandelbots.omni.utils.api import get_api_client_from_config
from wandelbots.omni.usd.schema_utils import SchemaUtils
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.ui.tool.dataset_manager.dataset_manager_controller import (
    api_configuration_for,
    DatasetManagerController,
)
from wandelbots.omni.ui.tool.dataset_manager.pose_preview_tree import (
    PosePreviewTree,
    PreviewNode,
    build_local_routine_nodes,
    build_pose_nodes,
    build_routine_nodes,
    build_source_nodes,
    restore_ticks,
    tick_choices,
    walk_nodes,
)

from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    LocalRoutine,
    current_routines,
    imported_routine_configs,
    novaflow_routines_replaced,
    read_stage_routines,
    resolved_routine_warning,
    repoint_stage_routines,
    routine_pose_paths,
    save_imported_routines,
    source_routine_name,
    with_routine_choices,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    record_dataset,
)
from wandelbots.omni.manipulators.utils import get_scene_motion_group_prim_paths

WINDOW_TITLE = "Dataset Exchange"
#: The menu's toggle action; other tools run it to bring the window up.
TOGGLE_ACTION_NAME = "toggle_dataset_exchange_window"

_NEW_DATASET_OPTION = "new dataset"
_SELECT_DATASET = "select dataset"
_NO_VERSION = "--"

#: The window's tabs, in order, with the mode each one selects; worded and drawn
#: like the Collision Setup window's.
_MODE_TABS = (
    ("Export to NOVA", "export"),
    ("Import from NOVA", "import"),
)

#: Height of one section's list area. Two sections plus the form have to fit
#: on screen together, which is what collapsing a section is for.
_TREE_HEIGHT = 220

#: The cards' scrollbar, set rather than left to the theme, so it fits into the
#: window's right inset.
_SCROLLBAR_WIDTH = SPACING_MD

_LOG_COLORS = {
    "info": NOVAColor.TEXT_SECONDARY,
    "warning": NOVAColor.WARNING_MAIN,
    "error": NOVAColor.ERROR_MAIN,
}
#: The Logs card shows this many of the newest entries.
_LOG_LIMIT = 50

NOTHING_TICKED = "Tick a pose, frame or routine to publish."

_IMPORT_WARNING = (
    "Importing and applying a dataset from the Dataset Exchange will overwrite "
    "the poses, frames and command routines of an earlier import!"
)

# Every task started from this window logs under one label.
_spawn = partial(spawn, what="Dataset Exchange task")

# Form rows share the label column and the window's side insets.
_form_row = partial(
    labeled_row,
    label_width=FORM_LABEL_WIDTH,
    left_inset=SPACING_LG,
    right_inset=SPACING_LG,
)

# The window's combos all carry the same themed style.
_fill_combo = partial(fill_placeholder_combo, style=COMBOBOX_STYLE)


def _revision_label(item: Dataset | GetDatasetResponse) -> str:
    """A version as the picker and the notes show it, e.g. ``welding-cell_v2``."""
    return f"{item.dataset}_v{item.revision}"


def routines_left_out(
    routine_names: list[str], dataset: Optional[GetDatasetResponse]
) -> list[str]:
    """The routines the uploaded version holds no command routine of.

    The upload drops a routine it cannot build, for example one whose start pose has no
    joint values, and only logs why.
    """
    stored = {
        routine.name or "" for routine in (dataset.command_routines if dataset else [])
    }
    return [name for name in routine_names if not _is_stored(name, stored)]


def _is_stored(name: str, stored: set[str]) -> bool:
    """A routine with several TCPs is stored as ``name #1``, ``name #2`` and so on."""
    return name in stored or any(
        stored_name.startswith(f"{name} #") for stored_name in stored
    )


def in_ticked_frames(
    sources: list[PoseSource], ticked_frames: set[str]
) -> list[PoseSource]:
    """*sources* with their frames cut down to the ticked ones: a pose or frame
    below a cleared frame is published in the next ticked frame above it, or in
    the world when there is none, at the same place."""
    return [_in_ticked_frames(source, ticked_frames) for source in sources]


def _in_ticked_frames(source: PoseSource, ticked_frames: set[str]) -> PoseSource:
    chain = []
    frame = source.frame_prim
    while frame is not None:
        chain.append(frame.prim_path)
        frame = frame.parent_frame
    if all(path in ticked_frames for path in chain):
        return source
    # An imported pose otherwise keeps the frame chain its dataset stored, cleared
    # frames included; it goes where the stage chain without them puts it instead.
    return replace(
        source,
        frame_prim=within_frames(source.frame_prim, ticked_frames),
        dataset_frame=None,
        dataset_frame_world_pose=None,
        dataset_frame_poses={},
    )


def frames_at(sources: list[PoseSource], prim_paths: set[str]) -> list[PrimFrame]:
    """The frames the stage's poses sit in, or hang below, that stand for *prim_paths*.

    The export tree lists only those frames, so every ticked frame is among them.
    """
    found: dict[str, PrimFrame] = {}
    for source in sources:
        frame = source.frame_prim
        while frame is not None:
            if frame.prim_path in prim_paths:
                found.setdefault(frame.prim_path, frame)
            frame = frame.parent_frame
    return list(found.values())


def routines_missing_poses(
    routines: list[LocalRoutine], offered: set[str], ticked: set[str]
) -> dict[str, list[str]]:
    """The routines that move to *offered* poses not ticked for the upload, with
    those poses.

    The upload would leave those moves out of the routine. A pose that is not on the
    stage is not offered, so it cannot be ticked and does not count.
    """
    missing: dict[str, list[str]] = {}
    for routine in routines:
        paths = sorted((routine_pose_paths(routine.config) & offered) - ticked)
        if paths:
            missing[routine.config.name] = paths
    return missing


def _combo_style(highlighted: bool, muted: bool = False) -> dict:
    """The themed combo; the chosen text in purple for "new dataset", grey for a hint."""
    if highlighted:
        return {**COMBOBOX_STYLE, "color": NOVAColor.PRIMARY_LIGHT.color}
    if muted:
        return {**COMBOBOX_STYLE, "color": NOVAColor.TEXT_DISABLED.color}
    return COMBOBOX_STYLE


class DatasetManagerWindow(BaseUIBuilder):
    # Weak, so a closed window can still be collected.
    _current: "weakref.ReferenceType[DatasetManagerWindow] | None" = None

    def __init__(self) -> None:
        DatasetManagerWindow._current = weakref.ref(self)
        super().__init__(title=WINDOW_TITLE, width=660, height=820)
        self._controller = DatasetManagerController()
        self._mode = "export"  # "export" | "import"
        self._mode_tabs: Optional[SegmentedTabBar] = None
        self._instance_combo_frame: Optional[ui.Frame] = None
        self._cell_combo_frame: Optional[ui.Frame] = None
        self._body_frame: Optional[ui.Frame] = None
        self._cards_scroll_frame: Optional[ui.ScrollingFrame] = None
        self._cards_stack: Optional[ui.VStack] = None
        self._scrolled_card_right_insets: list[ui.Spacer] = []
        self._poses_tree = PosePreviewTree(empty_text="No poses to show.")
        self._routines_tree = PosePreviewTree(empty_text="No command routines to show.")
        self._sections_collapsed = {
            "setup": False,
            "poses": False,
            "routines": False,
            "logs": True,
        }
        #: Each card's count label with the function that fills it.
        self._section_counts: dict[str, tuple[ui.Label, Callable[[], str]]] = {}
        self._search_models = {
            "poses": ui.SimpleStringModel(""),
            "routines": ui.SimpleStringModel(""),
        }
        for key, model in self._search_models.items():
            model.add_value_changed_fn(weak_cb(self, "_on_search_changed", key))
        # The existing dataset a publish adds a version to, read for the routines it
        # carries over; None for a new dataset.
        self._export_target: Optional[GetDatasetResponse] = None
        # The NovaFlow routines the user was told a publish replaces.
        self._novaflow_replace_confirmed: Optional[tuple] = None
        self._export_target_task: Optional[asyncio.Task] = None
        self._export_sources: list[PoseSource] = []
        # The routines stored in the stage, which the export can publish.
        self._local_routines: list[LocalRoutine] = []
        # The routine the export was opened for; the others start cleared.
        self._export_focus: Optional[str] = None
        self._postures: Optional[PostureResolution] = None
        # The import preview, so the ticked part can be imported without a refetch.
        self._import_dataset: Optional[GetDatasetResponse] = None
        # What each preview tree was last built for, and what the user cleared in it
        # for each thing it was built for. Kept apart from the tree, since a refresh
        # can rebuild the tree for something else before its own answer arrives.
        self._tree_owners: dict[str, tuple] = {}
        self._tree_choices: dict[tuple[str, tuple], dict[tuple, bool]] = {}

        # Export state.
        self._dataset_id_model = ui.SimpleStringModel("")
        self._desc_model = ui.SimpleStringModel("")
        self._dataset_id_model.add_value_changed_fn(
            lambda _model, ws=weakref.ref(self): (
                ws()._on_export_form_edited() if ws() else None
            )
        )
        #: What happened in this window, newest last: (time, text, level).
        self._log_entries: list[tuple[str, str, str]] = []
        self._primary_button: Optional[ui.Button] = None
        self._export_target_idx = 0  # 0 == new dataset
        #: The last publish or import as ("success" | "error", text). Shown in place
        #: of the hint until the next change; a success greys the action out until then.
        self._outcome: Optional[tuple[StatusKind, str]] = None

        # Import state.
        self._import_dataset_idx = 0  # 0 == placeholder
        self._import_revision_idx = 0
        # Where an imported hierarchy is rebuilt; the stage selection can fill it in.
        self._parent_model = ui.SimpleStringModel("/World")
        # PrimPicker calls back through a weak proxy, so the picker is kept here.
        self._parent_picker: Optional[PrimPicker] = None
        # Counts the Parent pickers built, so a closed one's late answer is told apart.
        self._parent_picker_count = 0

        self._cells_task: Optional[asyncio.Task] = None
        self._datasets_task: Optional[asyncio.Task] = None
        self._preview_task: Optional[asyncio.Task] = None
        self._posture_task: Optional[asyncio.Task] = None
        self._revisions_task: Optional[asyncio.Task] = None
        self._refresh_task: Optional[asyncio.Task] = None
        self._merge_dialog: Optional[MergeDialog] = None
        self._publishing = False
        self._importing = False
        #: Uploads, imports and merges that are still running.
        self._action_tasks: set[asyncio.Task] = set()

    @property
    def window(self) -> ui.Window:
        return self._window

    @property
    def controller(self) -> DatasetManagerController:
        return self._controller

    @property
    def merge_dialog(self) -> Optional[MergeDialog]:
        return self._merge_dialog

    @property
    def poses_tree(self) -> PosePreviewTree:
        return self._poses_tree

    @property
    def routines_tree(self) -> PosePreviewTree:
        return self._routines_tree

    @property
    def new_dataset_id(self) -> str:
        """The id typed for a dataset that does not exist yet."""
        dataset_id: str = self._dataset_id_model.get_value_as_string()
        return dataset_id

    @new_dataset_id.setter
    def new_dataset_id(self, dataset_id: str) -> None:
        self._dataset_id_model.set_value(dataset_id)

    # -- lifecycle ---------------------------------------------------------

    def _cleanup(self) -> None:
        self._stop_work()
        super()._cleanup()

    def on_window_dismissed(self, is_visible: bool) -> None:
        was_dismissed = self.dismissed
        super().on_window_dismissed(is_visible)
        if not is_visible:
            self._stop_work()
        elif was_dismissed:
            # Work stopped when the window was closed, so its lists and previews may
            # be half read.
            self.refresh_all()
            self.refresh_preview()

    def _stop_work(self) -> None:
        # Requests, uploads, imports and dialogs belong to the open window. Left
        # running they would write to NOVA or the stage after the user closed it,
        # and keep the window alive.
        for task in (
            self._cells_task,
            self._datasets_task,
            self._preview_task,
            self._posture_task,
            self._export_target_task,
            self._revisions_task,
            self._refresh_task,
            *self._action_tasks,
        ):
            if task is not None:
                task.cancel()
        self._action_tasks.clear()
        if self._merge_dialog is not None:
            self._merge_dialog.close()
        self._close_parent_picker()
        self._merge_dialog = None

    def _start_action(self, work: Coroutine[Any, Any, None]) -> asyncio.Task:
        task = _spawn(work)
        self._action_tasks.add(task)
        task.add_done_callback(self._action_tasks.discard)
        return task

    def _on_publish_done(self, _task: asyncio.Task) -> None:
        self._publishing = False

    def _on_import_done(self, _task: asyncio.Task) -> None:
        self._importing = False

    def _start_import_action(self, work: Coroutine[Any, Any, None]) -> None:
        """Run an import or merge; a second click while it runs would import twice."""
        self._importing = True
        # A done callback rather than a finally: a task cancelled before it started
        # never runs its body.
        self._start_action(work).add_done_callback(self._on_import_done)

    def _import_running(self) -> bool:
        if self._importing:
            nm.post_notification(
                "An import is still running.", status=nm.NotificationStatus.WARNING
            )
        return self._importing

    def build_ui(self) -> None:
        if self._window is None:
            raise ValueError("build_ui needs the window setup() creates.")
        self._controller.refresh_instances()
        paint_tool_window_ground(self._window.frame)
        with self._window.frame:
            with ui.VStack(spacing=0, style=TOOLTIP_STYLE):
                ui.Spacer(height=SPACING_SM)
                self._build_mode_tabs()
                ui.Spacer(height=SPACING_MD)
                self._body_frame = ui.Frame()
                self._body_frame.set_build_fn(self._build_body)

        if len(self._controller.instances) == 1:
            self._on_instance_chosen(1)

    def _build_mode_tabs(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=SPACING_LG)
            self._mode_tabs = SegmentedTabBar(
                [label for label, _ in _MODE_TABS],
                on_changed_fn=lambda index: self.set_mode(_MODE_TABS[index][1]),
                selected=self._mode_tab_index(),
            )
            ui.Spacer(width=SPACING_LG)

    def _mode_tab_index(self) -> int:
        return next(
            index for index, (_, mode) in enumerate(_MODE_TABS) if mode == self._mode
        )

    @property
    def highlighted_tab(self) -> str:
        """The label of the tab the bar shows as selected."""
        if self._mode_tabs is None:
            return ""
        return _MODE_TABS[self._mode_tabs.selected][0]

    def _build_general_setup(self) -> None:
        """Instance, cell and what the mode needs, in one card that can be folded away."""

        def body() -> None:
            with _form_row("Instance"):
                self._instance_combo_frame = ui.Frame(width=ui.Fraction(1))
            with _form_row("Cell"):
                self._cell_combo_frame = ui.Frame(width=ui.Fraction(1))
            if self._controller.unsupported_reason:
                status_line(self._controller.unsupported_reason, "error")
            elif self._mode == "export":
                self._build_export_controls()
            else:
                self._build_import_controls()
            self._fill_target_combos()

        def refresh_button() -> None:
            IconButton(
                "refresh.svg",
                tooltip=(
                    "Reload the instances, cells, datasets and versions, and the "
                    "preview. What is selected stays selected."
                ),
                clicked_fn=weak_cb(self, "refresh_all"),
            )

        self._build_card("setup", "General Setup", body, actions=refresh_button)

    def _fill_target_combos(self) -> None:
        """Instance and cell combos, showing what is selected; they are rebuilt with the card."""
        instances = self._controller.instances
        selected_instance = self._controller.selected_instance
        _fill_combo(
            self._instance_combo_frame,
            "Select instance",
            [i.display_name for i in instances],
            self._on_instance_chosen,
            selected=(
                instances.index(selected_instance) + 1
                if selected_instance in instances
                else 0
            ),
        )
        cells = self._controller.cells
        selected_cell = self._controller.selected_cell
        _fill_combo(
            self._cell_combo_frame,
            "Select cell",
            cells,
            self._on_cell_chosen,
            selected=cells.index(selected_cell) + 1 if selected_cell in cells else 0,
        )

    @classmethod
    def current(cls) -> "DatasetManagerWindow | None":
        return cls._current() if cls._current is not None else None

    def setup(self) -> None:
        """Opens as a tab beside the Property panel, where the Command Routine
        Planner opens too; the window is created on its first opening."""
        created = self._window is None
        super().setup()
        if created and self._window is not None:
            self._window.deferred_dock_in(
                "Property", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE
            )

    def export_routine(self, location: str) -> None:
        """Open the export with only the routine stored at *location* ticked."""
        self._export_focus = location
        self.set_mode("export")
        # Read now rather than on the redraw of the body: the ticks must be set when
        # this returns. A later read keeps them.
        self.refresh_preview()

    def set_mode(self, mode: str) -> None:
        """Show the "export" or the "import" tab."""
        if mode == self._mode:
            return
        self._mode = mode
        if self._mode_tabs is not None:
            # A mode set from outside, as the planner's Export does, has to move
            # the highlight too. The bar calls back into here and finds the mode set.
            self._mode_tabs.select(self._mode_tab_index())
        self._clear_outcome()
        # The tab bar restyles itself, and rebuilding its frame from inside its own
        # click callback would destroy the widget that is still handling the click.
        self._rebuild_body()

    # -- body --------------------------------------------------------------

    def _rebuild_body(self) -> None:
        if self._body_frame is not None:
            self._body_frame.rebuild()

    def _build_body(self) -> None:
        # The search fields are rebuilt empty, so drop any stale filter to match.
        for model in self._search_models.values():
            model.set_value("")
        import_empty = (
            self._mode == "import" and self.selected_import_revision() is None
        )
        with ui.VStack(spacing=SPACING_SM):
            self._build_general_setup()
            ui.Spacer(height=SPACING_SM)
            section_divider()
            ui.Spacer(height=SPACING_SM)
            if import_empty and self._outcome is None:
                # Nothing to preview until a dataset is picked above.
                self._build_logs_section()
                ui.Spacer()
            else:
                self._build_heading()
                # The cards scroll; the status and the buttons below stay put, so the
                # action is reachable in a short window instead of clipped off.
                self._build_scrolled_cards(import_empty)
            if self._outcome is None:
                self._build_hint()
            self._build_actions()
            ui.Spacer(height=SPACING_MD)

        # Populate the freshly built preview for the active mode.
        self.refresh_preview()

    def _build_scrolled_cards(self, import_empty: bool) -> None:
        """The cards that scroll, ending where the cards above and below end."""
        self._cards_scroll_frame = ui.ScrollingFrame(
            height=ui.Fraction(1),
            horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
            vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
            style={"scrollbar_size": _SCROLLBAR_WIDTH},
        )
        with self._cards_scroll_frame:
            self._cards_stack = ui.VStack(spacing=SPACING_MD, height=0)
            with self._cards_stack:
                insets = []
                if not import_empty:
                    insets.append(
                        self._build_section(
                            "poses",
                            "Poses",
                            self._poses_tree,
                            "Search for pose, frame...",
                        )
                    )
                    insets.append(
                        self._build_section(
                            "routines",
                            "Command Routines",
                            self._routines_tree,
                            "Search",
                        )
                    )
                insets.append(self._build_logs_section())
        self._scrolled_card_right_insets = insets
        # omni.ui reports no change of the scrollbar itself, only of the sizes.
        fit = weak_cb(self, "_fit_scrolled_card_insets")
        self._cards_scroll_frame.set_computed_content_size_changed_fn(fit)
        self._cards_stack.set_computed_content_size_changed_fn(fit)

    def _fit_scrolled_card_insets(self) -> None:
        """While the scrollbar shows, it takes its width out of the right inset."""
        if self._cards_scroll_frame is None or self._cards_stack is None:
            return
        scrolls = (
            self._cards_stack.computed_height
            > self._cards_scroll_frame.computed_height + 0.5
        )
        inset = SPACING_LG - _SCROLLBAR_WIDTH if scrolls else SPACING_LG
        for spacer in self._scrolled_card_right_insets:
            if abs(spacer.width.value - inset) > 0.5:
                spacer.width = ui.Pixel(inset)

    def _build_heading(self) -> None:
        with ui.HStack(height=0):
            ui.Spacer(width=SPACING_LG)
            ui.Label(
                "Dataset",
                style={
                    "font_size": FONT_SIZE_LG,
                    "color": NOVAColor.TEXT_PRIMARY_CONTRAST.color,
                },
            )

    def _build_hint(self) -> None:
        """Above the buttons: what an import overwrites. A publish needs no hint, its
        button names the new dataset or version."""
        if self._mode != "export" and self.selected_import_revision() is not None:
            status_line(_IMPORT_WARNING, "warning")

    def _build_card(
        self,
        key: str,
        title: str,
        body: Callable[[], None],
        *,
        count: Optional[Callable[[], str]] = None,
        actions: Optional[Callable[[], None]] = None,
    ) -> ui.Spacer:
        """A collapsible card at the window's insets, with an optional count and
        buttons in its header.

        Returns the right inset, which a scrolled card narrows while its scrollbar shows.
        """

        def header(_section, key=key, count=count):
            if count is not None:
                label = ui.Label(
                    count(),
                    width=0,
                    style={
                        "color": NOVAColor.TEXT_SECONDARY.color,
                        "font_size": FONT_SIZE_SM,
                    },
                )
                self._section_counts[key] = (label, count)
                ui.Spacer(width=SPACING_SM)
            if actions is not None:
                actions()

        with ui.HStack(height=0):
            ui.Spacer(width=SPACING_LG)
            section = CollapsibleSection(
                title,
                collapsed=self._sections_collapsed.get(key, False),
                build_header_fn=header,
                on_collapsed_changed=partial(self._on_section_collapsed, key),
            )
            with section.body:
                with ui.VStack(spacing=SPACING_SM):
                    ui.Spacer(height=SPACING_SM)
                    body()
                    ui.Spacer(height=SPACING_SM)
            return ui.Spacer(width=SPACING_LG)

    def _build_section(
        self, key: str, title: str, tree: PosePreviewTree, placeholder: str
    ) -> ui.Spacer:
        """A card with a search field and the tree."""

        def body() -> None:
            with ui.HStack(height=0):
                ui.Spacer(width=SPACING_SM)
                placeholder_field(
                    self._search_models[key], placeholder, icon="search.svg"
                )
                ui.Spacer(width=SPACING_SM)
            # A fixed height, because CollapsibleSection sizes itself to its content
            # and a ScrollingFrame has no content height of its own - left to itself
            # the list collapses to nothing.
            with ui.HStack(height=_TREE_HEIGHT):
                ui.Spacer(width=SPACING_SM)
                with ui.ZStack():
                    inset_box()
                    with ui.ScrollingFrame(
                        horizontal_scrollbar_policy=(
                            ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF
                        ),
                        vertical_scrollbar_policy=(
                            ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED
                        ),
                    ):
                        tree.build()
                ui.Spacer(width=SPACING_SM)

        return self._build_card(key, title, body, count=partial(self._count_text, key))

    def _build_logs_section(self) -> ui.Spacer:
        """What this window did, with times; failures in the error colour."""

        def body() -> None:
            with ui.HStack(height=0):
                ui.Spacer(width=SPACING_SM)
                with ui.ZStack(height=0):
                    inset_box()
                    with ui.HStack(height=0):
                        ui.Spacer(width=SPACING_MD)
                        with ui.VStack(height=0, spacing=SPACING_SM):
                            ui.Spacer(height=SPACING_SM)
                            ui.Label(
                                f"Current time {datetime.now():%H:%M:%S}",
                                style={
                                    "font_size": FONT_SIZE_SM,
                                    "color": NOVAColor.TEXT_DISABLED.color,
                                },
                            )
                            for time, text, level in self._log_entries[-_LOG_LIMIT:]:
                                # One line, elided rather than wrapped: a wrapped label
                                # in a height-0 row is laid out against its unwrapped
                                # height and spills out of the box. The tooltip has it all.
                                ui.Label(
                                    f"{time}  {text}",
                                    elided_text=True,
                                    tooltip_fn=lambda text=text: build_tooltip(text),
                                    style={
                                        "font_size": FONT_SIZE_SM,
                                        "color": _LOG_COLORS[level].color,
                                        **TOOLTIP_RESET,
                                    },
                                )
                            ui.Spacer(height=SPACING_SM)
                        ui.Spacer(width=SPACING_MD)
                ui.Spacer(width=SPACING_SM)

        return self._build_card(
            "logs", "Logs", body, count=lambda: f"{len(self._log_entries)} Logs"
        )

    def _log(self, text: str, level: str = "info") -> None:
        """Add a line to the Logs card and to the Kit log."""
        self._log_entries.append((f"{datetime.now():%H:%M:%S}", text, level))
        if level == "info":
            carb.log_info(f"Dataset Exchange: {text}")
        else:
            carb.log_warn(f"Dataset Exchange: {text}")

    def _count_text(self, key: str) -> str:
        if key == "poses":
            stage = omni.usd.get_context().get_stage()
            unit = (
                f"Unit: {SceneUtils.get_unit_label(stage)}, rad  |  " if stage else ""
            )
            return (
                f"{unit}Frames: {self._poses_tree.count('frame')}, "
                f"Poses: {self._poses_tree.count('pose')}"
            )
        return f"Command Routines: {self._routines_tree.count('routine')}"

    def _update_counts(self) -> None:
        for label, count in self._section_counts.values():
            label.text = count()

    def _on_section_collapsed(self, key: str, collapsed: bool) -> None:
        """Remember the state; the widget redraws itself, so no body rebuild."""
        self._sections_collapsed[key] = collapsed

    def _on_search_changed(self, key: str, model: ui.AbstractValueModel) -> None:
        tree = self._poses_tree if key == "poses" else self._routines_tree
        tree.set_search(model.get_value_as_string())

    # -- actions row -------------------------------------------------------

    def _build_actions(self) -> None:
        """The outcome on the left, Cancel (import only) and the primary action on the right."""
        with ui.HStack(height=0, spacing=SPACING_MD):
            ui.Spacer(width=SPACING_LG)
            if self._outcome is not None:
                kind, text = self._outcome
                status_line(text, kind, inset=False)
            ui.Spacer()
            if self._mode == "import":
                ui.Button(
                    "Cancel",
                    width=0,
                    height=BUTTON_HEIGHT,
                    style=BUTTON_STYLE,
                    enabled=self.selected_import_revision() is not None,
                    clicked_fn=lambda ws=weakref.ref(self): (
                        ws()._on_cancel_import() if ws() else None
                    ),
                )
            self._primary_button = ui.Button(
                self._primary_label(),
                width=0,
                height=BUTTON_HEIGHT,
                style=BUTTON_PRIMARY_STYLE,
                clicked_fn=lambda ws=weakref.ref(self): (
                    ws()._on_primary() if ws() else None
                ),
            )
            ui.Spacer(width=SPACING_LG)
        self._update_primary_button()

    def _primary_label(self) -> str:
        if self._mode == "import":
            return "Import Dataset into Scene"
        target = self.export_target_dataset()
        if target is None:
            return "Publish As New Dataset"
        return f"Publish New Dataset Version (v{target.revision + 1})"

    def _on_primary(self) -> None:
        if self._mode == "export":
            self.publish()
        else:
            self._on_import()

    def _update_primary_button(self) -> None:
        """Enable Publish or Import once everything it needs is chosen, until it ran."""
        if self._primary_button is None:
            return
        target_chosen = self._controller.selected_instance is not None and bool(
            self._controller.selected_cell
        )
        if self._mode == "export":
            ready = target_chosen and (
                self.export_target_dataset() is not None
                or bool(self._typed_dataset_id())
            )
        else:
            # Only the version whose preview has loaded can be imported.
            ready = target_chosen and self._import_dataset is not None
        succeeded = self._outcome is not None and self._outcome[0] == "success"
        self._primary_button.enabled = ready and not succeeded

    # -- export controls ---------------------------------------------------

    def _build_export_controls(self) -> None:
        datasets = self._controller.datasets
        options = [_NEW_DATASET_OPTION] + [d.dataset for d in datasets]
        self._export_target_idx = max(0, min(self._export_target_idx, len(datasets)))
        with _form_row("Dataset ID"):
            combo = ui.ComboBox(
                self._export_target_idx,
                *options,
                style=_combo_style(highlighted=self._export_target_idx == 0),
            )
            combo.model.add_item_changed_fn(
                lambda m, _i, ws=weakref.ref(self): (
                    ws().choose_export_target(m.get_item_value_model().as_int)
                    if ws()
                    else None
                )
            )
        # Publishing into an existing dataset keeps its description.
        if self.export_target_dataset() is None:
            with _form_row("ID"):
                placeholder_field(
                    self._dataset_id_model,
                    "my-new-dataset",
                    tooltip=(
                        "Lower-case letters, digits and dashes. Anything else is "
                        "turned into a dash."
                    ),
                )
            with _form_row("Description"):
                placeholder_field(self._desc_model, "What the dataset is for")

    def choose_export_target(self, idx: int) -> None:
        """Pick the dataset a publish adds a version to; 0 is a new dataset."""
        self._export_target_idx = idx
        self._clear_outcome()
        self._rebuild_body()

    def _on_export_form_edited(self) -> None:
        if self._outcome is not None:
            self._clear_outcome()
            self._rebuild_body()
            return
        self._update_primary_button()

    def export_target_dataset(self) -> Optional[Dataset]:
        """The dataset selected in the export combo, or None for a new one."""
        datasets = self._controller.datasets
        if self._export_target_idx <= 0 or self._export_target_idx > len(datasets):
            return None
        return datasets[self._export_target_idx - 1]

    def _export_dataset_id(self) -> str:
        """The id to publish into: the selected dataset's, or the typed one made valid."""
        target = self.export_target_dataset()
        if target is not None:
            return target.dataset
        return slugify(self._typed_dataset_id(), prefix=DATASET_PREFIX)

    def _typed_dataset_id(self) -> str:
        dataset_id: str = self._dataset_id_model.get_value_as_string().strip()
        return dataset_id

    # -- import controls ---------------------------------------------------

    def _build_import_controls(self) -> None:
        datasets = self._controller.datasets
        options = [_SELECT_DATASET] + [d.dataset for d in datasets]
        self._import_dataset_idx = max(0, min(self._import_dataset_idx, len(datasets)))
        chosen = self._selected_import_dataset() is not None
        with _form_row("Dataset ID"):
            combo = ui.ComboBox(
                self._import_dataset_idx,
                *options,
                style=_combo_style(False, muted=self._import_dataset_idx == 0),
            )
            combo.enabled = bool(datasets)
            combo.model.add_item_changed_fn(
                lambda m, _i, ws=weakref.ref(self): (
                    ws().choose_import_dataset(m.get_item_value_model().as_int)
                    if ws()
                    else None
                )
            )

        if not chosen:
            return
        revisions = self._controller.revisions
        with _form_row("Version"):
            if self._selected_import_dataset() is None or not revisions:
                ui.ComboBox(0, _NO_VERSION, style=COMBOBOX_STYLE).enabled = False
            else:
                self._import_revision_idx = max(
                    0, min(self._import_revision_idx, len(revisions) - 1)
                )
                rcombo = ui.ComboBox(
                    self._import_revision_idx,
                    *[f"v{r.revision}" for r in revisions],
                    style=COMBOBOX_STYLE,
                )
                rcombo.model.add_item_changed_fn(
                    lambda m, _i, ws=weakref.ref(self): (
                        ws().choose_import_revision(m.get_item_value_model().as_int)
                        if ws()
                        else None
                    )
                )

        with _form_row("Parent"):
            self._build_parent_picker()

    def _build_parent_picker(self) -> None:
        # A rebuild while the selection window is open would otherwise leave that
        # window behind with nothing that can close it.
        self._close_parent_picker()
        self._parent_picker_count += 1
        stage = omni.usd.get_context().get_stage()
        path = self._parent_model.get_value_as_string().strip()
        prim = stage.GetPrimAtPath(path) if stage is not None and path else None
        self._parent_picker = PrimPicker(
            stage,
            prim_picked_fn=weak_cb(
                self, "_on_parent_picked", self._parent_picker_count
            ),
            prim=prim if prim and prim.IsValid() else None,
            dialog_properties=PrimPickerDialogProperties(
                title="Select the parent of the import",
                # The import's frames and poses never go into a robot.
                filter_fn=lambda prim: (
                    SchemaUtils.find_parent_motion_group(prim) is None
                ),
            ),
            placeholder="/World",
            placeholder_tooltip=(
                "Where the dataset's frame hierarchy is rebuilt on the stage, /World "
                "when no prim is picked."
            ),
            pick_icon="edit.svg",
        )

    def _close_parent_picker(self) -> None:
        if self._parent_picker is not None:
            self._parent_picker.close()
        self._parent_picker = None

    def pick_import_parent(self) -> None:
        """Open the selection window for the prim the import is rebuilt under."""
        if self._parent_picker is not None:
            self._parent_picker.pick_prim()

    def _on_parent_picked(self, picker_count: int, prim: Optional[Usd.Prim]) -> None:
        # A closed picker answers as if cancelled, after the next one is built; that
        # answer must not clear the parent the user chose.
        if picker_count != self._parent_picker_count or self._parent_picker is None:
            return
        self._parent_model.set_value(prim.GetPath().pathString if prim else "")

    def _import_parent(self) -> str:
        """The prim the hierarchy is built under; ``/World`` when nothing is given."""
        return self._parent_model.get_value_as_string().strip() or "/World"

    def choose_import_dataset(self, idx: int) -> None:
        """Pick the dataset to import from; 0 is none."""
        # A refresh running now would put the dataset it started with back.
        self._cancel_loads(self._refresh_task)
        self._import_dataset_idx = idx
        self._import_revision_idx = 0
        self._clear_outcome()
        self._load_revisions()

    def choose_import_revision(self, idx: int) -> None:
        """Pick the version of the chosen dataset to import."""
        self._import_revision_idx = idx
        self._clear_outcome()
        self._load_import_preview()

    def _on_cancel_import(self) -> None:
        """Back to no dataset selected, as before anything was picked."""
        self._import_dataset_idx = 0
        self._import_revision_idx = 0
        self._controller.revisions = []
        self._import_dataset = None
        self._clear_outcome()
        self._rebuild_body()

    def _selected_import_dataset(self) -> Optional[Dataset]:
        datasets = self._controller.datasets
        if self._import_dataset_idx <= 0 or self._import_dataset_idx > len(datasets):
            return None
        return datasets[self._import_dataset_idx - 1]

    def selected_import_revision(self) -> Optional[Dataset]:
        """The revision item selected for import, or None."""
        revisions = self._controller.revisions
        if self._selected_import_dataset() is None or not revisions:
            return None
        idx = max(0, min(self._import_revision_idx, len(revisions) - 1))
        return revisions[idx]

    # -- preview -----------------------------------------------------------

    def refresh_preview(self) -> None:
        """Read the preview of the active mode again."""
        if self._mode == "export":
            self._load_export_preview()
        else:
            self._load_import_preview()

    def _show_export_trees(self) -> None:
        stage = omni.usd.get_context().get_stage()
        self._show_nodes(
            "poses",
            self._poses_tree,
            build_source_nodes(self._export_sources, self._postures, stage),
            ("export",),
        )
        target = self._export_target
        # A stage routine replaces the dataset's routine of the same name, so only one
        # of the two is offered.
        local_names = set().union(
            *(routine.config.names for routine in self._local_routines)
        )
        carried = [
            routine
            for routine in (target.command_routines if target is not None else [])
            if source_routine_name(routine) not in local_names
        ]
        self._show_nodes(
            "routines",
            self._routines_tree,
            build_local_routine_nodes(self._local_routines, stage)
            + build_routine_nodes(
                carried, target.poses if target is not None else [], stage
            ),
            ("export", target.dataset if target is not None else None),
        )
        # A routine needs the poses it moves to in the same dataset.
        for node in self._routines_tree.roots:
            if isinstance(node.payload, LocalRoutine) and node.check_model is not None:
                node.check_model.add_value_changed_fn(
                    weak_cb(self, "_tick_routine_poses", node.payload)
                )
        self._apply_export_focus()
        self._update_counts()

    def _apply_export_focus(self) -> None:
        """Tick only the focused routine, once its row exists."""
        focus = self._export_focus
        if focus is None:
            return
        rows = [
            node
            for node in self._routines_tree.roots
            if isinstance(node.payload, LocalRoutine)
        ]
        if not any(node.payload.location == focus for node in rows):
            return
        self._export_focus = None
        for node in rows:
            if node.check_model is not None:
                node.check_model.set_value(node.payload.location == focus)

    def _show_nodes(
        self,
        key: str,
        tree: PosePreviewTree,
        nodes: list[PreviewNode],
        owner_parts: tuple,
    ) -> None:
        # The same dataset name in another cell is another dataset.
        instance = self._controller.selected_instance
        owner = (instance.host if instance else None, self._controller.selected_cell)
        owner += owner_parts
        previous = self._tree_owners.get(key)
        if previous is not None:
            self._tree_choices.setdefault((key, previous), {}).update(
                tick_choices(tree.roots)
            )
        restore_ticks(nodes, self._tree_choices.get((key, owner), {}))
        tree.set_nodes(nodes)
        self._tree_owners[key] = owner

    def _load_export_preview(self) -> None:
        try:
            collected = collect_pose_sources()
        except EXPECTED_FAILURES as exc:
            self._export_sources = []
            self._postures = None
            self._show_export_trees()
            self._log(f"Could not read stage poses: {exc}", "error")
            return
        self._export_sources = collected.sources
        self._postures = None
        stage_routines, routine_warnings = read_stage_routines(
            omni.usd.get_context().get_stage()
        )
        self._local_routines = [
            routine for routine in stage_routines if not routine.config.resolved_from
        ]
        routine_warnings += [
            resolved_routine_warning(routine.config)
            for routine in stage_routines
            if routine.config.resolved_from
        ]
        self._show_export_trees()
        self._load_export_target()
        self._set_warnings(collected.warnings + routine_warnings)
        self._resolve_postures(collected.sources, collected.warnings)

    def _load_export_target(self) -> None:
        """Read the dataset a publish adds a version to, for the routines it carries over."""
        if self._export_target_task is not None:
            self._export_target_task.cancel()
        target = self.export_target_dataset()
        self._export_target = None
        if target is None:
            return

        async def _do(name=target.dataset):
            try:
                dataset = await self._controller.get_dataset(name)
            except EXPECTED_FAILURES as exc:
                self._log(f"Could not load the dataset: {exc}", "error")
                return
            selected = self.export_target_dataset()
            if self._mode != "export" or selected is None or selected.dataset != name:
                return  # selection changed meanwhile
            self._export_target = dataset
            self._show_export_trees()

        self._export_target_task = _spawn(_do())

    def _resolve_postures(self, sources: list[PoseSource], warnings: list[str]) -> None:
        """Fill in the kinematic configurations the preview could not know offline.

        Each one is stored on its prim, so the next preview and the publish read it
        from there instead of asking NOVA again.
        """
        if self._posture_task is not None:
            self._posture_task.cancel()
        if (
            self._controller.selected_instance is None
            or not self._controller.selected_cell
        ):
            return
        if not any(source.joint_values for source in sources):
            return

        async def _do():
            try:
                resolution = await self._controller.resolve_postures(sources)
            except (*EXPECTED_FAILURES, ApiException) as exc:
                carb.log_warn(
                    f"Dataset Exchange: kinematic configurations failed: {exc}"
                )
                return
            if self._mode != "export":
                return
            self._export_sources = store_postures(sources, resolution)
            self._postures = resolution
            self._show_export_trees()
            self._set_warnings(warnings + resolution.warnings)

        self._posture_task = _spawn(_do())

    def _load_import_preview(self) -> None:
        sel = self.selected_import_revision()
        self._import_dataset = None
        if sel is None:
            self._show_nodes("poses", self._poses_tree, [], ("import",))
            self._show_nodes("routines", self._routines_tree, [], ("import",))
            self._update_counts()
            return
        self._controller.selected_dataset = sel.dataset
        self._controller.selected_revision = sel.revision
        if self._preview_task is not None:
            self._preview_task.cancel()

        async def _do(name=sel.dataset, revision=sel.revision):
            try:
                dataset = await self._controller.get_dataset(name, revision)
            except EXPECTED_FAILURES as exc:
                self._log(f"Could not load the dataset: {exc}", "error")
                return
            if (
                self._controller.selected_dataset != name
                or self._controller.selected_revision != revision
            ):
                return  # selection changed meanwhile
            self._import_dataset = dataset
            owner = ("import", name, revision)
            stage = omni.usd.get_context().get_stage()
            self._show_nodes(
                "poses",
                self._poses_tree,
                build_pose_nodes(dataset.poses, dataset.frames, stage),
                owner,
            )
            self._show_nodes(
                "routines",
                self._routines_tree,
                build_routine_nodes(dataset.command_routines, dataset.poses, stage),
                owner,
            )
            self._update_counts()
            self._update_primary_button()

        self._preview_task = _spawn(_do())

    def _set_warnings(self, warnings: list[str]) -> None:
        """Preview warnings go to the Kit log; the tree marks the poses they concern."""
        for warning in warnings or []:
            carb.log_warn(f"Dataset Exchange: {warning}")

    # -- selection handlers (instance / cell) ------------------------------

    def refresh_all(self) -> None:
        """Read the instances, cells, datasets, versions and the preview again.

        What is selected stays selected while it still exists.
        """
        self._clear_outcome()
        for task in (
            self._refresh_task,
            self._cells_task,
            self._datasets_task,
            self._revisions_task,
        ):
            if task is not None:
                task.cancel()
        self._refresh_task = _spawn(self._refresh_all())

    async def _refresh_all(self) -> None:
        export_target = self.export_target_dataset()
        import_dataset = self._selected_import_dataset()
        import_revision = self.selected_import_revision()
        await self._refresh_target()
        await self._controller.fetch_datasets()
        self._export_target_idx = self._dataset_position(export_target)
        self._import_dataset_idx = self._dataset_position(import_dataset)
        await self._refresh_revisions(import_revision)
        self._rebuild_body()

    async def _refresh_target(self) -> None:
        """The instance and cell lists again, keeping the selected ones still listed."""
        controller = self._controller
        host = (
            controller.selected_instance.host if controller.selected_instance else None
        )
        cell = controller.selected_cell
        controller.refresh_instances()
        controller.selected_instance = next(
            (instance for instance in controller.instances if instance.host == host),
            None,
        )
        await controller.fetch_cells()
        controller.selected_cell = cell if cell in controller.cells else None

    def _dataset_position(self, dataset: Optional[Dataset]) -> int:
        """The combo index of the dataset with *dataset*'s id; 0 when it is gone."""
        if dataset is None:
            return 0
        return next(
            (
                index + 1
                for index, item in enumerate(self._controller.datasets)
                if item.dataset == dataset.dataset
            ),
            0,
        )

    async def _refresh_revisions(self, selected: Optional[Dataset]) -> None:
        """The versions of the import dataset again. A selected older version stays
        selected; the newest moves on to a version published since."""
        revisions = self._controller.revisions
        was_newest = bool(revisions) and selected is revisions[-1]
        self._controller.revisions = []
        self._import_revision_idx = 0
        dataset = self._selected_import_dataset()
        if dataset is None:
            return
        revisions = await self._controller.fetch_revisions(dataset.dataset)
        self._controller.revisions = revisions
        numbers = [revision.revision for revision in revisions]
        if selected is not None and not was_newest and selected.revision in numbers:
            self._import_revision_idx = numbers.index(selected.revision)
        else:
            self._import_revision_idx = max(0, len(revisions) - 1)

    def _cancel_loads(self, *tasks: Optional[asyncio.Task]) -> None:
        for task in tasks:
            if task is not None:
                task.cancel()

    def _cancel_dataset_loads(self) -> None:
        """Stop the loads that would answer for the cell selected before."""
        self._cancel_loads(
            self._refresh_task,
            self._datasets_task,
            self._revisions_task,
            self._preview_task,
            self._export_target_task,
        )

    def _on_instance_chosen(self, combo_idx: int) -> None:
        self._cancel_dataset_loads()
        self._cancel_loads(self._cells_task)
        self._controller.selected_cell = None
        self._controller.cells = []
        self._reset_datasets()
        _fill_combo(self._cell_combo_frame, "Select cell", [], self._on_cell_chosen)
        if combo_idx <= 0 or combo_idx > len(self._controller.instances):
            self._controller.selected_instance = None
            return
        self._controller.selected_instance = self._controller.instances[combo_idx - 1]
        self._cells_task = _spawn(self._reload_cells())

    async def _reload_cells(self) -> None:
        await self._controller.fetch_cells()
        cell_idx = 1 if len(self._controller.cells) == 1 else 0
        _fill_combo(
            self._cell_combo_frame,
            "Select cell",
            self._controller.cells,
            self._on_cell_chosen,
            selected=cell_idx,
        )
        if cell_idx > 0:
            self._on_cell_chosen(cell_idx)

    def _on_cell_chosen(self, combo_idx: int) -> None:
        self._cancel_dataset_loads()
        self._reset_datasets()
        if combo_idx <= 0 or combo_idx > len(self._controller.cells):
            self._controller.selected_cell = None
            return
        self._controller.selected_cell = self._controller.cells[combo_idx - 1]
        self._datasets_task = _spawn(self._reload_datasets())

    def _load_revisions(self) -> None:
        """Read the versions of the chosen dataset, newest selected.

        The old list goes at once, and an answer that arrives after another dataset
        was picked is dropped: the picker and the import must name the same dataset.
        """
        if self._revisions_task is not None:
            self._revisions_task.cancel()
        self._controller.revisions = []
        self._import_revision_idx = 0
        selected = self._selected_import_dataset()
        if selected is None:
            self._rebuild_body()
            return
        name = selected.dataset
        target = self._controller.current_target()

        async def _load():
            revisions = await self._controller.fetch_revisions(name, target)
            current = self._selected_import_dataset()
            if current is None or current.dataset != name:
                return
            if not (target and target.same_as(self._controller.current_target())):
                return
            self._controller.revisions = revisions
            # An import almost always wants the newest version.
            self._import_revision_idx = max(0, len(revisions) - 1)
            self._rebuild_body()

        self._revisions_task = _spawn(_load())
        self._rebuild_body()

    async def _reload_datasets(self, keep_export_target: bool = False) -> None:
        """Re-read the list; the export target can stay on the dataset just published."""
        target = self.export_target_dataset() if keep_export_target else None
        await self._controller.fetch_datasets()
        self._reset_datasets()
        if target is not None:
            self._export_target_idx = self._dataset_position(target)
            self._rebuild_body()

    def _reset_datasets(self) -> None:
        """Reset dataset selection state and rebuild the body for the new list."""
        self._export_target_idx = 0
        self._import_dataset_idx = 0
        self._import_revision_idx = 0
        self._import_dataset = None
        self._controller.revisions = []
        self._controller.selected_dataset = None
        self._controller.selected_revision = None
        self._controller.preview_poses = []
        self._controller.preview_routines = []
        self._rebuild_body()

    # -- actions -----------------------------------------------------------

    def _finish(self, kind: StatusKind, text: str) -> None:
        """Show the outcome; after a success the dataset cards and the log fold away."""
        self._outcome = (kind, text)
        if kind == "success":
            self._sections_collapsed.update(
                {"poses": True, "routines": True, "logs": True}
            )
        self._rebuild_body()

    def _warn_left_out(self, routine_names: list[str]) -> None:
        names = ", ".join(f"'{name}'" for name in routine_names)
        text = f"Uploaded without the routine {names} - see Logs."
        nm.post_notification(text, status=nm.NotificationStatus.WARNING)
        self._finish("warning", text)

    def _clear_outcome(self) -> None:
        """Forget the last result; after a success the folded dataset cards open again."""
        if self._outcome is not None and self._outcome[0] == "success":
            self._sections_collapsed.update({"poses": False, "routines": False})
        self._outcome = None

    def _fail(self, what: str, exc: Exception) -> None:
        self._log(f"{what} failed: {exc}", "error")
        self._finish("error", f"{what} failed - see Logs.")

    def publish(self) -> None:
        """Publish the ticked poses to the instance and cell selected right now."""
        target = self._controller.current_target()
        if target is None:
            nm.post_notification(
                "Select an instance and cell before publishing.",
                status=nm.NotificationStatus.WARNING,
            )
            return
        if self._publishing:
            nm.post_notification(
                "An upload is still running.", status=nm.NotificationStatus.WARNING
            )
            return
        if self.export_target_dataset() is None and not self._typed_dataset_id():
            nm.post_notification(
                "Give the new dataset an ID.", status=nm.NotificationStatus.WARNING
            )
            return
        description = self._desc_model.get_value_as_string().strip() or None
        dataset = self._export_dataset_id()
        # What is ticked is what gets published, nothing more.
        ticked = {source.prim_path for source in self._poses_tree.ticked("pose")}
        local, kept_routines = self._ticked_routines()
        if self._routines_moved_since_preview(local):
            return
        offered = {
            node.prim_path
            for node in walk_nodes(self._poses_tree.roots)
            if node.kind == "pose" and node.prim_path
        }
        ticked_frames = {
            node.prim_path
            for node in walk_nodes(self._poses_tree.roots)
            if node.kind == "frame" and node.prim_path and node.checked
        }
        if not (ticked or local or kept_routines or ticked_frames):
            nm.post_notification(NOTHING_TICKED, status=nm.NotificationStatus.WARNING)
            return
        dropped_routines = self._unticked_dataset_routines(kept_routines)
        missing = routines_missing_poses(local, offered, ticked)
        if missing:
            self._warn_missing_poses(missing)
            return
        if self._stops_for_novaflow(local):
            return
        is_new = self.export_target_dataset() is None

        async def _do():
            try:
                # An ID that folds to the ID of an existing dataset would publish a
                # new version of that one. The list on screen can be stale,
                # so the server is asked.
                if is_new and await self._controller.dataset_exists(dataset, target):
                    nm.post_notification(
                        f"A dataset with the ID '{dataset}' already exists. "
                        "Pick it as the dataset to add a version, or choose another "
                        "ID.",
                        status=nm.NotificationStatus.WARNING,
                    )
                    return
                # Read the stage again: it may have changed since the preview was built.
                stage = omni.usd.get_context().get_stage()
                collected = collect_pose_sources()
                routines = current_routines(stage, local)
                if len(routines) != len(local):
                    # Renamed or deleted while the upload asked NOVA.
                    self._routines_moved_since_preview(local)
                    return
                in_ticked = in_ticked_frames(collected.sources, ticked_frames)
                sources = with_routine_choices(
                    [s for s in in_ticked if s.prim_path in ticked],
                    [routine.config for routine in routines],
                )
                if any(source.joint_values for source in sources):
                    sources = store_postures(
                        sources,
                        await self._controller.resolve_postures(sources, target),
                    )
                result = await self._controller.publish(
                    sources,
                    dataset=dataset,
                    description=description,
                    drop_routines=dropped_routines,
                    target=target,
                    routine_configs=[routine.config for routine in routines],
                    stage=stage,
                    frame_prims=frames_at(in_ticked, ticked_frames),
                )
                # The list on screen belongs to whatever is selected now, which may be
                # another cell than the one just written.
                if target.same_as(self._controller.current_target()):
                    await self._reload_datasets(keep_export_target=not is_new)
                revision = result.dataset.revision if result.dataset else "?"
                for warning in collected.warnings + result.warnings:
                    self._log(warning, "warning")
                self._log(
                    f"Upload of {dataset}_v{revision} to {target.cell} successful"
                )
                left_out = routines_left_out(
                    [routine.config.name for routine in routines], result.dataset
                )
                if result.dataset is not None:
                    self._record_exported(routines, left_out, result.dataset)
                if left_out:
                    self._warn_left_out(left_out)
                else:
                    self._finish("success", "Upload succeeded!")
            except (*EXPECTED_FAILURES, ApiException) as exc:
                self._fail(f"Upload of {dataset}", exc)

        self._publishing = True
        # A done callback rather than a finally: an upload cancelled before it started
        # never runs its body.
        self._start_action(_do()).add_done_callback(self._on_publish_done)

    def _routines_moved_since_preview(self, ticked: list[LocalRoutine]) -> bool:
        """Whether a ticked routine is no longer where the preview found it, renamed
        or deleted. The preview is read again then, and nothing is uploaded: the
        routine would be left out without a word."""
        current = current_routines(omni.usd.get_context().get_stage(), ticked)
        if len(current) == len(ticked):
            return False
        still_there = {routine.location for routine in current}
        gone = [
            routine.config.name
            for routine in ticked
            if routine.location not in still_there
        ]
        text = (
            f"Routine(s) {', '.join(gone)} changed since the preview was read; "
            "the preview is read again. Check it and upload once more."
        )
        self._log(text, "warning")
        nm.post_notification(text, status=nm.NotificationStatus.WARNING)
        self.refresh_preview()
        return True

    @staticmethod
    def _record_exported(
        local: list[LocalRoutine], left_out: list[str], dataset: GetDatasetResponse
    ) -> None:
        """Note on each exported routine the dataset version it is now part of."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        for routine in local:
            if routine.config.name not in left_out:
                record_dataset(
                    stage, routine.location, dataset.dataset, dataset.revision
                )

    def _stops_for_novaflow(self, local: list[LocalRoutine]) -> bool:
        """Whether to stop this publish because it replaces routines of a NovaFlow
        flow. It stops once; publishing the same again goes ahead."""
        previous = self._export_target
        if previous is None and self.export_target_dataset() is not None:
            # Without the target's routines nothing can be checked, so a target that
            # is still loading or failed to load blocks the publish.
            text = (
                "The dataset is not loaded yet, or it could not be loaded. Wait for "
                "it, or select it again, before publishing."
            )
            self._log(text, "warning")
            nm.post_notification(text, status=nm.NotificationStatus.WARNING)
            return True
        if previous is None:
            return False
        replaced = novaflow_routines_replaced(
            previous.command_routines, [routine.config for routine in local]
        )
        if not replaced:
            return False
        confirmation = (previous.dataset, previous.revision, tuple(replaced))
        if confirmation == self._novaflow_replace_confirmed:
            return False
        self._novaflow_replace_confirmed = confirmation
        names = ", ".join(f"'{name}'" for name in replaced)
        text = (
            f"The stage routine of the same name replaces {names}, which a NovaFlow "
            "flow owns, and NovaFlow loses it. Untick the stage routine to keep "
            "NovaFlow's, or publish again to replace it."
        )
        self._log(text, "warning")
        nm.post_notification(text, status=nm.NotificationStatus.WARNING)
        return True

    def _warn_missing_poses(self, missing: dict[str, list[str]]) -> None:
        for name, paths in missing.items():
            self._log(
                f"Routine '{name}' moves to poses that are not ticked: "
                f"{', '.join(paths)}",
                "warning",
            )
        names = ", ".join(f"'{name}'" for name in missing)
        nm.post_notification(
            f"The routine {names} moves to poses that are not ticked. Tick them or "
            "clear the routine - see Logs.",
            status=nm.NotificationStatus.WARNING,
        )

    def _tick_routine_poses(
        self, routine: LocalRoutine, model: ui.AbstractValueModel
    ) -> None:
        if model.get_value_as_bool():
            self._poses_tree.tick(routine_pose_paths(routine.config))

    def _ticked_routines(self) -> tuple[list[LocalRoutine], set[str]]:
        """The ticked stage routines, and the ticked routines of the dataset.

        A dataset routine that a stage routine of the same name stands in for has no row
        of its own, so it is never kept: the stage routine replaces it when ticked, and
        an unticked stage routine leaves both out.
        """
        included = self._routines_tree.included("routine")
        local = [r for r in included if isinstance(r, LocalRoutine)]
        kept = {r.command_routine for r in included if isinstance(r, CommandRoutine)}
        return local, kept

    def _unticked_dataset_routines(self, kept: set[str]) -> set[str]:
        """The routines of the previewed version that the publish leaves out.

        Only what the user saw can be left out: a routine published since the preview
        is carried over. A routine a stage routine stands in for has no row, so it is
        left out too.
        """
        previewed = self._export_target
        if previewed is None:
            return set()
        return {
            routine.command_routine
            for routine in previewed.command_routines
            if routine.command_routine not in kept
        }

    def _ticked_import(self) -> Optional[GetDatasetResponse]:
        """The previewed dataset cut down to its ticked poses and routines.

        Frames are all kept: a ticked pose needs its frame chain to be placed.
        """
        dataset = self._import_dataset
        if dataset is None:
            return None
        poses = self._poses_tree.included("pose")
        routines = self._routines_tree.included("routine")
        return dataset.model_copy(
            update={"poses": list(poses), "command_routines": list(routines)}
        )

    def _on_import(self) -> None:
        dataset = self._ticked_import()
        if dataset is None:
            nm.post_notification(
                "Select a dataset and version to import first.",
                status=nm.NotificationStatus.WARNING,
            )
            return
        self._run_import(dataset)

    def _run_import(self, dataset: GetDatasetResponse) -> None:
        cell = self._controller.selected_cell
        instance = self._controller.selected_instance
        if cell is None or instance is None or self._import_running():
            return
        parent = self._import_parent()

        async def _do():
            try:
                # An earlier import of the same dataset is merged rather than
                # duplicated: same-named poses and frames are overwritten.
                existing = find_import_to_replace(
                    dataset.dataset, host=instance.host, cell=cell, parent_path=parent
                )
                # A new import rebuilds the whole dataset under the parent. A merge
                # keeps the frames where the earlier import put them.
                anchors = (
                    (frame_anchors_of(existing) or {}) if existing is not None else {}
                )
                config = api_configuration_for(instance)
                label = _revision_label(dataset)
                if existing is not None:
                    self._warn_if_older_than_stage(dataset, existing)
                async with get_api_client_from_config(config) as api_client:
                    prepared, target_warnings = await with_routine_targets_as_poses(
                        dataset, cell=cell, fetch_dataset=dataset_reader(api_client)
                    )
                    for warning in target_warnings:
                        self._log(warning, "warning")
                    kinematics = Kinematics(api_client, cell)
                    if existing is not None:
                        diff = diff_import(prepared, existing, anchors=anchors)
                        self._show_merge_dialog(
                            MergeDialog(
                                revision_label=label,
                                diffs=diff.poses,
                                on_apply=weak_cb(
                                    self, "_apply_merge", prepared, existing, anchors
                                ),
                            )
                        )
                        return
                    result = await import_dataset(
                        prepared,
                        cell=cell,
                        host=instance.host,
                        kinematics=kinematics,
                        root_path=parent,
                        anchors=anchors,
                    )
                for warning in result.warnings:
                    self._log(warning, "warning")
                self._update_routines_of(prepared, result.container_path)
                self._finish_import(label)
            except (*EXPECTED_FAILURES, ApiException) as exc:
                self._fail(f"Import of {_revision_label(dataset)}", exc)

        self._start_import_action(_do())

    def _warn_if_older_than_stage(
        self, dataset: GetDatasetResponse, container_path: str
    ) -> None:
        on_stage = imported_revision(container_path)
        if on_stage is None or dataset.revision >= on_stage:
            return
        self._log(
            f"The stage holds v{on_stage} of {dataset.dataset}: merging "
            f"{_revision_label(dataset)} takes the poses you tick back to the older "
            "version.",
            "warning",
        )

    def _show_merge_dialog(self, dialog: MergeDialog) -> None:
        """Show *dialog* in place of an open one, which would apply an older diff."""
        if self._merge_dialog is not None:
            self._merge_dialog.close()
        self._merge_dialog = dialog
        dialog.show()

    def _update_routines_of(
        self, dataset: GetDatasetResponse, container_path: str
    ) -> None:
        """Add the routines the import brings to the stage, and point the routines
        that used poses of an earlier import of this dataset at the ones placed now.
        """
        stage = omni.usd.get_context().get_stage()
        pose_prims = imported_pose_prims(stage, container_path)
        warnings: list[str] = []
        repointed = repoint_stage_routines(
            stage,
            lambda path: pose_prims.get(
                dataset_pose_of_import_path(path, dataset.dataset) or ""
            ),
            warnings,
        )
        for warning in warnings:
            self._log(warning, "warning")
        if repointed:
            self._log(
                f"Pointed {len(repointed)} routine(s) at the poses of this import."
            )
        self._save_routines_of(dataset, pose_prims, stage)

    def _save_routines_of(
        self,
        dataset: GetDatasetResponse,
        pose_prims: dict[str, str],
        stage: Usd.Stage,
    ) -> None:
        """Add the imported routines to the stage; the Command Routine Planner shows
        them as it notices them."""
        if not dataset.command_routines:
            return
        warnings: list[str] = []
        configs = imported_routine_configs(
            dataset,
            pose_prims,
            get_scene_motion_group_prim_paths(),
            warnings,
        )
        written = save_imported_routines(
            configs, stage, dataset.dataset, warnings, dataset.revision
        )
        for warning in warnings:
            self._log(warning, "warning")
        if written:
            self._log(
                f"Stored {len(written)} routine(s) in the stage; they open in the "
                "Command Routine Planner."
            )

    def _finish_import(self, label: str) -> None:
        """Back to no dataset selected, with the import named as done."""
        self._import_dataset_idx = 0
        self._import_revision_idx = 0
        self._controller.revisions = []
        self._import_dataset = None
        self._log(f"Import of {label} successful")
        self._finish("success", "Import succeeded!")

    def _apply_merge(
        self,
        dataset: GetDatasetResponse,
        container_path: str,
        anchors: dict[str, str],
        accepted: list[PoseDiff],
    ) -> None:
        cell = self._controller.selected_cell
        instance = self._controller.selected_instance
        if cell is None or instance is None or self._import_running():
            return

        async def _do():
            try:
                config = api_configuration_for(instance)
                async with get_api_client_from_config(config) as api_client:
                    result = await apply_merge(
                        dataset,
                        container_path,
                        accepted,
                        kinematics=Kinematics(api_client, cell),
                        anchors=anchors,
                    )
                for warning in result.warnings:
                    self._log(warning, "warning")
                self._log(
                    f"Merged: +{result.added} added, {result.updated} updated, "
                    f"-{result.removed} removed"
                )
                self._update_routines_of(dataset, result.container_path)
                self._finish_import(_revision_label(dataset))
            except (*EXPECTED_FAILURES, ApiException) as exc:
                self._fail(f"Merge of {_revision_label(dataset)}", exc)

        self._start_import_action(_do())


class DatasetManagerSubscription:
    def __init__(self, window: DatasetManagerWindow, menu_subscriptions: list) -> None:
        self.window: Optional[DatasetManagerWindow] = window
        self.menu_subscriptions = menu_subscriptions

    def __del__(self):
        # The extension only drops its subscriptions on shutdown. Without this the
        # window survives a reload under its title, and another tool that looks the
        # window up by that title finds the old one.
        self.destroy()

    def destroy(self) -> None:
        if self.window:
            self.window.close()
            self.window = None
        if self.menu_subscriptions:
            omni.kit.menu.utils.remove_menu_items(self.menu_subscriptions, MENU_ROOT)
            self.menu_subscriptions = []


def show_dataset_exchange_window() -> None:
    """Bring the window up from another tool.

    The window is built on its first toggle, so before that there is no
    ui.Window to show; the registered toggle action builds and shows it.
    """
    window = ui.Workspace.get_window(WINDOW_TITLE)
    if window is not None:
        window.visible = True
        window.focus()
        return
    action = omni.kit.actions.core.get_action_registry().get_action(
        EXTENSION_ID, toggle_action_id(WINDOW_TITLE, TOGGLE_ACTION_NAME)
    )
    if action is None:
        carb.log_warn("Dataset Exchange window is not registered.")
        return
    action.execute()


def export_routine_with_dataset_exchange(location: str) -> None:
    """Bring the window up on the export tab with the routine stored at *location*."""
    show_dataset_exchange_window()
    window = DatasetManagerWindow.current()
    if window is not None:
        window.export_routine(location)


def register_dataset_manager_window():
    pose_window = DatasetManagerWindow()

    def toggle_visibility():
        if pose_window.window is None:
            pose_window.setup()
            pose_window.build_ui()
        else:
            pose_window.window.visible = not pose_window.window.visible

    def _is_visible(window_ref=weakref.ref(pose_window)):
        win = window_ref()
        return win.is_visible if win else False

    return DatasetManagerSubscription(
        window=pose_window,
        menu_subscriptions=add_toggle_menu_item(
            WINDOW_TITLE,
            TOGGLE_ACTION_NAME,
            toggle_visibility,
            _is_visible,
        ),
    )
