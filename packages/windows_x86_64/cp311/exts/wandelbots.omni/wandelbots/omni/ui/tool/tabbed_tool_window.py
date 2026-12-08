"""Shared shell of the tool windows that export to and load from NOVA: a
segmented tab bar over pages that are built once, plus the menu entry."""

from __future__ import annotations

import weakref
from dataclasses import dataclass
from typing import Callable, Protocol, Sequence

import omni.kit.actions.core
import omni.kit.menu.utils
import omni.ui as ui

from wandelbots.omni.constants import EXTENSION_ID
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.menu_layout import MENU_ROOT
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.ui.wb_theme import SECTION_GAP, SPACING_MD, SPACING_SM
from wandelbots.omni.ui.widgets.segmented_tab_bar import SegmentedTabBar


def paint_tool_window_ground(frame: ui.Frame) -> None:
    """Give a tool window the shared ground colour.

    Styled through a type name override, because a flat background_color
    cascades into every descendant and overrides the scoped Button styles the
    tab bar depends on.
    """
    frame.style_type_name_override = "RootFrame"
    frame.style = {"RootFrame": {"background_color": NOVAColor.LAYER_BASE.color}}


class ToolWindow(Protocol):
    """A tool window may also define ``destroy()``; the subscription calls it
    when it is dropped, so what the window keeps outside its frame (a shared
    service, a viewport overlay) goes with it."""

    window: ui.Window


class ToolForm(Protocol):
    def refresh_instances(self) -> None: ...


@dataclass(frozen=True)
class TabPage:
    label: str
    # Builds the page into the enclosing layout and returns its form, whose
    # instance list is refreshed every time the window is shown.
    build_fn: Callable[[], ToolForm]


class TabbedToolWindow:
    def __init__(
        self, title: str, pages: Sequence[TabPage], width: int = 400, height: int = 300
    ):
        self.window = ui.Window(title, width=width, height=height)
        self.window.set_visibility_changed_fn(
            lambda visible, weak_self=weakref.proxy(self): (
                weak_self._on_visibility_changed(visible)
            )
        )
        self.window.visible = False
        self.window.deferred_dock_in("Property", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE)

        self._pages = list(pages)
        self._tab_bar: SegmentedTabBar | None = None
        self._page_stacks: list[ui.VStack] = []
        self.forms: list[ToolForm] = []
        self._build_ui()

    def select_tab(self, index: int) -> None:
        if self._tab_bar is None:
            return
        self._tab_bar.select(index)

    def is_page_visible(self, index: int) -> bool:
        return bool(self._page_stacks[index].visible)

    def _build_ui(self):
        self.window.frame.clear()
        paint_tool_window_ground(self.window.frame)
        with self.window.frame:
            with ui.ScrollingFrame(
                vertical_scroll_bar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                width=ui.Percent(100),
                height=ui.Percent(100),
            ):
                # The tab bar sits inside the scroll container so it shares the
                # right edge of the section cards below; outside it would
                # misalign by the scrollbar gutter.
                with ui.HStack():
                    ui.Spacer(width=SPACING_MD)
                    with ui.VStack(spacing=0):
                        ui.Spacer(height=SPACING_SM)
                        with ui.HStack(height=0):
                            self._tab_bar = SegmentedTabBar(
                                labels=[page.label for page in self._pages],
                                on_changed_fn=weak_cb(self, "_show_page"),
                                selected=0,
                            )
                        ui.Spacer(height=SPACING_MD)
                        # The pages are built once and switched by visibility.
                        # Rebuilding on a tab switch would re-issue the forms'
                        # instance fetches and drop the entered values.
                        with ui.VStack():
                            for page in self._pages:
                                stack = ui.VStack(spacing=SECTION_GAP, height=0)
                                with stack:
                                    self.forms.append(page.build_fn())
                                self._page_stacks.append(stack)
                    ui.Spacer(width=SPACING_MD)
        self._show_page(0)

    def _show_page(self, index: int) -> None:
        for page_index, stack in enumerate(self._page_stacks):
            stack.visible = page_index == index

    def _on_visibility_changed(self, visible: bool) -> None:
        omni.kit.menu.utils.refresh_menu_items(MENU_ROOT)
        if not visible:
            return
        # The forms fetch their instance lists once at construction, so a
        # re-fetch on every open picks up instances added since then.
        for form in self.forms:
            form.refresh_instances()


@dataclass
class ToolWindowSubscription:
    tool_window: ToolWindow | None = None
    menu_subscriptions: list | None = None

    def __del__(self):
        # Hide the window explicitly, the docking causes issues on deletion.
        if self.tool_window:
            self.tool_window.window.visible = False
            destroy = getattr(self.tool_window, "destroy", None)
            if callable(destroy):
                destroy()
        # Dropping the menu items is not enough, they have to be removed.
        if self.menu_subscriptions:
            omni.kit.menu.utils.remove_menu_items(self.menu_subscriptions, MENU_ROOT)


def toggle_action_id(name: str, action_name: str) -> str:
    """The id a window's toggle action is registered under, for another tool to run it."""
    return f"{EXTENSION_ID}_{name}_{action_name}"


def add_toggle_menu_item(
    name: str,
    action_name: str,
    toggle: Callable[[], None],
    is_visible: Callable[[], bool],
) -> list:
    """Register a toggle action and its ticked item in the Wandelbots NOVA menu.

    Returns the menu subscriptions; pass them to remove_menu_items with
    MENU_ROOT when the window goes away.
    """
    action_unique = toggle_action_id(name, action_name)
    action_registry = omni.kit.actions.core.get_action_registry()
    action_registry.deregister_action(EXTENSION_ID, action_unique)
    action_registry.register_action(
        EXTENSION_ID,
        action_unique,
        toggle,
        display_name=name,
        tag="MenuItem",
    )
    item = omni.kit.menu.utils.MenuItemDescription(
        name=name,
        onclick_action=(EXTENSION_ID, action_unique),
        ticked_fn=is_visible,
    )
    subscriptions: list = omni.kit.menu.utils.add_menu_items([item], MENU_ROOT)
    return subscriptions


def register_tool_window(
    tool_window: ToolWindow, name: str, action_name: str
) -> ToolWindowSubscription:
    """Add the window to the Wandelbots NOVA menu with a toggle action."""

    def toggle_visibility():
        tool_window.window.visible = not tool_window.window.visible

    def _is_visible(
        window_ref: Callable[[], ToolWindow | None] = weakref.ref(tool_window),
    ) -> bool:
        current_window = window_ref()
        return current_window.window.visible if current_window else False

    return ToolWindowSubscription(
        tool_window,
        add_toggle_menu_item(name, action_name, toggle_visibility, _is_visible),
    )
