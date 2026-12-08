"""Mounting Assistant tool package."""

from __future__ import annotations

import weakref
from dataclasses import dataclass
from typing import Callable

import omni.kit.menu.utils

from wandelbots.omni.ui.menu_layout import MENU_ROOT
from wandelbots.omni.ui.tool.mounting_assistant.mounting_assistant_window import (
    MountingAssistantWindow,
)
from wandelbots.omni.ui.tool.tabbed_tool_window import add_toggle_menu_item


@dataclass
class MountingAssistantWindowSubscription:
    mounting_assistant_window: MountingAssistantWindow | None = None
    menu_subscriptions: list | None = None

    def __del__(self):
        if self.mounting_assistant_window:
            self.mounting_assistant_window.destroy()
            self.mounting_assistant_window = None
        if self.menu_subscriptions:
            omni.kit.menu.utils.remove_menu_items(self.menu_subscriptions, MENU_ROOT)


def register_mounting_assistant_window() -> MountingAssistantWindowSubscription:
    window = MountingAssistantWindow()

    def toggle_visibility():
        window.window.visible = not window.window.visible

    def _is_visible(
        window_ref: Callable[[], MountingAssistantWindow | None] = weakref.ref(window),
    ) -> bool:
        current_window = window_ref()
        return current_window.window.visible if current_window else False

    return MountingAssistantWindowSubscription(
        window,
        add_toggle_menu_item(
            "Mounting Assistant", "toggle", toggle_visibility, _is_visible
        ),
    )


__all__ = ["register_mounting_assistant_window"]
