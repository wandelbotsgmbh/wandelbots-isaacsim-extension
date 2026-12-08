"""Order and grouping of the Wandelbots NOVA menu."""

from __future__ import annotations

import weakref
from collections.abc import Collection, Iterator

import omni.kit.app
import omni.kit.menu.utils
from omni.kit.menu.utils import MenuLayout

from wandelbots.omni.constants import (
    CONNECTED_INSTANCES_MENU_LABEL,
    EXTENSION_WINDOW_MENU_ROOT,
)

MENU_ROOT = EXTENSION_WINDOW_MENU_ROOT
PREFERENCES_LABEL = "Preferences"
HELP_LABEL = "Help"
MOBILE_ROBOTS_HEADER = "Mobile Robots"
# Registered by wandelbots.gbnavigator under Tools > Wandelbots NOVA. The
# layout moves it here; Kit hides the Tools submenu once it is empty.
GESSBOT_CONTROL_LABEL = "Gessbot Control"
GESSBOT_EXTENSION = "wandelbots.gbnavigator"

# Group header and the items under it, top to bottom. An empty header draws a
# plain separator, None draws none.
MENU_GROUPS: tuple[tuple[str | None, tuple[str, ...]], ...] = (
    (None, (CONNECTED_INSTANCES_MENU_LABEL,)),
    ("Setup", ("Mounting Assistant", "Collider List")),
    ("Teaching & Motion", ("Command Routine Planner", "Ghost Teaching Tool Bar")),
    (
        "Analysis",
        ("Reachability Analysis", "Reachability Envelope", "Motion Group Inspector"),
    ),
    (
        "Import/Export",
        (
            "Dataset Exchange",
            "Collision Setup",
            "Payload Calculator",
            "Animation Recorder",
        ),
    ),
    (MOBILE_ROBOTS_HEADER, (GESSBOT_CONTROL_LABEL,)),
    ("", (PREFERENCES_LABEL, HELP_LABEL)),
)

# Groups whose items another extension registers. Without that extension the
# header would stand over nothing, so the group is left out.
GROUP_EXTENSIONS = {MOBILE_ROBOTS_HEADER: GESSBOT_EXTENSION}

SUBMENU_LABELS = frozenset({HELP_LABEL})


def menu_order(enabled_extensions: Collection[str] = ()) -> list[str]:
    return [name for _, names in _shown_groups(enabled_extensions) for name in names]


def build_menu_layout(
    enabled_extensions: Collection[str] = (), menu_root: str = MENU_ROOT
) -> list[MenuLayout.Menu]:
    """The layout to pass to omni.kit.menu.utils.add_layout.

    Kit puts the listed items first, in this order, whichever extension
    registered them and in whatever order. Items it does not list go below.
    """
    layout_items: list = []
    for header, names in _shown_groups(enabled_extensions):
        if header is not None:
            layout_items.append(MenuLayout.Seperator(header or None))
        for name in names:
            # A submenu listed as an Item would be rebuilt from paths and lose
            # its children; SubMenu just places it.
            layout_type = (
                MenuLayout.SubMenu if name in SUBMENU_LABELS else MenuLayout.Item
            )
            layout_items.append(layout_type(name))
    return [MenuLayout.Menu(menu_root, layout_items)]


def _shown_groups(
    enabled_extensions: Collection[str],
) -> Iterator[tuple[str | None, tuple[str, ...]]]:
    for header, names in MENU_GROUPS:
        required_extension = GROUP_EXTENSIONS.get(header) if header else None
        if required_extension and required_extension not in enabled_extensions:
            continue
        yield header, names


class MenuLayoutRegistration:
    """Keeps the layout registered and in step with the extensions it lists."""

    def __init__(self):
        self._enabled_extensions: set[str] = set()
        self._layout = build_menu_layout()
        omni.kit.menu.utils.add_layout(self._layout)
        manager = omni.kit.app.get_app().get_extension_manager()
        self_ref = weakref.ref(self)
        # Kit calls on_enable right away for an extension that is already on.
        self._hooks = [
            manager.subscribe_to_extension_enable(
                lambda _, name=name: _set_enabled(self_ref, name, True),
                lambda _, name=name: _set_enabled(self_ref, name, False),
                ext_name=name,
                hook_name=f"wandelbots.omni menu layout ({name})",
            )
            for name in set(GROUP_EXTENSIONS.values())
        ]

    def destroy(self) -> None:
        self._hooks = []
        omni.kit.menu.utils.remove_layout(self._layout)

    def set_extension_enabled(self, extension_name: str, enabled: bool) -> None:
        if enabled:
            self._enabled_extensions.add(extension_name)
        else:
            self._enabled_extensions.discard(extension_name)
        omni.kit.menu.utils.remove_layout(self._layout)
        self._layout = build_menu_layout(self._enabled_extensions)
        omni.kit.menu.utils.add_layout(self._layout)
        omni.kit.menu.utils.rebuild_menus()


def _set_enabled(
    registration_ref: weakref.ref[MenuLayoutRegistration],
    extension_name: str,
    enabled: bool,
) -> None:
    registration = registration_ref()
    if registration is not None:
        registration.set_extension_enabled(extension_name, enabled)
