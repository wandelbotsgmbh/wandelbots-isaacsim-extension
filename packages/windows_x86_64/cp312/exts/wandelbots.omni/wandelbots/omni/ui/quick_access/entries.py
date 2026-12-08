"""What quick access can run: the main menu bar and the Stage context menus."""

from __future__ import annotations

import re
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from functools import partial

import carb
import omni.kit.actions.core
import omni.kit.context_menu
import omni.kit.notification_manager as notification_manager
import omni.ui as ui
import omni.usd

PATH_SEPARATOR = " > "
# Kit builds the Stage window's Create and Add submenus from these indices,
# always for the empty extension id.
CONTEXT_MENU_ROOTS = {"CREATE": "Create", "ADD": "Add"}

_NON_ASCII = re.compile(r"[^\x00-\x7F]+")


@dataclass(frozen=True)
class QuickAccessEntry:
    path: tuple[str, ...]
    run: Callable[[], None]

    @property
    def root(self) -> str:
        return self.path[0]

    @property
    def name(self) -> str:
        return self.path[-1]

    @property
    def path_text(self) -> str:
        return PATH_SEPARATOR.join(self.path)


def clean_menu_text(text: str) -> str:
    # Menu labels start with glyph characters from the icon font.
    return _NON_ASCII.sub(" ", text).strip()


def collect_menu_bar_entries(menu_bar: ui.Widget) -> list[QuickAccessEntry]:
    """Every enabled, visible item of the menu bar that has a trigger."""
    return list(_walk_menu(menu_bar, ()))


def _walk_menu(menu: ui.Widget, prefix: tuple[str, ...]) -> Iterator[QuickAccessEntry]:
    for child in ui.Inspector.get_children(menu):
        if not isinstance(child, (ui.Menu, ui.MenuItem)):
            continue
        if not child.visible or not child.enabled:
            continue
        name = clean_menu_text(child.text)
        if not name:
            continue
        path = (*prefix, name)
        children = list(_walk_menu(child, path)) if isinstance(child, ui.Menu) else []
        if children:
            yield from children
        elif child.has_triggered_fn():
            yield QuickAccessEntry(path, child.call_triggered_fn)


def collect_context_menu_entries() -> list[QuickAccessEntry]:
    """Entries other extensions registered into the Stage Create and Add menus."""
    entries: list[QuickAccessEntry] = []
    for index, root in CONTEXT_MENU_ROOTS.items():
        menu_dicts = omni.kit.context_menu.get_menu_dict(index, "")
        entries.extend(_flatten_context_menu(menu_dicts, (root,)))
    return entries


def _flatten_context_menu(
    menu_entries: list, prefix: tuple[str, ...]
) -> Iterator[QuickAccessEntry]:
    for entry in menu_entries:
        if isinstance(entry, list):
            yield from _flatten_context_menu(entry, prefix)
            continue
        if not isinstance(entry, dict) or "populate_fn" in entry:
            continue
        name = entry.get("name")
        if isinstance(name, dict):
            for group, children in name.items():
                yield from _flatten_context_menu(children, (*prefix, group))
            continue
        if not isinstance(name, str) or not name or name.endswith("/"):
            continue
        if not entry.get("onclick_fn") and not entry.get("onclick_action"):
            continue
        # Property-window Add entries name their submenu inline: "Group/Item".
        path = (*prefix, *name.split("/"))
        yield QuickAccessEntry(path, partial(run_context_menu_entry, entry))


def run_context_menu_entry(entry: dict) -> None:
    """Run the entry the way a click in the Stage context menu would."""
    objects = selection_objects()
    if not _passes(entry, "show_fn", objects) or not _passes(
        entry, "enabled_fn", objects
    ):
        notification_manager.post_notification(
            f"{entry['name']} is not available for the current selection",
            status=notification_manager.NotificationStatus.WARNING,
        )
        return
    if entry.get("onclick_fn"):
        entry["onclick_fn"](objects)
        return
    extension_id, action_id = entry["onclick_action"]
    action = omni.kit.actions.core.get_action_registry().get_action(
        extension_id, action_id
    )
    if action is None:
        carb.log_warn(f"Action {extension_id}:{action_id} is not registered")
        return
    parameters = {key: objects[key] for key in action.parameters if key in objects}
    omni.kit.actions.core.execute_action(extension_id, action_id, **parameters)


def selection_objects() -> dict:
    """The payload a context-menu callback expects: stage plus selected prims."""
    context = omni.usd.get_context()
    stage = context.get_stage()
    objects = {"stage": stage, "usd_context_name": context.get_name()}
    if stage is None:
        return objects
    selected_paths = context.get_selection().get_selected_prim_paths()
    prims = [stage.GetPrimAtPath(path) for path in selected_paths]
    prims = [prim for prim in prims if prim.IsValid()]
    if prims:
        objects["prim_list"] = prims
        objects["prim"] = prims[0]
    return objects


def _passes(entry: dict, key: str, objects: dict) -> bool:
    checks = entry.get(key)
    if checks is None:
        return True
    if not isinstance(checks, list):
        checks = [checks]
    return all(check(objects) for check in checks)
