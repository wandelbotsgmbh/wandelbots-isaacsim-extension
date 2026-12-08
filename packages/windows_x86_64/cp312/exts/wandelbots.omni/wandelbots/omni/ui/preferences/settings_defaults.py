"""Writing the extension's setting defaults into carb at startup.

A setting that no tool has saved yet does not exist in carb, and the
preferences page can only list what is there - so on a fresh install most of
the extension's settings would be missing from it until the user had opened
each tool once.

``set_default_*`` writes a value only where there is none, so this changes
nothing for anyone who has already configured something. The values are
imported from the code that owns them rather than repeated here; a second copy
would drift the moment one of them changed.
"""

from __future__ import annotations

import carb.settings

from wandelbots.omni.ui.colors import float_array_to_hex


def register_setting_defaults() -> None:
    """Materialize every setting the preferences page should be able to show."""
    settings = carb.settings.get_settings()
    _register_ghost_teaching(settings)
    _register_overlay_colors(settings)
    _register_safety_colors(settings)
    _register_joint_labels(settings)
    _register_zone_display(settings)
    _register_motion_profile(settings)
    _register_diagnostics(settings)
    _remove_retired_settings(settings)


def _register_ghost_teaching(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.ui.tool.ghost_teaching.widgets.ghost_teaching_settings_window import (
        CARB_MAX_JOINT_CONFIGS,
        CARB_MOTION_COMMAND,
        CARB_OPEN_WITH_GHOST_OBJECT,
        CARB_OVERLAY_COLOR,
        CARB_OVERLAY_VISIBLE,
        CARB_SELECT_GHOST_OBJECT_IN_SCENE,
        CARB_STAY_OPEN,
        SettingsModel,
    )

    defaults = SettingsModel()
    settings.set_default_bool(CARB_STAY_OPEN, defaults.stay_open)
    settings.set_default_bool(
        CARB_OPEN_WITH_GHOST_OBJECT, defaults.open_with_ghost_object
    )
    settings.set_default_bool(
        CARB_SELECT_GHOST_OBJECT_IN_SCENE, defaults.select_ghost_object_in_scene
    )
    settings.set_default_string(CARB_MOTION_COMMAND, defaults.motion_command)
    settings.set_default_bool(CARB_OVERLAY_VISIBLE, defaults.overlay_visible)
    settings.set_default_string(CARB_OVERLAY_COLOR, defaults.overlay_color)
    settings.set_default_int(CARB_MAX_JOINT_CONFIGS, defaults.max_joint_configs)


def _register_overlay_colors(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.ui.overlay.collision_world.utils import (
        CARB_OVERLAY_COLOR as COLLISION_OVERLAY_COLOR,
        DEFAULT_OVERLAY_COLOR as COLLISION_DEFAULT,
    )
    from wandelbots.omni.ui.tool.mounting_assistant.mounting_assistant_window import (
        CARB_MOUNTING_OVERLAY_COLOR,
        DEFAULT_OVERLAY_COLOR as MOUNTING_DEFAULT,
    )
    from wandelbots.omni.ui.tool.reachability.reachability_window import (
        CARB_REACHABILITY_PREVIEW_COLOR,
        DEFAULT_PREVIEW_COLOR as REACHABILITY_DEFAULT,
    )

    settings.set_default_string(COLLISION_OVERLAY_COLOR, COLLISION_DEFAULT)
    # These two keep a float array in code and a hex string in carb, so the
    # default has to be written the way their own save path writes it.
    settings.set_default_string(
        CARB_MOUNTING_OVERLAY_COLOR, float_array_to_hex(list(MOUNTING_DEFAULT))
    )
    settings.set_default_string(
        CARB_REACHABILITY_PREVIEW_COLOR, float_array_to_hex(list(REACHABILITY_DEFAULT))
    )


def _register_safety_colors(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.visualization.overlay_colors import OVERLAY_COLORS

    for color in OVERLAY_COLORS:
        default = float_array_to_hex([*color.default.rgb, 1.0])
        stored = settings.get_as_string(color.setting_path) or ""
        if stored[:7].upper() in color.earlier_defaults:
            settings.set_string(color.setting_path, default)
        settings.set_default_string(color.setting_path, default)


def _register_joint_labels(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.visualization.joint_limits import JOINT_LABELS_SETTING

    settings.set_default_bool(JOINT_LABELS_SETTING, False)


def _register_zone_display(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.visualization.zone_display import (
        ZONE_DISPLAY_SETTING,
        ZoneDisplay,
    )

    settings.set_default_string(ZONE_DISPLAY_SETTING, ZoneDisplay.SOLID.value)


def _register_motion_profile(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.ui.tool.command_routine_planner.widgets.motion_profile_panel import (
        CARB_PLOT_HEIGHT,
        DEFAULT_PLOT_HEIGHT,
    )

    settings.set_default_int(CARB_PLOT_HEIGHT, DEFAULT_PLOT_HEIGHT)


# Settings an earlier version of the extension wrote and nothing reads any more.
# A saved one stays in the user's settings file and would keep showing on the
# Preferences page with a color picker that changes nothing.
_RETIRED_SETTINGS = ("/persistent/exts/wandelbots.omni/joint_limits/blocked_color",)


def _remove_retired_settings(settings: carb.settings.ISettings) -> None:
    for path in _RETIRED_SETTINGS:
        settings.destroy_item(path)


def _register_diagnostics(settings: carb.settings.ISettings) -> None:
    from wandelbots.omni.ui.tool.animation_recorder.mdl_to_usd_preview import (
        CARB_DEBUG_DUMP,
    )

    settings.set_default_bool(CARB_DEBUG_DUMP, False)
