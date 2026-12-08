"""Typed event bus for a single command routine planner skill instance."""

from __future__ import annotations

from dataclasses import dataclass, field

from wandelbots.omni.ui.signal import Signal


@dataclass
class CommandRoutinePlannerEvents:
    # Robot setup
    motion_group_changed: Signal = field(default_factory=Signal)
    tcp_changed: Signal = field(default_factory=Signal)
    collision_setup_changed: Signal = field(default_factory=Signal)
    payload_changed: Signal = field(default_factory=Signal)

    # Settings
    setting_changed: Signal = field(default_factory=Signal)

    # Button actions
    plan_requested: Signal = field(default_factory=Signal)

    # Per-row navigation
    go_to_requested: Signal = field(default_factory=Signal)

    # Pose list
    pose_added: Signal = field(default_factory=Signal)
    pose_removed: Signal = field(default_factory=Signal)
    poses_reordered: Signal = field(default_factory=Signal)
    motion_type_changed: Signal = field(default_factory=Signal)

    # Delegate inline actions
    inline_config_changed: Signal = field(default_factory=Signal)
    pose_settings_clicked: Signal = field(default_factory=Signal)
    command_settings_clicked: Signal = field(default_factory=Signal)
    command_add_requested: Signal = field(default_factory=Signal)

    # IK
    ik_progress: Signal = field(default_factory=Signal)
    ik_complete: Signal = field(default_factory=Signal)
    reachability_complete: Signal = field(default_factory=Signal)

    # Planning
    plan_complete: Signal = field(default_factory=Signal)
    plan_invalidated: Signal = field(default_factory=Signal)

    def clear_all(self) -> None:
        for signal in self.__dict__.values():
            if isinstance(signal, Signal):
                signal.clear()
