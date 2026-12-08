from typing import Callable, Optional

import omni.ui as ui
from pxr import Usd
import wandelbots_api_client.v2 as wb

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.utils.kinematics import (
    InverseKinematicsResult,
    find_preferred_configuration_index,
    padded_kinematic_configurations,
    solution_label,
)
from wandelbots.omni.utils.teaching import GhostObjectUtils


class JointConfigSelector:
    """Dropdown for choosing one of the available IK joint configurations.

    Args:
        ghost_object_prim: The USD prim whose IK configs are being displayed.
        initial_joint_configs: Available joint configurations (each a list of joint values).
        initial_joint_limits: Joint limits used for the +/- sign fallback labels.
        initial_kinematic_configurations: NOVA kinematic configurations parallel to
            *initial_joint_configs*; None entries fall back to the sign labels.
        joint_config_changed_fn: Called with the selected index when the user picks a config.
        write_to_prim: If True (default), persist the selection as ``preferredJointValues``
            and ``preferredKinematicConfiguration`` on the prim. Set to False when the
            selection is managed externally (e.g. the command routine planner stores it per-pose
            so the same prim can have independent selections).
        selected_index: Initial combo box selection when *write_to_prim* is False.
            Ignored when *write_to_prim* is True (the index is read from the prim instead).
    """

    def __init__(
        self,
        ghost_object_prim: Usd.Prim,
        initial_joint_configs: list[list[float]],
        initial_joint_limits: list[tuple[float, float]] | None = None,
        joint_config_changed_fn: Optional[Callable[[int], None]] = None,
        write_to_prim: bool = True,
        selected_index: int | None = None,
        initial_kinematic_configurations: (
            list[wb.models.KinematicConfiguration | None] | None
        ) = None,
    ):
        self._ghost_object_prim = ghost_object_prim
        self._joint_config_changed_fn = joint_config_changed_fn
        self._joint_configs: list[list[float]] = list(initial_joint_configs)
        self._joint_limits: list[tuple[float, float]] = list(initial_joint_limits or [])
        self._kinematic_configurations = padded_kinematic_configurations(
            initial_kinematic_configurations, len(self._joint_configs)
        )
        self._write_to_prim = write_to_prim
        self._selected_index = selected_index
        self._frame = ui.Frame(width=ui.Fraction(1))
        self._combo_sub = None

        self._build_ui()

    def update_joint_configs(self, ik_result: InverseKinematicsResult) -> None:
        self._joint_configs = list(ik_result.joint_configs)
        self._joint_limits = list(ik_result.joint_limits)
        self._kinematic_configurations = padded_kinematic_configurations(
            ik_result.kinematic_configurations, len(self._joint_configs)
        )
        self._build_ui()

    def set_loading(self) -> None:
        self._frame.clear()
        with self._frame:
            ui.Label(
                "Loading...",
                style={"color": NOVAColor.TEXT_SECONDARY.color, "font_size": 12},
            )

    def _build_ui(self):
        self._frame.clear()
        with self._frame:
            if not self._joint_configs:
                self._build_no_config_label()
            else:
                self._build_combo()

    def _build_no_config_label(self):
        ui.Label(
            "No IK", style={"color": NOVAColor.TEXT_SECONDARY.color, "font_size": 12}
        )

    def _build_combo(self):
        if self._write_to_prim:
            stored_index = self._read_preferred_index()
        else:
            stored_index = self._selected_index
        no_match = stored_index is None

        # Prepend "---" when the stored configuration is not reachable at the
        # current pose so the user knows re-selection is needed.
        labels = (["---"] if no_match else []) + [
            solution_label(
                index,
                self._joint_configs,
                self._kinematic_configurations,
                self._joint_limits or None,
            )
            for index in range(len(self._joint_configs))
        ]
        combo = ui.ComboBox(0 if no_match else stored_index, *labels)
        self._combo_sub = combo.model.add_item_changed_fn(
            lambda model, _, _no_match=no_match: self._on_combo_changed(
                model.get_item_value_model().as_int, _no_match
            )
        )

    def _on_combo_changed(self, index: int, no_match: bool) -> None:
        # Ignore the placeholder "---" entry.
        if no_match and index == 0:
            return
        self._on_selection(index - (1 if no_match else 0))

    def _write_preferred(self, index: int) -> None:
        GhostObjectUtils.set_preferred_joint_values(
            self._ghost_object_prim,
            self._joint_configs[index],
            self._kinematic_configurations[index],
        )

    def _read_preferred_index(self) -> int | None:
        preferred = GhostObjectUtils.read_preferred_configuration(
            self._ghost_object_prim
        )
        return find_preferred_configuration_index(
            self._joint_configs,
            self._kinematic_configurations,
            preferred.joint_values,
            preferred.kinematic_configuration,
        )

    def _on_selection(self, index: int) -> None:
        if 0 <= index < len(self._joint_configs):
            if self._write_to_prim:
                self._write_preferred(index)
            self._selected_index = index
            if self._joint_config_changed_fn:
                self._joint_config_changed_fn(index)
