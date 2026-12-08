"""The names of the joints, written in the viewport beside their limit rings."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any, Optional

import omni.ui as ui
import omni.ui_scene as ui_scene
from omni.kit.viewport.utility import get_active_viewport_window

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.visualization.joint_limits import (
    JointLabelPlacement,
    joint_label_color,
)

__all__ = ["JointLabelsOverlay"]

_OVERLAY_NAME = "wandelbots.omni.ui.joint_labels_overlay"
_FONT_SIZE = 14
_PADDING_PIXELS = 8
# A character is about this wide, as a share of the font size; the backing is
# cut to the text without measuring it.
_CHARACTER_WIDTH = 1.0
_BACKING_OPACITY = 0.85


@dataclass
class _Label:
    name: str
    place: ui_scene.Transform
    text: ui_scene.Label


class JointLabelsOverlay:
    """Names floating at the joints, each on a dark backing so it reads on a
    bright floor as well as on a dark one.

    The labels of each robot are set by the robot's prim path. The scene view
    is created with the first label and taken out of the viewport again on
    ``destroy``; without a viewport, as in a headless run, nothing is drawn.
    """

    def __init__(
        self, viewport_provider: Callable[[], Any] = get_active_viewport_window
    ) -> None:
        self._viewport_provider = viewport_provider
        self._viewport: Any = None
        self._scene_view: Optional[ui_scene.SceneView] = None
        self._groups: dict[str, ui_scene.Transform] = {}
        self._labels: dict[str, list[_Label]] = {}

    @property
    def label_texts(self) -> list[str]:
        return [label.name for labels in self._labels.values() for label in labels]

    @property
    def label_items(self) -> list[int]:
        """An identity for each label drawn; it stays while a label only moves."""
        return [id(label) for labels in self._labels.values() for label in labels]

    def set_labels(
        self, robot_path: str, placements: Sequence[JointLabelPlacement]
    ) -> None:
        """Draw *placements* for a robot, in place of what was drawn for it."""
        if not placements:
            self.clear(robot_path)
            return
        scene_view = self._ensure_scene()
        if scene_view is None:
            return
        labels = self._labels.get(robot_path, [])
        if [label.name for label in labels] != [p.name for p in placements]:
            labels = self._rebuild(scene_view, robot_path, placements)
        for label, placement in zip(labels, placements):
            x, y, z = placement.position
            label.place.transform = ui_scene.Matrix44.get_translation_matrix(x, y, z)
            label.text.color = [*joint_label_color(placement.state), 1.0]

    def clear(self, robot_path: str) -> None:
        """Take the labels of a robot away; harmless where it has none."""
        if self._labels.pop(robot_path, None) is not None:
            self._groups[robot_path].clear()

    def destroy(self) -> None:
        """Take every label and the scene view out of the viewport."""
        if self._scene_view is not None and self._viewport is not None:
            self._viewport.viewport_api.remove_scene_view(self._scene_view)
        self._scene_view = None
        self._viewport = None
        self._groups.clear()
        self._labels.clear()

    def _ensure_scene(self) -> Optional[ui_scene.SceneView]:
        if self._scene_view is not None:
            return self._scene_view
        viewport = self._viewport_provider()
        if viewport is None:
            return None
        with viewport.get_frame(_OVERLAY_NAME):
            with ui.VStack(content_clipping=False):
                scene_view = ui_scene.SceneView()
        viewport.viewport_api.add_scene_view(scene_view)
        self._viewport = viewport
        self._scene_view = scene_view
        return scene_view

    def _rebuild(
        self,
        scene_view: ui_scene.SceneView,
        robot_path: str,
        placements: Sequence[JointLabelPlacement],
    ) -> list[_Label]:
        group = self._groups.get(robot_path)
        if group is None:
            with scene_view.scene:
                group = ui_scene.Transform()
            self._groups[robot_path] = group
        group.clear()
        with group:
            labels = [_draw_label(placement.name) for placement in placements]
        self._labels[robot_path] = labels
        return labels


def _draw_label(name: str) -> _Label:
    """One name in screen pixels at a point of the stage, turned to the camera."""
    width = len(name) * _FONT_SIZE * _CHARACTER_WIDTH + 2 * _PADDING_PIXELS
    with ui_scene.Transform() as place:
        with ui_scene.Transform(
            look_at=ui_scene.Transform.LookAt.CAMERA,
            scale_to=ui_scene.Space.SCREEN,
        ):
            ui_scene.Rectangle(
                width,
                _FONT_SIZE + 2 * _PADDING_PIXELS,
                wireframe=False,
                color=[*NOVAColor.LAYER_HEADER.rgb, _BACKING_OPACITY],
            )
            text = ui_scene.Label(
                name,
                size=_FONT_SIZE,
                alignment=ui.Alignment.CENTER,
            )
    return _Label(name, place, text)
