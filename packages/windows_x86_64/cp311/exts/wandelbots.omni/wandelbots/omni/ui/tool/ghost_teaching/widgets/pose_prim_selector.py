from typing import Callable, cast
import weakref
import carb
import omni.ui as ui
from wandelbots.omni.datatypes import PosePrim
import omni.usd
from wandelbots.omni.utils.pose_prim import is_pose_prim
from pxr import Usd
import carb.events
from omni.kit.async_engine import run_coroutine


class PosePrimItem(ui.AbstractItem):
    def __init__(self, pose_prim: PosePrim, display_name: str | None = None):
        super().__init__()
        self.pose_prim = pose_prim
        self.display_name = (
            display_name if display_name is not None else pose_prim.prim_path
        )
        self.model = ui.SimpleStringModel(self.display_name)


class PosePrimModel(ui.AbstractItemModel):
    def __init__(
        self,
        selected_pose_prim: PosePrim | None,
        pose_prims: list[PosePrim],
    ):
        super().__init__()

        pose_prim_name_count: dict[str, int] = {}
        for pose_prim in pose_prims:
            pose_prim_name_count[pose_prim.name] = (
                pose_prim_name_count.get(pose_prim.name, 0) + 1
            )

        def get_display_name(pose_prim: PosePrim) -> str:
            count = pose_prim_name_count[pose_prim.name]
            name = pose_prim.name
            if count > 1:
                return f"{name} ({pose_prim.prim_path})"
            return name

        self._items = [
            PosePrimItem(pose_prim, display_name=get_display_name(pose_prim))
            for pose_prim in pose_prims
        ]
        self._current_index = (
            ui.SimpleIntModel(pose_prims.index(selected_pose_prim))
            if selected_pose_prim
            else ui.SimpleIntModel(-1)
        )
        self._current_index.add_value_changed_fn(
            lambda m: self._item_changed(self._items[m.as_int])
        )

    def get_item_children(self, item):
        return self._items

    def get_item_value_model(
        self, item: PosePrimItem | None, column_id: int
    ) -> ui.AbstractValueModel:
        if not item:
            return self._current_index
        return item.model

    def select_prim_path(self, prim_path: str) -> None:
        for index, item in enumerate(self._items):
            if item.pose_prim.prim_path == prim_path:
                self._current_index.set_value(index)
                break

    @property
    def selected_pose_prim(self) -> PosePrim | None:
        selected_index: int = self._current_index.as_int
        if selected_index < 0 or selected_index >= len(self._items):
            return None
        return self._items[selected_index].pose_prim


class PosePrimSelector:
    def __init__(
        self,
        pose_prims: list[PosePrim],
        selected_pose_prim: PosePrim | None = None,
        pose_prim_changed_fn: Callable[[PosePrim], None] | None = None,
        can_select_in_scene: bool = False,
        can_select_from_scene: bool = False,
    ):
        self.pose_prims = pose_prims
        self._pose_prim_changed_fn = pose_prim_changed_fn
        self._assign_subscription = None
        self._stage_event_subscription = None
        self.can_select_in_scene = can_select_in_scene
        self._can_select_from_scene = can_select_from_scene
        self._container = ui.Frame()

        self.pose_prims_model = PosePrimModel(
            selected_pose_prim=selected_pose_prim,
            pose_prims=self.pose_prims,
        )

        self._assign_subscription = self.pose_prims_model.subscribe_item_changed_fn(
            lambda model, item, weak_self=weakref.proxy(self): (
                weak_self._assign_pose_prim(model, item)
            )
        )

        if self.selected_pose_prim is None and self._can_select_from_scene:
            self._select_pose_prim_from_stage_selection()

        self._subscribe_to_stage_selection()

        self._build_ui()

    def _build_ui(self):
        self._container.clear()
        with self._container:
            ui.ComboBox(self.pose_prims_model)

    def _deferred_build_ui(self):
        async def wait_one_frame_and_build():
            await omni.kit.app.get_app().next_update_async()
            self._build_ui()

        run_coroutine(wait_one_frame_and_build())

    def _on_stage_event(self, event: carb.events.IEvent) -> None:
        if event.type == int(omni.usd.StageEventType.SELECTION_CHANGED):
            self._select_pose_prim_from_stage_selection()

    def _select_pose_prim_from_stage_selection(self):
        selection = cast(omni.usd.Selection, omni.usd.get_context().get_selection())
        stage: Usd.Stage = omni.usd.get_context().get_stage()
        selected_prim_paths = selection.get_selected_prim_paths()
        if len(selected_prim_paths) > 1 or len(selected_prim_paths) == 0:
            carb.log_verbose(
                "Multiple or no prims selected in stage, cannot select pose prim"
            )
            return
        selected_prim: Usd.Prim = stage.GetPrimAtPath(selected_prim_paths[0])
        if not selected_prim:
            return
        carb.log_verbose(
            f"Select {selected_prim.GetPath().pathString}, old selection: {self.selected_pose_prim.prim_path if self.selected_pose_prim else 'None'}"
        )
        if (
            self.selected_pose_prim
            and selected_prim.GetPath().pathString == self.selected_pose_prim.prim_path
        ):
            carb.log_verbose(f"{selected_prim} is already the selected pose prim")
            return
        if not is_pose_prim(selected_prim):
            carb.log_verbose(f"{selected_prim} is not a pose prim")
            return

        self.pose_prims_model.select_prim_path(selected_prim.GetPath().pathString)
        self._deferred_build_ui()

    def _assign_pose_prim(self, model: PosePrimModel, item: PosePrimItem) -> None:
        if self._pose_prim_changed_fn is not None:
            self._pose_prim_changed_fn(item.pose_prim)

        if not self.can_select_in_scene:
            return
        selection: omni.usd.Selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths([item.pose_prim.prim_path])

    def _subscribe_to_stage_selection(self):
        if self._stage_event_subscription:
            return
        self._stage_event_subscription = (
            cast(
                omni.usd.UsdContext,
                omni.usd.get_context(),
            )
            .get_stage_event_stream()
            .create_subscription_to_pop(
                lambda event, weak_self=weakref.proxy(self): weak_self._on_stage_event(
                    event
                ),
                name="pose_prim_selection_stage_event",
            )
        )

    @property
    def selected_pose_prim(self) -> PosePrim | None:
        return self.pose_prims_model.selected_pose_prim

    @property
    def can_select_from_scene(self) -> bool:
        return self._can_select_from_scene

    @can_select_from_scene.setter
    def can_select_from_scene(self, value: bool) -> None:
        self._can_select_from_scene = value
        if self._can_select_from_scene:
            self._subscribe_to_stage_selection()
            self._select_pose_prim_from_stage_selection()
