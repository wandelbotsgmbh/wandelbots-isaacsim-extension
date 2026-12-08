from dataclasses import dataclass
from typing import Callable
import weakref
import wandelbots_api_client.v2 as wb
import asyncio
import omni.ui as ui
from wandelbots.omni.ui.utils import weak_cb
from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config
from omni.kit.async_engine import run_coroutine
import carb


class TcpItem(ui.AbstractItem):
    def __init__(self, tcp: str):
        super().__init__()
        self.tcp = tcp
        self.model = ui.SimpleStringModel(tcp)


class TcpModel(ui.AbstractItemModel):
    def __init__(
        self,
        tcps: list[str],
        selected_tcp: str | None = None,
        select_first_tcp_fallback: bool = True,
        fallback_tcp: str | None = None,
    ):
        super().__init__()
        self._items = [TcpItem(tcp) for tcp in tcps]
        self._current_index = ui.SimpleIntModel(-1)

        if selected_tcp in tcps:
            self._current_index = ui.SimpleIntModel(tcps.index(selected_tcp))
        elif fallback_tcp is not None and fallback_tcp in tcps:
            self._current_index = ui.SimpleIntModel(tcps.index(fallback_tcp))
        elif select_first_tcp_fallback and len(tcps) > 0:
            self._current_index = ui.SimpleIntModel(0)
        self._current_index.add_value_changed_fn(
            lambda m: self._item_changed(self._items[m.as_int])
        )

    def get_item_children(self, item):
        return self._items

    def get_item_value_model(
        self, item: TcpItem | None, column_id: int
    ) -> ui.AbstractValueModel:
        if not item:
            return self._current_index
        return item.model

    @property
    def selected_tcp(self) -> str | None:
        selected_index: int = self._current_index.as_int
        if selected_index == -1:
            return None
        return self._items[selected_index].tcp

    @property
    def tcp_names(self) -> list[str]:
        return [item.tcp for item in self._items]


class TcpSelector:
    def __init__(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        tcp_changed_fn: Callable[[str], None] | None = None,
        selected_tcp: str | None = None,
        select_first_tcp_fallback: bool = True,
        fallback_tcp: str | None = None,
        tcp_matcher: Callable[[dict], str | None] | None = None,
        tcp_picked_fn: Callable[[str], None] | None = None,
        combo_style: dict | None = None,
        label_style: dict | None = None,
    ):
        """``tcp_changed_fn`` reports the current TCP after every refresh of
        the list as well, so a TCP that NOVA stopped reporting falls back
        without anyone picking. ``tcp_picked_fn`` only reports a pick made in
        the dropdown. ``combo_style`` and ``label_style`` style the dropdown
        and the status text that stands in for it."""
        self._combo_style = combo_style or {}
        self._label_style = label_style or {}
        self._api_configuration = api_configuration
        self._cell = cell
        self._controller = controller
        self._motion_group = motion_group
        self._tcp_changed_fn = tcp_changed_fn
        self._tcp_picked_fn = tcp_picked_fn
        self._tcp_names_model: TcpModel | None = None
        self._initial_selected_tcp = selected_tcp
        self._select_first_tcp_fallback = select_first_tcp_fallback
        self._fallback_tcp = fallback_tcp
        self._tcp_matcher = tcp_matcher
        self._nova_tcps: dict = {}
        self._frame = ui.Frame()
        self._build_ui()
        self._refresh_tcp_names_with_ui_update()
        self._tcp_subscription = subscribe_tcp_list_changed(
            api_configuration,
            cell,
            controller,
            motion_group,
            tcps_changed_fn=weak_cb(self, "_refresh_tcp_names_with_ui_update"),
        )

    async def refresh_tcp_names(self):
        async with get_api_client_from_config(self._api_configuration) as api:
            description = await wb.MotionGroupApi(api).get_motion_group_description(
                cell=self._cell,
                controller=self._controller,
                motion_group=self._motion_group,
            )
            tcps_dict = description.tcps
            if tcps_dict is None:
                raise ValueError(
                    f"Motion group {self._motion_group} reports no TCPs; "
                    "its description is incomplete."
                )
            self._nova_tcps = tcps_dict
            tcp_ids = list(tcps_dict.keys())
            if self._tcp_names_model is None:
                initial_tcp = self._initial_selected_tcp
                if self._tcp_matcher is not None:
                    matched = self._tcp_matcher(tcps_dict)
                    if matched is not None:
                        initial_tcp = matched
                self._tcp_names_model = TcpModel(
                    tcp_ids,
                    initial_tcp,
                    select_first_tcp_fallback=self._select_first_tcp_fallback,
                    fallback_tcp=self._fallback_tcp,
                )
            else:
                selected_tcp = self._tcp_names_model.selected_tcp
                self._tcp_names_model = TcpModel(
                    tcp_ids,
                    selected_tcp,
                    select_first_tcp_fallback=self._select_first_tcp_fallback,
                    fallback_tcp=self._fallback_tcp,
                )

            def assign_tcp(
                model: TcpModel,
                item: TcpItem,
                weak_self: TcpSelector = weakref.proxy(self),
            ) -> None:
                if weak_self._tcp_picked_fn is not None:
                    weak_self._tcp_picked_fn(item.tcp)
                if weak_self._tcp_changed_fn is not None:
                    weak_self._tcp_changed_fn(item.tcp)

            self._tcp_names_model_sub = self._tcp_names_model.subscribe_item_changed_fn(
                assign_tcp
            )
            initial = self._tcp_names_model.selected_tcp
            if initial is not None and self._tcp_changed_fn is not None:
                self._tcp_changed_fn(initial)

    def _refresh_tcp_names_with_ui_update(self):
        task = run_coroutine(self.refresh_tcp_names())

        def task_done_callback(future: asyncio.Future) -> None:
            try:
                future.result()
            except Exception as e:
                carb.log_verbose(f"Error refreshing TCP names: {str(e)}")
            self._build_ui()

        task.add_done_callback(task_done_callback)

    def _build_ui(self):
        self._frame.clear()
        with self._frame:
            if not self._tcp_names_model:
                ui.Label("Loading tcps...", style=self._label_style)
                return
            if len(self._tcp_names_model.tcp_names) == 0:
                ui.Label("No TCPs found", style=self._label_style)
                return

            ui.ComboBox(self._tcp_names_model, style=self._combo_style)

    @property
    def selected_tcp(self) -> str | None:
        return (
            self._tcp_names_model.selected_tcp
            if self._tcp_names_model
            else self._initial_selected_tcp
        )

    def select_tcp(self, tcp_name: str) -> bool:
        """Pick *tcp_name* as a user would in the dropdown; False when unknown."""
        if self._tcp_names_model is None:
            return False
        tcp_names = self._tcp_names_model.tcp_names
        if tcp_name not in tcp_names:
            return False
        self._tcp_names_model.get_item_value_model(None, 0).set_value(
            tcp_names.index(tcp_name)
        )
        return True


@dataclass
class TcpSubscription:
    poll_task: asyncio.Task

    def __del__(self):
        self.poll_task.cancel()


def subscribe_tcp_list_changed(
    api_configuration: ApiConfiguration,
    cell: str,
    controller: str,
    motion_group: str,
    tcps_changed_fn: Callable[[], None],
    polling_interval: float = 2.0,
) -> TcpSubscription:
    async def poll_tcps():
        # TODO replace with NATS subscription
        async with get_api_client_from_config(api_configuration) as api:
            motion_group_api = wb.MotionGroupApi(api)
            warned = False

            async def fetch_tcp_ids():
                nonlocal warned
                try:
                    motion_group_description = (
                        await motion_group_api.get_motion_group_description(
                            cell=cell,
                            controller=controller,
                            motion_group=motion_group,
                        )
                    )
                    warned = False
                    if motion_group_description.tcps is None:
                        raise ValueError("Motion group description has no TCPs")
                    return set(motion_group_description.tcps.keys())
                except Exception as e:
                    # The description can be temporarily invalid/incomplete while
                    # the motion group is still being configured on the backend
                    # (e.g. motion_group_model not yet assigned). Keep polling so
                    # the TCP list recovers once it is ready; warn only once to
                    # avoid spamming the log every interval.
                    if not warned:
                        carb.log_warn(
                            "Not able to fetch TCPs yet (motion group may still be "
                            f"configuring); will keep retrying. {e}"
                        )
                        warned = True
                    else:
                        carb.log_verbose(f"TCP fetch still not ready: {e}")
                    return None

            known_tcp_ids = None
            # True until the first successful fetch. If the very first fetch
            # succeeds, the constructor's own refresh already populated the list,
            # so we record the baseline silently (no redundant change event). If
            # the first fetch(es) fail (motion group still configuring), we DO
            # fire once we finally succeed so the list populates after recovery.
            awaiting_first = True
            while True:
                fetched_tcp_ids = await fetch_tcp_ids()
                if fetched_tcp_ids is not None:
                    if awaiting_first:
                        known_tcp_ids = fetched_tcp_ids
                    elif fetched_tcp_ids != known_tcp_ids:
                        known_tcp_ids = fetched_tcp_ids
                        tcps_changed_fn()
                    awaiting_first = False
                else:
                    # Fetch failed: the constructor's refresh also failed, so the
                    # next success must fire to populate the (still-empty) list.
                    awaiting_first = False
                await asyncio.sleep(polling_interval)

    return TcpSubscription(run_coroutine(poll_tcps()))
