"""State and API calls for the Dataset Exchange window.

The server versions a dataset by its slug: publishing the same slug again creates the next
revision. The writing itself lives in :mod:`wandelbots.omni.core.teaching_datasets.publish`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import carb
from pxr import Usd

from wandelbots_api_client.v2.models import Dataset, GetDatasetResponse

from wandelbots.omni.core.teaching_datasets import (
    DatasetService,
    PoseSource,
    PostureResolution,
    PrimFrame,
    PublishResult,
    TeachingApiError,
    TeachingNotSupportedError,
    motion_group_models_for,
    publish_dataset,
    resolve_postures,
)
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    motion_group_controllers,
)
from wandelbots.omni.instances.instances_api import get_instances_api
from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    command_routines_for,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.instances.models import NOVAInstance
from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config
from wandelbots.omni.utils.kinematics import Kinematics

__all__ = [
    "NovaTarget",
    "DatasetManagerController",
    "PublishResult",
    "api_configuration_for",
]


@dataclass(frozen=True)
class NovaTarget:
    """The instance and cell an operation was started for.

    A long operation carries one of these from start to end, so a change of the
    selection in the window cannot send its write somewhere else.
    """

    instance: NOVAInstance
    cell: str

    def same_as(self, other: Optional["NovaTarget"]) -> bool:
        return (
            other is not None
            and other.instance.host == self.instance.host
            and other.cell == self.cell
        )


def api_configuration_for(instance: NOVAInstance) -> ApiConfiguration:
    """The connection settings for *instance*, including its bearer token.

    Token resolution is the same as everywhere else in the extension; custom and local
    instances simply have none.
    """
    return ApiConfiguration(
        host=instance.host,
        secure_connection=instance.is_secure_connection,
        access_token=get_instances_api().get_auth_token_from_host(
            instance.host, secure=instance.is_secure_connection
        ),
    )


class DatasetManagerController:
    def __init__(self) -> None:
        self.instances: list[NOVAInstance] = []
        self.cells: list[str] = []
        # The newest revision of each dataset, which is what the dataset picker lists.
        self.datasets: list[Dataset] = []
        # Every revision of the selected dataset, oldest first.
        self.revisions: list[Dataset] = []

        self.selected_instance: Optional[NOVAInstance] = None
        self.selected_cell: Optional[str] = None

        self.selected_dataset: Optional[str] = None
        self.selected_revision: Optional[int] = None
        # Set when the instance predates the dataset API, so the window can say so.
        self.unsupported_reason: Optional[str] = None
        self.preview_poses: list = []
        self.preview_routines: list = []

    # -- instances ---------------------------------------------------------

    def refresh_instances(self) -> None:
        api = get_instances_api()
        self.instances = [
            *(
                instance
                for instances in api.get_cloud_instances().values()
                for instance in instances
            ),
            *api.get_custom_instances(),
        ]

    async def fetch_cells(self) -> None:
        """List the cells of the selected instance. An answer that arrives after
        another instance was chosen is dropped."""
        self.cells = []
        instance = self.selected_instance
        if instance is None:
            return
        # Logs and returns no cells on any failure, so there is nothing to catch here.
        cells = await get_instances_api().fetch_cells_for_instance(instance)
        selected = self.selected_instance
        if selected is None or selected.host != instance.host:
            return
        self.cells = [cell.name for cell in cells]

    # -- datasets ----------------------------------------------------------

    def current_target(self) -> Optional[NovaTarget]:
        """The selected instance and cell, or None until both are chosen."""
        if self.selected_instance is None or not self.selected_cell:
            return None
        return NovaTarget(self.selected_instance, self.selected_cell)

    def _require_target(
        self, target: Optional[NovaTarget] = None
    ) -> tuple[ApiConfiguration, str]:
        target = target or self.current_target()
        if target is None:
            raise RuntimeError("Select an instance and a cell first.")
        return api_configuration_for(target.instance), target.cell

    async def fetch_datasets(self) -> None:
        """List the datasets in the cell, newest revision of each. An answer that
        arrives after another cell was chosen is dropped."""
        self.datasets = []
        self.unsupported_reason = None
        target = self.current_target()
        if target is None:
            return
        config, cell = self._require_target(target)
        try:
            async with get_api_client_from_config(config) as api_client:
                datasets = await DatasetService(api_client, cell).list_latest()
            if target.same_as(self.current_target()):
                self.datasets = datasets
        except TeachingNotSupportedError as exc:
            # An instance older than NOVA 26.7 has no dataset API at all. That is an
            # ordinary situation, so it is recorded for the window to explain rather
            # than shown as a failed request.
            self.unsupported_reason = (
                "This NOVA instance does not provide the dataset service. It is "
                "available from NOVA 26.7 onwards."
            )
            carb.log_info(f"Dataset Exchange: dataset API not available: {exc}")
        except TeachingApiError as exc:
            carb.log_warn(f"Dataset Exchange: could not fetch datasets: {exc}")

    async def fetch_revisions(
        self, dataset: str, target: Optional[NovaTarget] = None
    ) -> list[Dataset]:
        """Every revision of *dataset*, oldest first.

        Only returned, never stored: the caller decides whether the answer still
        belongs to what is selected when it arrives.
        """
        config, cell = self._require_target(target)
        try:
            async with get_api_client_from_config(config) as api_client:
                return await DatasetService(api_client, cell).list_revisions(dataset)
        except TeachingApiError as exc:
            carb.log_warn(f"Dataset Exchange: could not fetch revisions: {exc}")
            return []

    async def get_dataset(
        self, dataset: str, revision: Optional[int] = None
    ) -> GetDatasetResponse:
        config, cell = self._require_target()
        async with get_api_client_from_config(config) as api_client:
            return await DatasetService(api_client, cell).get(dataset, revision)

    async def dataset_exists(
        self, dataset: str, target: Optional[NovaTarget] = None
    ) -> bool:
        """Whether the cell has a dataset with this identifier, read from the server."""
        config, cell = self._require_target(target)
        async with get_api_client_from_config(config) as api_client:
            latest = await DatasetService(api_client, cell).list_latest()
        return any(item.dataset == dataset for item in latest)

    async def delete_revision(
        self, dataset: str, revision: Optional[int] = None
    ) -> None:
        """Delete one revision; the dataset goes away with its last revision."""
        config, cell = self._require_target()
        async with get_api_client_from_config(config) as api_client:
            await DatasetService(api_client, cell).delete_revision(dataset, revision)

    # -- publishing --------------------------------------------------------

    async def resolve_postures(
        self, sources: list[PoseSource], target: Optional[NovaTarget] = None
    ) -> PostureResolution:
        """Ask NOVA for the kinematic configuration of every taught posture."""
        config, cell = self._require_target(target)
        warnings: list[str] = []
        async with get_api_client_from_config(config) as api_client:
            models = await motion_group_models_for(
                api_client, cell, motion_group_controllers(sources), warnings
            )
            resolution = await resolve_postures(
                sources, Kinematics(api_client, cell), models
            )
        resolution.warnings = warnings + resolution.warnings
        return resolution

    async def publish(
        self,
        sources: list[PoseSource],
        *,
        dataset: str,
        description: Optional[str] = None,
        drop_routines: Optional[set[str]] = None,
        target: Optional[NovaTarget] = None,
        routine_configs: Optional[list[CommandRoutinePlannerConfig]] = None,
        stage: Optional[Usd.Stage] = None,
        frame_prims: Optional[list[PrimFrame]] = None,
    ) -> PublishResult:
        """Publish the ticked *sources* as the next revision of *dataset*.

        The new version holds what the user ticked and nothing older: the poses in
        *sources*, the stage's routines in *routine_configs*, built against those poses,
        of the dataset's routines all but the ones named in *drop_routines*, and the
        frames in *frame_prims* even when no pose is in them. The write goes to
        *target* when given, whatever is selected by the time it runs.
        """
        config, cell = self._require_target(target)
        warnings: list[str] = []

        async def _routines(bindings, slugs):
            return await command_routines_for(
                routine_configs or [], stage, bindings, slugs, warnings
            )

        async with get_api_client_from_config(config) as api_client:
            models = await motion_group_models_for(
                api_client,
                cell,
                motion_group_controllers(sources),
                warnings,
            )
            result = await publish_dataset(
                api_client,
                cell=cell,
                host=config.host,
                dataset=dataset,
                sources=sources,
                description=description,
                replace_poses=True,
                drop_routines=drop_routines or set(),
                routine_factory=_routines if routine_configs else None,
                motion_group_models=models,
                frame_prims=frame_prims,
            )

        result.warnings = warnings + result.warnings
        return result

    # -- helpers for the window --------------------------------------------

    def dataset_named(self, dataset: str) -> Optional[Dataset]:
        return next((d for d in self.datasets if d.dataset == dataset), None)

    def revision_numbered(self, revision: int) -> Optional[Dataset]:
        return next((d for d in self.revisions if d.revision == revision), None)

    @property
    def latest_revision(self) -> Optional[int]:
        return self.revisions[-1].revision if self.revisions else None
