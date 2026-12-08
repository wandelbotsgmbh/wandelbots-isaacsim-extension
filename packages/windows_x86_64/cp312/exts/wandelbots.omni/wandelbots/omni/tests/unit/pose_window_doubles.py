"""Test doubles that stand in for NOVA behind the Dataset Exchange window."""

from __future__ import annotations

import asyncio
from types import SimpleNamespace
from unittest.mock import Mock, patch

import omni.kit.test
from wandelbots_api_client.v2.models import Dataset, GetDatasetResponse

import wandelbots.omni.ui.tool.dataset_manager.dataset_manager_controller as controller_module
import wandelbots.omni.ui.tool.dataset_manager.dataset_manager_window as window_module
from wandelbots.omni.core.teaching_datasets import (
    PoseSource,
    PostureResolution,
    PublishResult,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures import start_patch
from wandelbots.omni.instances.models import NOVAInstance
from wandelbots.omni.ui.tool.dataset_manager.export_service import CollectedPoses
from wandelbots.omni.ui.tool.dataset_manager.dataset_manager_window import (
    DatasetManagerWindow,
)

STAMP = "2026-08-04T10:00:00Z"


def dataset_item(name: str, revision: int = 1) -> Dataset:
    return Dataset(
        dataset=name,
        name=name,
        revision=revision,
        created_at=STAMP,
        updated_at=STAMP,
    )


def full_dataset(
    name: str, revision: int = 1, routines: tuple = ()
) -> GetDatasetResponse:
    return GetDatasetResponse(
        dataset=name,
        name=name,
        revision=revision,
        created_at=STAMP,
        updated_at=STAMP,
        poses=[],
        frames=[],
        command_routines=list(routines),
    )


class _Client:
    async def __aenter__(self):
        return None

    async def __aexit__(self, *_exc):
        return False


class FakeNova:
    """What the instance answers, per cell, and what it was asked to write.

    A reply can be held back with an event in ``gates`` so a test decides in which
    order two answers arrive.
    """

    def __init__(self) -> None:
        self.latest: dict[str, list[Dataset]] = {}
        self.revisions: dict[str, list[Dataset]] = {}
        self.documents: dict[str, GetDatasetResponse] = {}
        self.gates: dict[str, asyncio.Event] = {}
        self.published: list[tuple[str, str]] = []
        #: The prim paths of the poses each upload was given.
        self.published_poses: list[list[str]] = []
        #: The prim paths of the frames each upload was given beside its poses.
        self.published_frames: list[list[str]] = []
        #: The routines each publish was told to leave out.
        #: The dataset routines each upload was told to keep.
        self.dropped: list[set[str]] = []

    async def _wait(self, key: str) -> None:
        gate = self.gates.get(key)
        if gate is not None:
            await gate.wait()

    def dataset_service(self):
        nova = self

        class FakeDatasetService:
            def __init__(self, _api_client, cell: str) -> None:
                self._cell = cell

            async def list_latest(self):
                await nova._wait("latest")
                return list(nova.latest.get(self._cell, []))

            async def list_revisions(self, dataset: str):
                await nova._wait(f"revisions:{dataset}")
                return list(nova.revisions.get(dataset, []))

            async def get(self, dataset: str, revision=None):
                await nova._wait(f"get:{dataset}")
                return nova.documents.get(dataset) or full_dataset(
                    dataset, revision or 1
                )

        return FakeDatasetService

    async def resolve_postures(self, sources, _kinematics, _models):
        await self._wait("postures")
        return PostureResolution()

    async def publish_dataset(self, _api_client, *, cell: str, dataset: str, **_rest):
        await self._wait("publish")
        self.published.append((cell, dataset))
        self.published_poses.append(
            [source.prim_path for source in _rest.get("sources") or []]
        )
        self.published_frames.append(
            [frame.prim_path for frame in _rest.get("frame_prims") or []]
        )
        self.dropped.append(set(_rest.get("drop_routines") or ()))
        return PublishResult()


def one_pose() -> CollectedPoses:
    return CollectedPoses(
        [
            PoseSource(
                prim_path="/World/pose",
                name="pose",
                world_pose=WSPose(pose=[0.0] * 6),
                joint_values=[0.0] * 6,
            )
        ]
    )


class WindowTest(omni.kit.test.AsyncTestCase):
    """A window on a fake instance; nothing leaves the process."""

    async def setUp(self):
        self.nova = FakeNova()
        self.notifications = Mock()
        instances_api = Mock()
        instances_api.get_auth_token_from_host.return_value = None
        instances_api.get_cloud_instances.return_value = {}
        instances_api.get_custom_instances.return_value = [
            NOVAInstance(host="nova.example")
        ]
        #: The cells the fake instance lists; a test changes it to drop one.
        self.cells = ["cell-a", "cell-b"]

        async def listed_cells(_instance):
            return [SimpleNamespace(name=cell) for cell in self.cells]

        instances_api.fetch_cells_for_instance = listed_cells

        async def no_models(*_args, **_kwargs):
            return {}

        patches = [
            patch.object(
                controller_module, "DatasetService", self.nova.dataset_service()
            ),
            patch.object(
                controller_module,
                "get_api_client_from_config",
                lambda _config: _Client(),
            ),
            patch.object(controller_module, "get_instances_api", lambda: instances_api),
            patch.object(controller_module, "motion_group_models_for", no_models),
            patch.object(
                controller_module, "publish_dataset", self.nova.publish_dataset
            ),
            patch.object(
                controller_module, "resolve_postures", self.nova.resolve_postures
            ),
            patch.object(window_module, "collect_pose_sources", one_pose),
            patch.object(window_module.nm, "post_notification", self.notifications),
        ]
        for patcher in patches:
            start_patch(self, patcher)
        self._windows: list[DatasetManagerWindow] = []

    async def tearDown(self):
        for window in self._windows:
            window.close()

    def make_window(self, cell: str = "cell-a") -> DatasetManagerWindow:
        window = DatasetManagerWindow()
        self._windows.append(window)
        window.controller.selected_instance = NOVAInstance(host="nova.example")
        window.controller.selected_cell = cell
        return window

    def notified(self) -> list[str]:
        return [call.args[0] for call in self.notifications.call_args_list]
