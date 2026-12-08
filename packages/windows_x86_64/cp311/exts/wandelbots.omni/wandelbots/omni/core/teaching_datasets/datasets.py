"""Wrapper over the generated ``DatasetsApi`` that translates its errors.

``POST`` on an existing identifier creates the next revision, and that revision replaces
the dataset wholesale: whatever the request leaves out is gone from it. ``DELETE``
removes one revision, the latest unless one is named.

A dataset is read and written as raw JSON and translated by
:mod:`~wandelbots.omni.core.teaching_datasets.wire_format`, so the same code serves
NOVA 26.9, whose shape the client speaks, as well as NOVA 26.7 and 26.8.
"""

from __future__ import annotations

from typing import Any, Optional

import pydantic
import wandelbots_api_client.v2 as wb_v2
from wandelbots_api_client.v2.exceptions import ApiException
from wandelbots_api_client.v2.models import (
    CreateDatasetRequest,
    Dataset,
    GetDatasetResponse,
)

from wandelbots.omni.core.teaching_datasets.errors import (
    TeachingContractError,
    translate_api_error,
)
from wandelbots.omni.core.teaching_datasets.wire_format import (
    speaks_anchored_poses,
    to_anchored_shape,
    to_legacy_request,
)

__all__ = ["DatasetService", "parse_dataset"]


class DatasetService:
    """The dataset operations, bound to one API client and cell."""

    def __init__(self, api_client: wb_v2.ApiClient, cell: str) -> None:
        self._api_client = api_client
        self._api = wb_v2.DatasetsApi(api_client)
        self._cell = cell

    async def list_latest(self) -> list[Dataset]:
        """The newest revision of every dataset in the cell."""
        try:
            return await self._api.get_datasets(cell=self._cell, latest_only=True)
        except ApiException as exc:
            raise translate_api_error(exc, action="Listing datasets") from exc

    async def list_revisions(self, dataset: str) -> list[Dataset]:
        """Every revision of *dataset*, oldest first."""
        try:
            revisions = await self._api.get_datasets(cell=self._cell, dataset=dataset)
        except ApiException as exc:
            raise translate_api_error(
                exc, action=f"Listing revisions of '{dataset}'"
            ) from exc
        return sorted(revisions, key=lambda item: item.revision)

    async def get(
        self, dataset: str, revision: Optional[int] = None
    ) -> GetDatasetResponse:
        """One revision of *dataset*, the latest unless *revision* is given."""
        try:
            raw = await self._get_raw(dataset, revision)
        except ApiException as exc:
            raise translate_api_error(
                exc, action=f"Reading dataset '{dataset}'"
            ) from exc
        return parse_dataset(raw, action=f"Reading dataset '{dataset}'")

    async def create(self, request: CreateDatasetRequest) -> GetDatasetResponse:
        """Publish *request*, as a new dataset or as a new revision of an existing one.

        The response is not checked here: the revision is stored by then, so the caller
        reports a problem with it as a warning; see
        :func:`~wandelbots.omni.core.teaching_datasets.validation.pose_reference_problem`.
        """
        action = f"Publishing dataset '{request.dataset}'"
        try:
            body: dict = request.to_dict()
            if not await self._speaks_anchored_poses():
                body = to_legacy_request(body)
            raw = await self._call(
                "POST",
                "/experimental/cells/{cell}/datasets",
                path_params={"cell": self._cell},
                body=body,
                expected_status="201",
            )
        except ApiException as exc:
            raise translate_api_error(exc, action=action) from exc
        return parse_dataset(raw, action=action)

    async def delete_revision(
        self, dataset: str, revision: Optional[int] = None
    ) -> None:
        """Delete one revision of *dataset*, the latest unless *revision* is given."""
        try:
            await self._api.delete_dataset(
                cell=self._cell, dataset=dataset, revision=revision
            )
        except ApiException as exc:
            raise translate_api_error(
                exc, action=f"Deleting revision of '{dataset}'"
            ) from exc

    async def _speaks_anchored_poses(self) -> bool:
        version = await wb_v2.VersionApi(self._api_client).get_api_version()
        return speaks_anchored_poses(version.version)

    async def _get_raw(self, dataset: str, revision: Optional[int]) -> dict:
        return await self._call(
            "GET",
            "/experimental/cells/{cell}/datasets/{dataset}",
            path_params={"cell": self._cell, "dataset": dataset},
            query_params=[] if revision is None else [("revision", revision)],
            expected_status="200",
        )

    async def _call(
        self,
        method: str,
        resource_path: str,
        *,
        path_params: dict[str, str],
        expected_status: str,
        query_params: Optional[list[tuple[str, Any]]] = None,
        body: Optional[dict] = None,
    ) -> dict:
        """One dataset request whose JSON comes back as a plain dict.

        The generated endpoints parse into the models of the client, which a 26.8
        response does not fit; this goes through the same client, auth included, and
        leaves the parsing to the caller. Raises ``ApiException`` like they do.
        """
        header_params = {"Accept": "application/json"}
        if body is not None:
            header_params["Content-Type"] = "application/json"
        request = self._api_client.param_serialize(
            method=method,
            resource_path=resource_path,
            path_params=path_params,
            query_params=query_params or [],
            header_params=header_params,
            body=body,
            auth_settings=["BearerAuth"],
        )
        response = await self._api_client.call_api(*request)
        await response.read()
        data = self._api_client.response_deserialize(
            response_data=response,
            response_types_map={expected_status: "object"},
        ).data
        if not isinstance(data, dict):
            raise TeachingContractError(
                f"NOVA answered {method} {resource_path} without a JSON object"
            )
        return data


def parse_dataset(raw: dict, *, action: str) -> GetDatasetResponse:
    """*raw*, from any supported NOVA version, as the model of the client."""
    try:
        parsed = GetDatasetResponse.from_dict(to_anchored_shape(raw))
    except (pydantic.ValidationError, ValueError, TypeError) as exc:
        raise TeachingContractError(
            f"{action} failed: NOVA sent a dataset this version of the extension "
            f"cannot read ({exc})"
        ) from exc
    if parsed is None:
        raise TeachingContractError(f"{action} failed: NOVA sent an empty dataset")
    return parsed
