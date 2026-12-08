"""Consistency checks on what the server sends back."""

from __future__ import annotations

from typing import Optional

from wandelbots_api_client.v2.models import GetDatasetResponse

from wandelbots.omni.core.teaching_datasets.errors import TeachingContractError
from wandelbots.omni.core.teaching_datasets.routine_models import iter_local_pose_ids

__all__ = ["assert_pose_references_resolve", "pose_reference_problem"]


def assert_pose_references_resolve(dataset: GetDatasetResponse) -> None:
    """Raise if a ``local_pose`` reference names a pose the dataset does not hold."""
    problem = pose_reference_problem(dataset)
    if problem is not None:
        raise TeachingContractError(problem)


def pose_reference_problem(dataset: GetDatasetResponse) -> Optional[str]:
    """What is wrong when a ``local_pose`` reference names a pose the dataset does not
    hold, or None when every reference resolves.

    The server may normalise pose identifiers. If it does so without updating the
    references in its routines, this reports it rather than re-matching poses by
    another attribute, which could bind a command to the wrong pose.
    """
    known = {pose.dataset_pose for pose in dataset.poses}
    dangling = [
        f"{routine.name or routine.command_routine} -> {pose_id}"
        for routine in dataset.command_routines
        for pose_id in iter_local_pose_ids(routine.commands)
        if pose_id not in known
    ]
    if not dangling:
        return None
    return (
        "The server returned a dataset whose command routines reference poses that "
        "are not part of it, so the stored routines cannot be executed or "
        "re-imported. This usually means the server reassigned pose identifiers "
        "without updating the references in its command routines. Unresolved "
        f"references: {', '.join(dangling)}."
    )
