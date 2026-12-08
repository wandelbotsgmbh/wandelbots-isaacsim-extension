"""Translation between the dataset shape of NOVA 26.9, which the client speaks, and the
one of NOVA 26.7 and 26.8.

NOVA 26.9 runs the dataset service 2.0, which changed a pose on the wire:

- ``frame`` is an object, ``{"type": "dataset_frame", "frame": <id>}`` or
  ``{"type": "world"}``, where 26.8 has the frame identifier or nothing for the world.
- ``kinematic_configuration`` is required and tagged, ``{"type": "unspecified"}`` or
  ``{"type": "specified", ...}``, where 26.8 leaves it out when there is none.
- ``tcp`` is required.
- A ``local_pose`` reference in a command routine names its pose in ``dataset_pose``
  instead of ``pose_id``.

A 26.8 server rejects the 26.9 shape and the other way round, so a response is brought
into the 26.9 shape before it is parsed, and a request is brought into the 26.8 shape
for a server that does not speak 26.9. Both functions work on plain JSON dicts and leave
``metadata`` as it is: it holds user data, not poses.
"""

from __future__ import annotations

import re
from typing import Any

from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    UNKNOWN_TCP_KEY,
)

__all__ = [
    "TCP_METADATA_KEY",
    "speaks_anchored_poses",
    "to_anchored_shape",
    "to_legacy_request",
    "to_legacy_shape",
]

#: Where a pose keeps its TCP on NOVA 26.7 and 26.8, which have no field for it, so
#: the TCP survives a migration to 26.9. Reading moves it back into ``tcp``.
TCP_METADATA_KEY = "isaacsim/tcp"

_FIRST_ANCHORED_API_VERSION = (2, 9)
_VERSION_PATTERN = re.compile(r"(\d+)\.(\d+)")


def speaks_anchored_poses(api_version: str) -> bool:
    """Whether a server reporting *api_version*, such as ``2.9.0 dev``, wants the 26.9 shape."""
    match = _VERSION_PATTERN.search(api_version.strip())
    if match is None:
        return False
    return (int(match.group(1)), int(match.group(2))) >= _FIRST_ANCHORED_API_VERSION


def to_anchored_shape(data: Any) -> Any:
    """*data*, a response of any supported NOVA version, in the 26.9 shape.

    A pose without a ``tcp`` takes the one 26.7 and 26.8 keep in the metadata, else
    :data:`FLANGE_TCP` and the :data:`UNKNOWN_TCP_KEY` marker, so the placeholder can
    be told from a flange somebody chose. A stated ``tcp`` wins over the metadata,
    except the flange: a server migrated from 26.8 states the flange for every pose,
    which would hide the TCP the metadata kept. Data in the 26.9 shape already passes
    through unchanged.
    """
    if isinstance(data, list):
        return [to_anchored_shape(item) for item in data]
    if not isinstance(data, dict):
        return data
    converted = {
        key: value if key == "metadata" else to_anchored_shape(value)
        for key, value in data.items()
    }
    if converted.get("type") == "local_pose" and "pose_id" in converted:
        converted["dataset_pose"] = converted.pop("pose_id")
    if _is_pose(converted):
        _anchor_pose(converted)
    # A cross-dataset reference caches the pose it resolved to. The cache is the
    # server's and 26.8 keeps it in another shape, so it is left out.
    if converted.get("type") == "dataset_pose":
        converted.pop("resolved_pose", None)
        converted.pop("resolved_at", None)
    return converted


def to_legacy_shape(data: Any) -> Any:
    """*data*, in the 26.9 shape, in the shape of NOVA 26.7 and 26.8.

    A dataset pose has no ``tcp`` there, so it is dropped; :func:`to_legacy_request`
    keeps it in the metadata first. An inline pose keeps its ``tcp``.
    """
    if isinstance(data, list):
        return [to_legacy_shape(item) for item in data]
    if not isinstance(data, dict):
        return data
    converted = {
        key: value if key == "metadata" else to_legacy_shape(value)
        for key, value in data.items()
    }
    if converted.get("type") == "local_pose" and "dataset_pose" in converted:
        converted["pose_id"] = converted.pop("dataset_pose")
    if _is_dataset_pose(converted):
        converted.pop("tcp", None)
        _drop_unknown_marker(converted)
    frame = converted.get("frame")
    if isinstance(frame, dict):
        converted["frame"] = (
            frame.get("frame") if frame.get("type") == "dataset_frame" else None
        )
    configuration = converted.get("kinematic_configuration")
    if isinstance(configuration, dict) and "type" in configuration:
        if configuration["type"] == "unspecified":
            converted["kinematic_configuration"] = None
        else:
            converted["kinematic_configuration"] = {
                key: value for key, value in configuration.items() if key != "type"
            }
    if converted.get("type") == "dataset_pose":
        converted.pop("resolved_pose", None)
        converted.pop("resolved_at", None)
    return converted


def to_legacy_request(data: dict) -> dict:
    """*data*, a request in the 26.9 shape, for NOVA 26.7 or 26.8.

    The TCP of each dataset pose goes into its metadata under :data:`TCP_METADATA_KEY`.
    """
    converted = dict(data)
    converted["poses"] = [
        _tcp_into_metadata(pose) for pose in converted.get("poses") or []
    ]
    legacy: dict = to_legacy_shape(converted)
    return legacy


def _tcp_into_metadata(pose: dict) -> dict:
    tcp = pose.get("tcp")
    if not tcp or UNKNOWN_TCP_KEY in (pose.get("metadata") or {}):
        return pose
    return {**pose, "metadata": {**(pose.get("metadata") or {}), TCP_METADATA_KEY: tcp}}


def _use_flange_as_placeholder(pose: dict) -> None:
    pose["tcp"] = FLANGE_TCP
    # An inline pose has no metadata to carry the marker.
    if "dataset_pose" not in pose:
        return
    pose["metadata"] = {**(pose.get("metadata") or {}), UNKNOWN_TCP_KEY: "true"}


def _drop_unknown_marker(pose: dict) -> None:
    """26.7 and 26.8 have no TCP to be unknown about; reading puts the marker back."""
    metadata = pose.get("metadata")
    if not isinstance(metadata, dict) or UNKNOWN_TCP_KEY not in metadata:
        return
    kept = {key: value for key, value in metadata.items() if key != UNKNOWN_TCP_KEY}
    pose["metadata"] = kept or None


def _is_dataset_pose(data: dict) -> bool:
    return "pose" in data and "dataset_pose" in data


def _is_pose(data: dict) -> bool:
    """A dataset pose or an inline pose, the two places 26.9 anchors a pose."""
    if "pose" not in data:
        return False
    return "dataset_pose" in data or data.get("type") == "inline_pose"


def _anchor_pose(pose: dict) -> None:
    frame = pose.get("frame")
    if not isinstance(frame, dict):
        pose["frame"] = (
            {"type": "dataset_frame", "frame": frame} if frame else {"type": "world"}
        )
    configuration = pose.get("kinematic_configuration")
    if not isinstance(configuration, dict) or "type" not in configuration:
        pose["kinematic_configuration"] = (
            {**configuration, "type": "specified"}
            if configuration
            else {"type": "unspecified"}
        )
    metadata = pose.get("metadata")
    if isinstance(metadata, dict) and TCP_METADATA_KEY in metadata:
        kept = metadata.get(TCP_METADATA_KEY)
        stated = pose.get("tcp")
        pose["tcp"] = kept if kept and stated in (None, "", FLANGE_TCP) else stated
        pose["metadata"] = {
            key: value for key, value in metadata.items() if key != TCP_METADATA_KEY
        } or None
    if not pose.get("tcp"):
        _use_flange_as_placeholder(pose)
