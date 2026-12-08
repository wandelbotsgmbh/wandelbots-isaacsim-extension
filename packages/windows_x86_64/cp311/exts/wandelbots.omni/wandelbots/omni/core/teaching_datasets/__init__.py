"""Stage-side work for the NOVA dataset API: poses, frames and command routines.

The schema comes from :mod:`wandelbots_api_client.v2.models`. ``metadata`` is never
load-bearing: a round trip must work with every metadata map emptied.
"""

from wandelbots.omni.core.teaching_datasets.datasets import DatasetService
from wandelbots.omni.core.teaching_datasets.errors import (
    EXPECTED_FAILURES,
    TeachingApiError,
    TeachingConflictError,
    TeachingContractError,
    TeachingForbiddenError,
    TeachingNotSupportedError,
    TeachingValidationError,
    translate_api_error,
)
from wandelbots.omni.core.teaching_datasets.frames import (
    FrameBuilder,
    FrameResolution,
    PrimFrame,
    frame_id_for_motion_group,
    within_frames,
)
from wandelbots.omni.utils.kinematics import Kinematics
from wandelbots.omni.core.teaching_datasets.pose_export import (
    ExportPlan,
    PoseBinding,
    PoseSource,
    PostureResolution,
    build_create_request,
    known_postures,
    resolve_postures,
    unique_pose_names,
)
from wandelbots.omni.core.teaching_datasets.pose_merge import (
    DatasetDiff,
    DiffKind,
    ExistingPose,
    PoseDiff,
    RoutineDiff,
    diff_dataset,
    pose_key,
)
from wandelbots.omni.core.teaching_datasets.publish import (
    PublishResult,
    motion_group_models_for,
    publish_dataset,
)
from wandelbots.omni.core.teaching_datasets.routine_builder import (
    RoutineBuild,
    build_command_routines,
    effective_tcp,
    fetch_motion_group_setups,
    get_joint_config,
    resolve_pose_for_prim,
    routine_id_for,
)
from wandelbots.omni.core.teaching_datasets.routine_import import (
    ImportedPose,
    ImportedSkill,
    import_dataset_routines,
    import_routine,
)
from wandelbots.omni.core.teaching_datasets.slugs import (
    SLUG_PATTERN,
    SlugAllocator,
    is_slug,
    slugify,
)
from wandelbots.omni.core.teaching_datasets.validation import (
    assert_pose_references_resolve,
    pose_reference_problem,
)

__all__ = [
    "RoutineBuild",
    "build_command_routines",
    "effective_tcp",
    "fetch_motion_group_setups",
    "get_joint_config",
    "resolve_pose_for_prim",
    "routine_id_for",
    "ImportedPose",
    "ImportedSkill",
    "import_dataset_routines",
    "import_routine",
    "SLUG_PATTERN",
    "DatasetDiff",
    "DatasetService",
    "DiffKind",
    "ExistingPose",
    "ExportPlan",
    "PoseBinding",
    "FrameBuilder",
    "FrameResolution",
    "PrimFrame",
    "within_frames",
    "Kinematics",
    "PoseDiff",
    "PoseSource",
    "PostureResolution",
    "PublishResult",
    "RoutineDiff",
    "SlugAllocator",
    "EXPECTED_FAILURES",
    "TeachingApiError",
    "TeachingConflictError",
    "TeachingContractError",
    "TeachingForbiddenError",
    "TeachingNotSupportedError",
    "TeachingValidationError",
    "assert_pose_references_resolve",
    "pose_reference_problem",
    "build_create_request",
    "known_postures",
    "resolve_postures",
    "diff_dataset",
    "frame_id_for_motion_group",
    "is_slug",
    "motion_group_models_for",
    "pose_key",
    "publish_dataset",
    "slugify",
    "translate_api_error",
    "unique_pose_names",
]
