"""Equipment bolted onto robot links, such as dress packs and cable carriers.

A stored collision setup never holds the robot's own geometry: consumers fetch
that from NOVA and merge these extras onto it. So the export has to tell the
two apart, and express each extra in the frame of the link it hangs on.
"""

import re

import carb
import numpy as np
import wandelbots_api_client.v2 as wb
from pxr import Sdf, Usd

import wandelbots.omni.core.collision.shapes as collision_shapes
from wandelbots.omni.core.collision.utils import collider_pose_values, to_nova_collider
from wandelbots.omni.manipulators import (
    compute_forward_kinematics_chain,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.usd import RobotSchemaUtils
from wandelbots.omni.utils.math import matrix_to_pose, pose_to_matrix
from wandelbots.omni.utils.prims import PrimUtils

# NOVA models name the per-link collider scope 'visuals' (arms) or
# 'visuals_<n>' (positioners and rails); it sits directly under the link prim.
_ROBOT_VISUALS_SCOPE = re.compile(r"^visuals(_\d+)?$")


class UnsupportedLinkAttachmentError(RuntimeError):
    """Equipment is attached to a link the robot's kinematic chain does not reach."""


def is_stage_authored_equipment(
    collider_prim: Usd.Prim, link_prim: Usd.Prim, stage: Usd.Stage
) -> bool:
    """Is this link-parented collider equipment, rather than the robot itself?

    Matching on the name "visuals" is not enough, because robot assets differ
    in how deep their collider prims sit. The rule is structural instead:
    equipment is introduced somewhere in the stage's own layers, while the
    robot's own prims come only from the referenced robot asset. The link's
    direct 'visuals' scope counts as robot geometry too, which covers robots
    flattened into the stage; a 'visuals' scope deeper down belongs to a
    referenced equipment asset and stays equipment.
    """
    local_layers = set(stage.GetLayerStack())
    introduced_locally = False
    link_path = link_prim.GetPath()
    current = collider_prim
    while current and current.GetPath() != link_path:
        parent = current.GetParent()
        if (
            parent
            and parent.GetPath() == link_path
            and _ROBOT_VISUALS_SCOPE.match(current.GetName())
        ):
            return False
        if not introduced_locally:
            for spec in current.GetPrimStack():
                if spec.specifier == Sdf.SpecifierDef and spec.layer in local_layers:
                    introduced_locally = True
                    break
        current = parent
    return introduced_locally


def raise_for_unreachable_link_attachments(
    link_attachments: dict[str, dict[str, collision_shapes.Collider]],
    link_index_by_path: dict[str, int],
    link_count: int,
) -> None:
    """Refuse to export equipment on a link the kinematic chain does not reach.

    Such a collider has no frame to be expressed in. Dropping it would store a
    setup that is missing geometry and still report success.
    """
    unreachable = sorted(
        collider_id
        for link_path, link_colliders in link_attachments.items()
        if link_index_by_path[link_path] >= link_count
        for collider_id in link_colliders
    )
    if not unreachable:
        return
    raise UnsupportedLinkAttachmentError(
        f"{len(unreachable)} collider(s) are attached to links outside the "
        f"{link_count} links of the kinematic chain: {', '.join(unreachable)}. "
        "Attach flange-mounted geometry to the tool prim instead, so it is "
        "exported as a tool collider."
    )


async def collect_link_extras(
    colliders: dict[str, collision_shapes.Collider],
    motion_group_prim: Usd.Prim,
) -> tuple[list[dict[str, wb.models.Collider]], dict[str, collision_shapes.Collider]]:
    """Move link-attached equipment out of `colliders` into a link chain.

    Returns one dict per link, indexed like NOVA's collision model, plus the
    remaining static colliders.
    """
    link_indices = _link_indices_by_position(motion_group_prim)
    link_attachments, link_index_by_path = _take_link_attachments(
        colliders, motion_group_prim, link_indices
    )

    highest_link_index = max(
        [*link_indices.values(), *link_index_by_path.values()], default=-1
    )
    extras: list[dict[str, wb.models.Collider]] = [
        {} for _ in range(highest_link_index + 1)
    ]
    if not link_attachments:
        return extras, colliders

    link_transforms = await _link_transforms(motion_group_prim)
    raise_for_unreachable_link_attachments(
        link_attachments, link_index_by_path, len(link_transforms)
    )

    # Swept poses are in the stage world frame, the chain is rooted at link_0.
    base_world_pose = PrimUtils.get_motion_group_base_world_pose(motion_group_prim)
    if base_world_pose is None:
        raise RuntimeError(
            f"Motion group '{motion_group_prim.GetPath()}' has no kinematic "
            "base (link_0) to express its link extras in."
        )
    world_to_base = np.linalg.inv(pose_to_matrix(base_world_pose.pose))
    motion_group_path_prefix = motion_group_prim.GetPath().pathString + "/"

    for link_path, link_colliders in link_attachments.items():
        link_index = link_index_by_path[link_path]
        base_to_link = np.linalg.inv(link_transforms[link_index])
        for collider_id, collider in link_colliders.items():
            _pose_collider_in_link_frame(collider, world_to_base, base_to_link)
            # The id is the prim path relative to the motion group, such as
            # 'link_4/Cube'. validate_setup_matches_motion_group reads it back
            # to check the setup belongs to the selected robot.
            extras[link_index][collider_id.removeprefix(motion_group_path_prefix)] = (
                to_nova_collider(collider)
            )

    return extras, colliders


def _link_indices_by_position(motion_group_prim: Usd.Prim) -> dict[str, int]:
    """Chain index per link path, taken from the ordered link list.

    Only used for links without a `link_<n>` name: the robot_links relationship
    has been seen both incomplete and polluted, so a link's own number wins.
    """
    motion_group_links = RobotSchemaUtils.get_motion_group_links_ordered(
        motion_group_prim
    )
    carb.log_verbose(
        "Link extras: candidate links "
        f"{[link.GetPath().pathString for link in motion_group_links]}"
    )
    return {
        link.GetPath().pathString: index
        for index, link in enumerate(motion_group_links)
    }


def _take_link_attachments(
    colliders: dict[str, collision_shapes.Collider],
    motion_group_prim: Usd.Prim,
    link_indices: dict[str, int],
) -> tuple[dict[str, dict[str, collision_shapes.Collider]], dict[str, int]]:
    """Remove the link-attached equipment from `colliders` and group it by link
    path, together with each link's chain index."""
    stage = motion_group_prim.GetStage()
    motion_group_path_prefix = motion_group_prim.GetPath().pathString + "/"
    link_attachments: dict[str, dict[str, collision_shapes.Collider]] = {}
    link_index_by_path: dict[str, int] = {}

    for collider_id, collider in list(colliders.items()):
        if not collider.prim_path.startswith(motion_group_path_prefix):
            continue  # Belongs to another robot, or to no robot at all.
        collider_prim = stage.GetPrimAtPath(collider.prim_path)
        if not collider_prim or not collider_prim.IsValid():
            carb.log_warn(f"Collider prim '{collider_id}' is not valid, skipping it.")
            continue

        link_prim, link_index = _nearest_link(
            collider_prim, motion_group_path_prefix, link_indices
        )
        if link_prim is None or link_index is None:
            continue
        link_path = link_prim.GetPath().pathString

        if not is_stage_authored_equipment(collider_prim, link_prim, stage):
            carb.log_verbose(
                f"Skipping the robot's own collider {collider_id} on {link_path}"
            )
            continue

        carb.log_info(
            f"Link attachment: {collider_id} -> chain index {link_index} ({link_path})"
        )
        link_attachments.setdefault(link_path, {})[collider_id] = collider
        link_index_by_path[link_path] = link_index
        del colliders[collider_id]

    return link_attachments, link_index_by_path


def _nearest_link(
    collider_prim: Usd.Prim,
    motion_group_path_prefix: str,
    link_indices: dict[str, int],
) -> tuple[Usd.Prim | None, int | None]:
    """Nearest ancestor link with a chain index: its own `link_<n>` number, or
    its position in the link list when it has no number."""
    current = collider_prim
    while current and current.GetPath().pathString.startswith(motion_group_path_prefix):
        if RobotSchemaUtils.is_robot_link(current):
            link_index = RobotSchemaUtils.get_link_number(current)
            if link_index is None:
                link_index = link_indices.get(current.GetPath().pathString)
            if link_index is not None:
                return current, link_index
        current = current.GetParent()
    return None, None


async def _link_transforms(motion_group_prim: Usd.Prim) -> list[np.ndarray]:
    """Forward kinematics of the chain at the current joint values, so the link
    frames match the poses the sweep captured."""
    configuration = get_motion_group_configuration_from_prim(motion_group_prim)
    stream_config = configuration.motion_stream_configuration if configuration else None
    if stream_config is None or not stream_config.is_connectable:
        raise RuntimeError(
            f"Cannot export link colliders for '{motion_group_prim.GetName()}': "
            "the robot is not assigned to a NOVA controller. Connect it, or "
            "export without link colliders."
        )

    async with stream_config.get_api_client() as api:
        motion_group_api = wb.MotionGroupApi(api)
        description = await motion_group_api.get_motion_group_description(
            cell=stream_config.cell,
            controller=stream_config.controller,
            motion_group=stream_config.motion_group,
        )
        state = await motion_group_api.get_current_motion_group_state(
            cell=stream_config.cell,
            controller=stream_config.controller,
            motion_group=stream_config.motion_group,
        )

    if description.dh_parameters is None:
        raise RuntimeError(
            f"NOVA returned no DH parameters for motion group "
            f"'{stream_config.motion_group}' on controller "
            f"'{stream_config.controller}'."
        )

    return compute_forward_kinematics_chain(
        dh_parameters=description.dh_parameters,
        dh_unit_to_stage_unit_factor=1,
        joint_values_rad=[float(value) for value in state.joint_position],
        kinematic_chain_offset=getattr(description, "kinematic_chain_offset", None),
    )


def _pose_collider_in_link_frame(
    collider: collision_shapes.Collider,
    world_to_base: np.ndarray,
    base_to_link: np.ndarray,
) -> None:
    """Rewrite a swept collider's world pose into the link frame, in place."""
    world_pose = collider_pose_values(collider)
    collider_in_link = base_to_link @ world_to_base @ pose_to_matrix(world_pose)
    link_relative_pose = matrix_to_pose(collider_in_link)
    collider.pose.position = link_relative_pose[:3]
    collider.pose.orientation = link_relative_pose[3:]
