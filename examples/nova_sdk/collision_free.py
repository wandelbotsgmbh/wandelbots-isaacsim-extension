import asyncio
import os

from dotenv import load_dotenv
import numpy as np

import nova
from nova import Nova, api, run_program
from nova.actions import Action
from nova.actions.motions import collision_free
from nova.cell import virtual_controller
from nova.program import ProgramPreconditions
from nova.types import MotionSettings, Pose
import wandelbots_isaacsim_api as isaac_sim_api
import wandelbots_isaacsim_api.collision.utils as collision_utils


async def build_collision_world(
    nova: Nova,
    cell_name: str,
    motion_group_description: api.models.MotionGroupDescription,
) -> str:
    store_collision_components_api = nova.api.store_collision_components_api
    store_collision_setups_api = nova.api.store_collision_setups_api
    motion_group_models_api = nova.api.motion_group_models_api

    # wandelbots-nova 5 wraps the model name in a RootModel, 6 returns the string.
    motion_group_model = getattr(
        motion_group_description.motion_group_model,
        "root",
        motion_group_description.motion_group_model,
    )
    scene_colliders: dict[str, api.models.Collider] = dict()

    # Sweep all colliders around the robot (which is located at 0,0,0)
    async with isaac_sim_api.ApiClient(
        isaac_sim_api.Configuration(host=os.environ["ISAACSIM_API_URL"])
    ) as isaac_sim_api_client:
        scene_colliders = await collision_utils.sweep_colliders(
            isaac_sim_api_client,
            isaac_sim_api.models.SphereSweepParameters(
                sweep_type="sphere",
                radius=100,
                position=[0, 0, 0],
                direction=[0, 0, 1],
            ),
        )

        print(f"{len(scene_colliders.keys())} colliders found in Isaac Sim")

    # The api does not allow slashes in the collider names, so we replace them with underscores
    for collider_id, collider in scene_colliders.items():
        await store_collision_components_api.store_collider(
            cell=cell_name,
            collider=collider_id.replace("/", "_"),
            collider2=collider,
        )

    # define TCP collider geometry
    # The colliders can be used from the sweep as well, but this needs some offset
    tool_collider = api.models.Collider(
        shape=api.models.Box(
            size_x=100,
            size_y=100,
            size_z=100,
            shape_type="box",
            box_type=api.models.BoxType.FULL,
        )
    )
    await store_collision_components_api.store_collision_tool(
        cell=cell_name, tool="tool_box", request_body={"tool_collider": tool_collider}
    )

    # define robot link geometries
    robot_link_colliders = (
        await motion_group_models_api.get_motion_group_collision_model(
            motion_group_model=motion_group_model
        )
    )
    await store_collision_components_api.store_collision_link_chain(
        cell=cell_name, link_chain="robot_links", collider=robot_link_colliders
    )

    # assemble scene
    collision_setup = api.models.CollisionSetup(
        colliders=scene_colliders,
        link_chain=list(robot_link_colliders),
    )
    scene_id = "collision_scene"
    await store_collision_setups_api.store_collision_setup(
        cell=cell_name, setup="collision_scene", collision_setup=collision_setup
    )
    return scene_id


async def wait_for_motion_group(
    nova: Nova,
    cell_name: str,
    controller_name: str,
    motion_group: str,
    timeout_seconds: int = 120,
) -> None:
    for _ in range(timeout_seconds):
        state = await nova.api.controller_api.get_current_robot_controller_state(
            cell=cell_name, controller=controller_name
        )
        if any(group.motion_group == motion_group for group in state.motion_groups):
            return
        await asyncio.sleep(1)
    raise TimeoutError(f"{motion_group} is not back after {timeout_seconds} s")


@nova.program(
    name="collision_free_p2p",
    preconditions=ProgramPreconditions(
        controllers=[
            virtual_controller(
                name="ur10e",
                manufacturer=api.models.Manufacturer.UNIVERSALROBOTS,
                type="universalrobots-ur10e",
            )
        ],
        cleanup_controllers=False,
    ),
)
async def test(ctx: nova.ProgramContext) -> None:
    """
    Example of planning a collision free PTP motion with IsaacSim collision world.
    """
    nova = ctx.nova
    cell = nova.cell()
    controller = await cell.controller("ur10e")

    # Adjust mounting to the mounting of your robot in the scene
    await nova.api.virtual_robot_setup_api.set_virtual_controller_mounting(
        cell=cell.cell_id,
        controller=controller.id,
        motion_group=f"0@{controller.id}",
        coordinate_system=api.models.CoordinateSystem(
            name="mounting",
            coordinate_system="world",
            position=[0, 0, 0],
            orientation=[0, 0, 0],
            orientation_type=api.models.OrientationType.EULER_ANGLES_EXTRINSIC_XYZ,
        ),
    )

    # The controller restarts to apply the mounting. It drops its motion group
    # until it is up again, which can take longer than the restart takes to begin.
    await asyncio.sleep(5)
    await wait_for_motion_group(nova, cell.cell_id, controller.id, f"0@{controller.id}")

    # Connect to the controller and activate motion groups
    async with controller[0] as motion_group:
        tcp = "Flange"

        motion_group_description: api.models.MotionGroupDescription = (
            await motion_group.get_description()
        )
        collision_scene_id = await build_collision_world(
            nova, cell.cell_id, motion_group_description
        )

        store_collision_setups_api = nova.api.store_collision_setups_api
        collision_setup = await store_collision_setups_api.get_stored_collision_setup(
            cell=cell.cell_id, setup=collision_scene_id
        )

        # Pick some poses around colliders placed in the scene
        pose_0 = Pose((500, -900, 700, -np.pi, -0, 0))
        pose_1 = Pose((-400, 500, 150, np.pi, 0, 0))
        pose_2 = Pose((550, 500, 150, -np.pi, 0, 0))
        pose_3 = Pose((-500, -670, 220, -np.pi, 0, 0))

        poses_ordered = [pose_2, pose_1, pose_3, pose_0]

        actions: list[Action] = [
            collision_free(
                collision_setup=collision_setup,
                target=pose,
                settings=MotionSettings(tcp_velocity_limit=200),
            )
            for pose in poses_ordered
        ]

        joint_trajectory: api.models.JointTrajectory = api.models.JointTrajectory(
            joint_positions=[], times=[], locations=[]
        )

        joint_trajectory = await motion_group.plan(actions, tcp)

        motion_state_iter = motion_group.stream_execute(
            joint_trajectory,
            actions=actions,
            tcp=tcp,
        )
        print("Executing trajectory with collision avoidance")
        async for motion_state in motion_state_iter:
            pass
        print("Trajectory execution finished.")


if __name__ == "__main__":
    load_dotenv()
    run_program(test)
