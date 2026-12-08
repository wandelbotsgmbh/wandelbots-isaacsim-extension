from .ui import ui_router
from .manipulators import motion_groups_router
from .periphery import cameras_router
from .stage import stage_router, collision_world_router
from .teaching import (
    teaching_router,
    command_routine_planner_router,
    legacy_trajectory_planner_router,
)
from .trajectory import trajectory_router
from .prims import prims_router, colliders_router
from .nucleus import nucleus_router
from .robot_overlay import robot_overlay_router

__all__ = [
    "prims_router",
    "cameras_router",
    "stage_router",
    "teaching_router",
    "command_routine_planner_router",
    "legacy_trajectory_planner_router",
    "ui_router",
    "motion_groups_router",
    "trajectory_router",
    "collision_world_router",
    "colliders_router",
    "nucleus_router",
    "robot_overlay_router",
]
