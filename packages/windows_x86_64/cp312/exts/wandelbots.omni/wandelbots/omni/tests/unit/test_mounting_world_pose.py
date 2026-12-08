"""The mounting sent to NOVA is the world pose of the robot's link_0.

A robot below a moved parent, such as a MiR, has to be mounted at its world
pose, or NOVA plans everything offset by the parent's transform. Both places
that send a mounting are pinned here: `Create > Wandelbots NOVA > Mounting in
NOVA` and the virtual controller created on connect.
"""

import math
from contextlib import asynccontextmanager, contextmanager
from types import SimpleNamespace
from unittest import mock

import omni.kit.test
import wandelbots.usd as wb_schema
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from wandelbots.omni.instances.models import NOVACustomInstance
from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.ui.create_context_menu.robot import send_mounting_to_nova
from wandelbots.omni.ui.instances.articulations import virtual_controller_service

ROBOT_PATH = "/World/mir/robot"
STAGE_UNITS = {"metre": 1.0, "centimetre": 0.01}

# Parent 2 m along x, 1 m along y, 0.5 m up and turned a quarter about z. The
# robot sits 0.1 m along the parent's x, link_0 another 0.2 m up. The quarter
# turn moves the robot's offset onto world y.
EXPECTED_POSITION_MILLIMETERS = [2000.0, 1100.0, 700.0]
EXPECTED_ROTATION_VECTOR = [0.0, 0.0, math.pi / 2]
# Without link_0 the robot prim itself, 0.2 m lower.
EXPECTED_POSITION_WITHOUT_LINK_0_MILLIMETERS = [2000.0, 1100.0, 500.0]


async def _no_api_configuration():
    return None


def _define_xform(stage: Usd.Stage, path: str, translation_meters, meters_per_unit):
    xformable = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, path))
    xformable.AddTranslateOp().Set(
        Gf.Vec3d(*(value / meters_per_unit for value in translation_meters))
    )
    return xformable


@contextmanager
def robot_on_turned_parent(meters_per_unit: float, with_link_0: bool = True):
    stage = Usd.Stage.CreateInMemory("TestMountingWorldPose")
    UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    parent = _define_xform(stage, "/World/mir", (2.0, 1.0, 0.5), meters_per_unit)
    parent.AddRotateZOp().Set(90.0)
    robot = _define_xform(stage, ROBOT_PATH, (0.1, 0.0, 0.0), meters_per_unit)
    wb_schema.MotionGroupAPI.Apply(robot.GetPrim())
    if with_link_0:
        link_0 = _define_xform(
            stage, f"{ROBOT_PATH}/link_0", (0.0, 0.0, 0.2), meters_per_unit
        )
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
    with use_stage(stage):
        yield robot.GetPrim()


class _MountingRecorder:
    """Stands in for the NOVA VirtualControllerApi and keeps every mounting call."""

    calls: list[dict] = []

    def __init__(self, api_client):
        pass

    async def set_virtual_controller_mounting(self, **kwargs):
        _MountingRecorder.calls.append(kwargs)


@asynccontextmanager
async def _api_client(_configuration):
    yield None


def _motion_group_configuration(_prim):
    stream = SimpleNamespace(
        host="nova.invalid",
        cell="cell",
        controller="kuka",
        motion_group="0@kuka",
        get_api_configuration=lambda: None,
        get_api_configuration_async=_no_api_configuration,
    )
    return SimpleNamespace(motion_stream_configuration=stream)


def _reachable_instances():
    instance = SimpleNamespace(is_reachable=True)
    return SimpleNamespace(
        find_instance_by_host_async=mock.AsyncMock(return_value=instance),
        instances_api=SimpleNamespace(probe_instance=mock.AsyncMock(return_value=True)),
    )


class TestMountingWorldPose(omni.kit.test.AsyncTestCase):
    def setUp(self):
        _MountingRecorder.calls = []

    def _assert_world_pose(
        self, position, orientation, expected_position=EXPECTED_POSITION_MILLIMETERS
    ):
        for want, have in zip(expected_position, position):
            self.assertAlmostEqual(want, have, delta=1e-3)
        for want, have in zip(EXPECTED_ROTATION_VECTOR, orientation):
            self.assertAlmostEqual(want, have, delta=1e-6)

    async def test_mounting_in_nova_sends_the_world_pose_of_link_0(self):
        for label, meters_per_unit in STAGE_UNITS.items():
            _MountingRecorder.calls = []
            with (
                self.subTest(stage=label),
                robot_on_turned_parent(meters_per_unit) as robot,
                mock.patch.multiple(
                    send_mounting_to_nova,
                    wb_v2=SimpleNamespace(VirtualControllerApi=_MountingRecorder),
                    get_api_client_from_config=_api_client,
                    get_motion_group_configuration_from_prim=_motion_group_configuration,
                    NOVAInstancesService=_reachable_instances,
                ),
            ):
                await send_mounting_to_nova.create_nova_mounting_from_payload(
                    {"prim_list": [robot]}
                )

                self.assertEqual(1, len(_MountingRecorder.calls))
                coordinate_system = _MountingRecorder.calls[0]["coordinate_system"]
                self.assertEqual("world", coordinate_system.reference_coordinate_system)
                self._assert_world_pose(
                    coordinate_system.position, coordinate_system.orientation
                )

    async def test_connect_creates_the_controller_at_the_world_pose_of_link_0(self):
        for label, meters_per_unit in STAGE_UNITS.items():
            created = mock.AsyncMock(return_value="0@kuka")
            with (
                self.subTest(stage=label),
                robot_on_turned_parent(meters_per_unit) as robot,
                mock.patch.object(
                    virtual_controller_service, "create_virtual_controller", created
                ),
            ):
                await virtual_controller_service.create_virtual_controller_for_prim(
                    instance=NOVACustomInstance(
                        host="nova.invalid", name="nova.invalid", is_reachable=False
                    ),
                    cell="cell",
                    controller_name="kuka",
                    robot_configuration="kuka-kr10-r900-2",
                    manufacturer_str="kuka",
                    prim=robot,
                    define_mounting=True,
                )

                arguments = created.await_args.kwargs
                self.assertEqual(ROBOT_PATH, arguments["mounting_coordinate_system"])
                self._assert_world_pose(
                    arguments["mounting_position"], arguments["mounting_orientation"]
                )

    async def test_without_link_0_the_robot_prim_is_the_mounting(self):
        with (
            robot_on_turned_parent(1.0, with_link_0=False) as robot,
            mock.patch.multiple(
                send_mounting_to_nova,
                wb_v2=SimpleNamespace(VirtualControllerApi=_MountingRecorder),
                get_api_client_from_config=_api_client,
                get_motion_group_configuration_from_prim=_motion_group_configuration,
                NOVAInstancesService=_reachable_instances,
            ),
        ):
            await send_mounting_to_nova.create_nova_mounting_from_payload(
                {"prim_list": [robot]}
            )

            coordinate_system = _MountingRecorder.calls[0]["coordinate_system"]
            self._assert_world_pose(
                coordinate_system.position,
                coordinate_system.orientation,
                EXPECTED_POSITION_WITHOUT_LINK_0_MILLIMETERS,
            )
