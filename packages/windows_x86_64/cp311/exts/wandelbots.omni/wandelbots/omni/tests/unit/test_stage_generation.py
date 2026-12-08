"""One opening of a stage is told from another, also when both come from the
same file, so a late answer never lands in a stage it was not asked for."""

import asyncio
import os
import tempfile
from unittest.mock import patch

import omni.kit.test
import omni.usd
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

import wandelbots.omni.ui.instances.safety.safety_zone_service as safety_zone_service_module
import wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service as joint_limit_service_module
from wandelbots.omni.core.joint_limits.limits import JointLimit
from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.core.safety.zones import SafetyZone
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.ui.instances.safety.safety_zone_service import SafetyZoneService
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service import (
    JointLimitService,
)
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.visualization.joint_limits import joint_limits_owner
from wandelbots.omni.visualization.safety_zones import safety_zones_owner

ROBOT = "/World/robot"


def _robot_stage(stage: Usd.Stage) -> None:
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, ROBOT)
    UsdGeom.Xform.Define(stage, f"{ROBOT}/link_0")
    UsdGeom.Xform.Define(stage, f"{ROBOT}/link_1")
    joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/joint_1")
    joint.CreateAxisAttr("Z")
    joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
    joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
    MotionGroupConfiguration(
        name="0@controller",
        prim_path=ROBOT,
        enabled=True,
        motion_stream_configuration=MotionStreamConfiguration(
            host="nova.example.com",
            secure_connection=False,
            cell="cell",
            controller="controller",
            motion_group="0@controller",
        ),
    ).apply_to_prim(stage)


async def _save_robot_file(directory: str) -> str:
    context = omni.usd.get_context()
    await context.new_stage_async()
    _robot_stage(context.get_stage())
    path = os.path.join(directory, "robot.usda")
    await context.save_as_stage_async(path)
    return path


def _config() -> MotionGroupConfiguration:
    stage = omni.usd.get_context().get_stage()
    config = get_motion_group_configuration_from_prim(stage.GetPrimAtPath(ROBOT))
    assert config is not None
    return config


class TestStageIdentity(omni.kit.test.AsyncTestCase):
    async def test_two_stages_composed_from_one_root_layer_differ(self):
        layer = Sdf.Layer.CreateAnonymous("shared.usda")
        first, second = Usd.Stage.Open(layer), Usd.Stage.Open(layer)
        self.assertNotEqual(
            SceneUtils.stage_identity(first), SceneUtils.stage_identity(second)
        )

    async def test_the_same_file_opened_again_is_another_stage(self):
        with tempfile.TemporaryDirectory() as directory:
            path = await _save_robot_file(directory)
            await omni.usd.get_context().open_stage_async(path)
            first = SceneUtils.stage_identity()
            await omni.usd.get_context().open_stage_async(path)
            self.assertNotEqual(first, SceneUtils.stage_identity())
            await omni.usd.get_context().new_stage_async()

    async def test_the_identity_does_not_change_while_the_stage_stays_open(self):
        await omni.usd.get_context().new_stage_async()
        self.assertEqual(SceneUtils.stage_identity(), SceneUtils.stage_identity())


class TestLateAnswersAcrossAReopenedFile(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._directory = tempfile.TemporaryDirectory()
        self.path = await _save_robot_file(self._directory.name)
        await omni.usd.get_context().open_stage_async(self.path)
        self.release = asyncio.Event()

        async def fetch_zones(_stream):
            await self.release.wait()
            return SafetyZoneSet(
                zones=[SafetyZone(zone_id="1", name="", parts=())], mounting=None
            )

        async def fetch_limits(_stream, names):
            await self.release.wait()
            return [JointLimit(name, -1.0, 1.0) for name in names]

        self._patches = [
            patch.object(safety_zone_service_module, "fetch_safety_zones", fetch_zones),
            patch.object(
                joint_limit_service_module, "fetch_joint_limits", fetch_limits
            ),
            patch.object(
                joint_limit_service_module,
                "motion_group_joint_paths",
                lambda _prim: [f"{ROBOT}/joint_1"],
            ),
        ]
        for started in self._patches:
            started.start()

    async def tearDown(self):
        self.release.set()
        for started in self._patches:
            started.stop()
        await omni.usd.get_context().new_stage_async()
        self._directory.cleanup()

    async def _reopen(self):
        await omni.usd.get_context().open_stage_async(self.path)

    async def test_a_late_zone_show_does_not_draw_into_the_reopened_file(self):
        service = SafetyZoneService()
        self.addCleanup(service.destroy)
        config = _config()
        pending = asyncio.ensure_future(service.show(config, True))
        await asyncio.sleep(0)
        await self._reopen()
        self.release.set()

        self.assertFalse(await pending)

        stage = omni.usd.get_context().get_stage()
        self.assertIsNone(safety_zones_owner(stage, ROBOT))

    async def test_a_late_joint_limit_show_does_not_draw_into_the_reopened_file(self):
        service = JointLimitService()
        self.addCleanup(service.stop_following)
        config = _config()
        pending = asyncio.ensure_future(service.show(config, True))
        await asyncio.sleep(0)
        await self._reopen()
        self.release.set()

        self.assertFalse(await pending)

        stage = omni.usd.get_context().get_stage()
        self.assertIsNone(joint_limits_owner(stage, ROBOT))

    async def test_a_late_joint_limit_redraw_does_not_touch_the_reopened_file(self):
        service = JointLimitService()
        self.addCleanup(service.stop_following)
        self.release.set()
        await service.show(_config(), True)
        self.release.clear()
        pending = asyncio.ensure_future(service.redraw(_config()))
        await asyncio.sleep(0)
        await self._reopen()
        stage = omni.usd.get_context().get_stage()
        before = joint_limits_owner(stage, ROBOT)
        self.release.set()

        await pending

        self.assertEqual(before, joint_limits_owner(stage, ROBOT))

    async def test_the_limits_read_for_one_opening_are_not_found_in_the_next(self):
        service = JointLimitService()
        self.addCleanup(service.stop_following)
        self.release.set()
        await service.load(_config())
        self.assertTrue(service.has_loaded(_config()))
        await self._reopen()
        self.assertFalse(service.has_loaded(_config()))
