import asyncio
import gc
from contextlib import contextmanager

import omni.kit.app
import omni.kit.test
import omni.usd
from pxr import Sdf, Usd, UsdGeom

from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.ui.instances.models.motion_group_enabled_model import (
    MotionGroupEnabledModel,
)


class TestMotionGroupBoolModelPathGuard(omni.kit.test.AsyncTestCase):
    @contextmanager
    def use_test_stage(self):
        stage: Usd.Stage = Usd.Stage.CreateInMemory("TestMotionGroupBoolModel")
        self.assertIsNotNone(stage)
        with use_stage(stage):
            yield stage

    async def test_ill_formed_path_never_subscribes_and_reads_off(self):
        # The stored configuration may carry a motion group id where a prim
        # path is expected; such strings are not valid Sdf paths.
        ill_formed_path = "0123-motion-group-id"
        self.assertFalse(bool(Sdf.Path.IsValidPathString(ill_formed_path)))

        with self.use_test_stage():
            model = MotionGroupEnabledModel(ill_formed_path)

            self.assertFalse(model.is_backed)
            self.assertIsNone(model._change_subscription)
            self.assertFalse(model.get_value_as_bool())

    async def test_ill_formed_path_write_snaps_back(self):
        with self.use_test_stage():
            model = MotionGroupEnabledModel("motion group 1")

            # A user (or a still-enabled widget) flips the switch: the write
            # is a no-op, so the model must snap back instead of rendering a
            # state that never reached USD.
            model.set_value(True)

            self.assertFalse(model.get_value_as_bool())

    async def test_valid_path_without_prim_write_snaps_back(self):
        with self.use_test_stage():
            model = MotionGroupEnabledModel("/World/does_not_exist")

            self.assertTrue(model.is_backed)
            model.set_value(True)  # must neither raise nor stick

            self.assertFalse(model.get_value_as_bool())

    async def test_valid_path_without_prim_reads_off_without_raising(self):
        # A deleted motion group prim: HasAPI on the invalid prim raises
        # "Accessed invalid null prim" unless the model guards the lookup.
        with self.use_test_stage():
            model = MotionGroupEnabledModel("/World/deleted_motion_group")

            self.assertIsNone(model.motion_group_configuration)
            self.assertFalse(model._get_prim_value())


class TestMotionGroupBoolModelOutlivingItsStage(omni.kit.test.AsyncTestCase):
    """A model left over from a closed stage stops watching its prim, and the USD
    watcher still finishes calling everyone else who watches that prim."""

    async def setUp(self):
        self._errors: list[dict] = []
        self._loop = asyncio.get_event_loop()
        self._previous_handler = self._loop.get_exception_handler()
        self._loop.set_exception_handler(
            lambda _loop, context: self._errors.append(context)
        )

    async def tearDown(self):
        self._loop.set_exception_handler(self._previous_handler)
        await omni.usd.get_context().new_stage_async()

    async def test_a_change_of_its_prim_raises_no_error(self):
        await omni.usd.get_context().new_stage_async()
        stale = MotionGroupEnabledModel("/World/robot")
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        prim = UsdGeom.Xform.Define(stage, "/World/robot").GetPrim()
        changes: list = []
        _watch = omni.usd.get_watcher().subscribe_to_change_info_path(
            "/World/robot", changes.append
        )
        attribute = prim.CreateAttribute("test:value", Sdf.ValueTypeNames.Int)
        for value in range(1, 4):
            attribute.Set(value)
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
        gc.collect()

        self.assertIsNone(stale.motion_group_configuration)
        self.assertEqual([], [error.get("message") for error in self._errors])
        self.assertTrue(changes)
