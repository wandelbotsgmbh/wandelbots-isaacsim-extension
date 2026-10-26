import asyncio
import gc
from unittest import mock

import omni.kit.test

import wandelbots.omni.io.bus_io_stream_service as bus_io_stream_service
from wandelbots.omni.io.bus_io_stream_service import BusIOStream


def _ignore_change(io, value):
    pass


async def _let_unsubscribe_tasks_run():
    gc.collect()
    for _ in range(5):
        await asyncio.sleep(0)


class TestBusIOUnsubscribe(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stream = BusIOStream(api_configuration=mock.MagicMock(), cell="cell")

    async def test_two_subscriptions_of_one_io_unsubscribe_without_error(self):
        first = await self.stream.subscribe(["gripper_close"], _ignore_change)
        second = await self.stream.subscribe(["gripper_close"], _ignore_change)

        with mock.patch.object(bus_io_stream_service.carb, "log_error") as log_error:
            del first, second
            await _let_unsubscribe_tasks_run()

        log_error.assert_not_called()
        self.assertEqual({}, self.stream.io_subscriptions)
        self.assertEqual({}, self.stream.subscription_ios)

    async def test_io_stays_while_another_subscription_uses_it(self):
        first = await self.stream.subscribe(["gripper_close"], _ignore_change)
        second = await self.stream.subscribe(["gripper_close"], _ignore_change)

        del first
        await _let_unsubscribe_tasks_run()

        self.assertIn("gripper_close", self.stream.io_subscriptions)
        self.assertEqual([second.id], list(self.stream.subscription_ios))

    async def test_every_io_of_a_subscription_is_cleaned_up(self):
        first = await self.stream.subscribe(
            ["gripper_close", "gripper_open"], _ignore_change
        )
        second = await self.stream.subscribe(["gripper_close"], _ignore_change)

        del first, second
        await _let_unsubscribe_tasks_run()

        self.assertEqual({}, self.stream.io_subscriptions)
