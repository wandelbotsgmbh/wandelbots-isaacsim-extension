"""``nova_sdk.io`` on a stand-in for nova-sim-sdk's ``IoService``: values
and their types, pausing with the timeline, closing, the sign-in the service
is made with, and a subscription the instance refused."""

import asyncio
import math
import time
from types import SimpleNamespace
from typing import Optional
from unittest import mock

import nova_sim_sdk
import omni.kit.test

import wandelbots.omni.nova_sdk.io as nova_io
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.io import InstanceIo, IoSource

SUBSCRIBING = nova_sim_sdk.SubscriptionState.SUBSCRIBING
SUBSCRIBED = nova_sim_sdk.SubscriptionState.SUBSCRIBED
FAILED = nova_sim_sdk.SubscriptionState.FAILED
PAUSED = nova_sim_sdk.SubscriptionState.PAUSED
RESOLVER = SimpleNamespace(is_loaded=True)


class FakeSignIn:
    def __init__(self, host: str):
        self.target = nova_sim_sdk.NovaTarget(host=host, secure=True)


def _session(resolver) -> SimpleNamespace:
    """The session as ``InstanceIo`` uses it: the resolver and one sign-in
    per secure host."""
    sign_ins: dict[str, FakeSignIn] = {}

    def sign_in_for(host, secure):
        return sign_ins.setdefault(host, FakeSignIn(host)) if secure else None

    return SimpleNamespace(providers=resolver, sign_in_for=sign_in_for)


STORES = _session(RESOLVER)


class FakeSubscription:
    def __init__(self, service: "FakeService", ios: list[str]):
        self.service = service
        self.ios = ios
        self.closed = False
        self.current = SUBSCRIBED
        self.reason = None
        self.error = None
        self.changes: list = []
        self.resumes = 0

    def state(self):
        return SimpleNamespace(state=self.current, reason=self.reason, error=self.error)

    def pause(self):
        if self.current == FAILED:
            raise nova_sim_sdk.NovaError.InvalidState(message="failed")
        self.current = PAUSED

    def resume(self):
        if self.current == FAILED:
            raise nova_sim_sdk.NovaError.InvalidState(message="failed")
        self.resumes += 1
        self.current = SUBSCRIBED

    def initial_values(self):
        return {io: FakeService.values[io] for io in self.ios}

    def value(self, io):
        return FakeService.values.get(io)

    def take_change(self):
        return self.changes.pop(0) if self.changes else None

    def close(self):
        self.closed = True


class FakeService:
    """IoService made by ``from_sign_in``, or for a plain target; it keeps
    what it was made with."""

    made: list["FakeService"] = []
    values: dict = {}
    write_error: Optional[Exception] = None
    # Raised by the next writes, one each.
    write_errors: list[BaseException] = []
    write_seconds = 0.0
    writes_in_flight = 0
    # Raised by the next subscribes, one each.
    subscribe_errors: list[Exception] = []

    def __init__(self, target, sign_in=None):
        self.target = target
        self.sign_in = sign_in
        self.subscriptions: list[FakeSubscription] = []
        self.writes: list = []
        FakeService.made.append(self)

    @classmethod
    def from_sign_in(cls, sign_in):
        return cls(sign_in.target, sign_in)

    def begin_subscribe_controller(self, cell, controller, ios):
        return self._subscribe(ios)

    def begin_subscribe_bus(self, cell, ios):
        return self._subscribe(ios)

    def _subscribe(self, ios):
        if FakeService.subscribe_errors:
            raise FakeService.subscribe_errors.pop(0)
        subscription = FakeSubscription(self, ios)
        self.subscriptions.append(subscription)
        return subscription

    async def write_controller_async(self, cell, controller, values):
        await self._write(values)

    async def write_bus_async(self, cell, values):
        await self._write(values)

    async def _write(self, values):
        if FakeService.write_error is not None:
            raise FakeService.write_error
        if FakeService.write_errors:
            raise FakeService.write_errors.pop(0)
        FakeService.writes_in_flight += 1
        try:
            await asyncio.sleep(FakeService.write_seconds)
            self.writes.append(values)
        finally:
            FakeService.writes_in_flight -= 1


async def until(condition, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        await asyncio.sleep(0.01)
    return condition()


class FakeSdkTestCase(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        FakeService.made = []
        FakeService.write_error = None
        FakeService.write_errors = []
        FakeService.write_seconds = 0.0
        FakeService.writes_in_flight = 0
        FakeService.subscribe_errors = []
        FakeService.values = {
            "OUT#1": nova_sim_sdk.IoValue.BOOL(False),
            "reg1": nova_sim_sdk.IoValue.INTEGER(3),
        }
        self._patches = [
            mock.patch.object(nova_io.nova_sim_sdk, "IoService", FakeService),
            mock.patch.object(nova_io, "AUTH_RETRY_SECONDS", 0.0),
            mock.patch.object(nova_io, "RETRY_FIRST_SECONDS", 0.05),
        ]
        for patch in self._patches:
            patch.start()
        # Other tests may have stopped the timeline, which pauses the streams.
        nova_io.resume_all()

    async def tearDown(self):
        nova_io.close_all()
        for patch in self._patches:
            patch.stop()


CONTROLLER = IoSource("cell", "ctrl")
BUS = IoSource("cell")


class TestIoSubscriptionLifecycle(FakeSdkTestCase):
    async def test_a_dropped_watch_stops_watching(self):
        watch = nova_io.watch("host", False, CONTROLLER, ["OUT#1"])
        self.assertTrue(
            await until(lambda: FakeService.made and FakeService.made[0].subscriptions)
        )
        sdk_subscription = FakeService.made[0].subscriptions[0]

        del watch

        self.assertTrue(sdk_subscription.closed)

    async def test_a_pause_pauses_the_streams_and_play_resumes_them(self):
        watch = nova_io.watch("host", False, BUS, ["reg1"])
        self.assertTrue(await until(lambda: watch.value("reg1") == 3))
        subscription = FakeService.made[0].subscriptions[0]

        nova_io.pause_all()
        paused_value = watch.value("reg1")
        was_subscribed = watch.is_subscribed
        nova_io.resume_all()

        self.assertEqual(subscription.resumes, 1)
        self.assertFalse(subscription.closed)
        self.assertEqual(paused_value, 3)
        self.assertFalse(was_subscribed)
        self.assertTrue(watch.is_subscribed)
        self.assertEqual(len(FakeService.made[0].subscriptions), 1)

    async def test_a_change_made_while_paused_is_a_change_after_play(self):
        watch = nova_io.watch("host", False, CONTROLLER, ["OUT#1"])
        self.assertTrue(await until(lambda: watch.value("OUT#1") is False))

        nova_io.pause_all()
        FakeService.values["OUT#1"] = nova_sim_sdk.IoValue.BOOL(True)
        nova_io.resume_all()

        self.assertTrue(await until(lambda: watch.is_subscribed))
        self.assertEqual(watch.take_change(), ("OUT#1", True))

    async def test_changes_not_taken_before_a_pause_are_dropped_on_play(self):
        watch = nova_io.watch("host", False, CONTROLLER, ["OUT#1"])
        self.assertTrue(await until(lambda: watch.value("OUT#1") is False))
        FakeService.made[0].subscriptions[0].changes = [
            nova_sim_sdk.IoChange(io="OUT#1", value=nova_sim_sdk.IoValue.BOOL(value))
            for value in (True, False, True)
        ]

        nova_io.pause_all()
        nova_io.resume_all()

        self.assertTrue(await until(lambda: watch.is_subscribed))
        self.assertIsNone(watch.take_change())

    async def test_an_analog_value_kept_while_paused_is_no_change_after_play(self):
        FakeService.values["AI#1"] = nova_sim_sdk.IoValue.FLOAT(math.nan)
        FakeService.values["AI#2"] = nova_sim_sdk.IoValue.FLOAT(0.1 + 0.2)
        watch = nova_io.watch("host", False, CONTROLLER, ["AI#1", "AI#2"])
        self.assertTrue(await until(lambda: watch.value("AI#2") is not None))

        nova_io.pause_all()
        FakeService.values["AI#2"] = nova_sim_sdk.IoValue.FLOAT(0.3)
        nova_io.resume_all()

        self.assertTrue(await until(lambda: watch.is_subscribed))
        self.assertIsNone(watch.take_change())

    async def test_a_watch_made_while_paused_waits_for_play(self):
        nova_io.pause_all()
        watch = nova_io.watch("host", False, CONTROLLER, ["OUT#1"])
        await until(lambda: False, timeout=0.1)
        watched_while_paused = sum(len(made.subscriptions) for made in FakeService.made)

        nova_io.resume_all()

        self.assertEqual(watched_while_paused, 0)
        self.assertTrue(await until(lambda: watch.value("OUT#1") is False))

    async def test_changes_come_in_order_with_their_type(self):
        watch = nova_io.watch("host", False, CONTROLLER, ["OUT#1"])
        self.assertTrue(await until(lambda: watch.value("OUT#1") is not None))
        sdk_subscription = FakeService.made[0].subscriptions[0]
        sdk_subscription.changes = [
            nova_sim_sdk.IoChange(io="OUT#1", value=nova_sim_sdk.IoValue.BOOL(True)),
            nova_sim_sdk.IoChange(io="OUT#1", value=nova_sim_sdk.IoValue.BOOL(False)),
        ]

        taken = [watch.take_change(), watch.take_change()]

        self.assertEqual(taken, [("OUT#1", True), ("OUT#1", False)])
        self.assertIs(type(taken[0][1]), bool)
        self.assertIsNone(watch.take_change())

    async def test_an_integer_stays_an_integer(self):
        watch = nova_io.watch("host", False, BUS, ["reg1"])

        self.assertTrue(await until(lambda: watch.value("reg1") is not None))

        self.assertIs(type(watch.value("reg1")), int)

    async def test_close_all_ends_every_watch(self):
        watch = nova_io.watch("host", False, CONTROLLER, ["OUT#1"])
        self.assertTrue(await until(lambda: watch.value("OUT#1") is not None))

        nova_io.close_all()

        self.assertTrue(FakeService.made[0].subscriptions[0].closed)

    async def test_no_new_instance_is_made_after_close_all_until_play(self):
        nova_io.close_all()

        with self.assertRaises(NovaSdkError):
            await nova_io.value_type("host", False, CONTROLLER, "OUT#1")
        nova_io.resume_all()

        self.assertIsNotNone(nova_io.instance_io("host", False))

    async def test_pausing_and_closing_count_as_stops(self):
        stops = nova_io.stop_count()

        nova_io.pause_all()
        nova_io.resume_all()
        nova_io.close_all()

        self.assertEqual(nova_io.stop_count(), stops + 2)


class TestIoSignIn(FakeSdkTestCase):
    async def test_the_service_shares_the_hosts_sign_in(self):
        instance = InstanceIo("host", True, STORES)
        instance.watch(BUS, ["reg1"])

        self.assertTrue(await until(lambda: FakeService.made))

        service = FakeService.made[0]
        self.assertIs(service.sign_in, STORES.sign_in_for("host", True))
        self.assertEqual((service.target.host, service.target.secure), ("host", True))
        self.assertIsNone(service.target.token)
        instance.close()

    async def test_a_plain_connection_has_no_sign_in(self):
        instance = InstanceIo("host", False, STORES)
        instance.watch(BUS, ["reg1"])

        self.assertTrue(await until(lambda: FakeService.made))

        service = FakeService.made[0]
        self.assertIsNone(service.sign_in)
        self.assertEqual((service.target.host, service.target.secure), ("host", False))
        instance.close()

    async def test_a_plain_connection_sends_the_host_validate_host_gives(self):
        instance = nova_io.instance_io("http://NOVA:8080/", False)
        instance.watch(BUS, ["reg1"])

        self.assertTrue(await until(lambda: FakeService.made))

        self.assertEqual(FakeService.made[0].target.host, "nova:8080")

    async def test_a_plain_connection_to_a_url_with_a_path_is_refused(self):
        with mock.patch.object(nova_io.carb, "log_error"):
            watch = nova_io.watch("http://nova/api", False, BUS, ["reg1"])
            self.assertTrue(await until(lambda: watch.failure is not None))

        self.assertEqual(FakeService.made, [])

    async def test_the_providers_are_listed_before_the_service_takes_a_token(self):
        calls = []
        stores = _session(SimpleNamespace(is_loaded=False))
        instances_api = mock.MagicMock()
        instances_api.get_auth_config_id_from_host.side_effect = lambda host: (
            calls.append(("listed", host))
        )
        made = FakeService.from_sign_in.__func__

        def from_sign_in(cls, *args):
            calls.append(("service", None))
            return made(cls, *args)

        with (
            mock.patch(
                "wandelbots.omni.instances.instances_api.get_instances_api",
                return_value=instances_api,
            ),
            mock.patch.object(FakeService, "from_sign_in", classmethod(from_sign_in)),
        ):
            instance = InstanceIo("host", True, stores)
            instance.watch(BUS, ["reg1"])
            self.assertTrue(await until(lambda: FakeService.made))

        self.assertEqual(calls, [("listed", "host"), ("service", None)])
        instance.close()

    async def test_a_plain_connection_lists_no_providers(self):
        stores = _session(SimpleNamespace(is_loaded=False))
        with mock.patch(
            "wandelbots.omni.instances.instances_api.get_instances_api"
        ) as instances_api:
            instance = InstanceIo("host", False, stores)
            instance.watch(BUS, ["reg1"])
            self.assertTrue(await until(lambda: FakeService.made))

        instances_api.assert_not_called()
        instance.close()

    async def test_a_write_the_service_could_not_renew_raises(self):
        FakeService.write_error = nova_sim_sdk.NovaError.Auth(
            message="refused", status=401
        )
        instance = InstanceIo("host", True, STORES)

        with self.assertRaises(NovaSdkError):
            await instance.write(BUS, {"reg1": 1})
        instance.close()

    async def test_a_subscription_that_failed_on_auth_is_made_again(self):
        instance = InstanceIo("host", True, STORES)
        watch = instance.watch(BUS, ["reg1"])
        self.assertTrue(await until(lambda: watch.is_subscribed))
        refused = FakeService.made[0].subscriptions[0]
        refused.current = FAILED
        refused.reason = nova_sim_sdk.StreamReason.AUTH
        refused.error = "the token was refused"

        self.assertTrue(
            await until(
                lambda: (
                    watch.is_subscribed and len(FakeService.made[0].subscriptions) == 2
                )
            )
        )

        self.assertTrue(refused.closed)
        self.assertIsNone(watch.failure)
        self.assertEqual(len(FakeService.made), 1)
        instance.close()

    async def test_a_subscription_that_failed_otherwise_stays_failed(self):
        instance = InstanceIo("host", True, STORES)
        watch = instance.watch(BUS, ["reg1"])
        self.assertTrue(await until(lambda: watch.is_subscribed))
        failed = FakeService.made[0].subscriptions[0]
        failed.current = FAILED
        failed.reason = nova_sim_sdk.StreamReason.NOT_FOUND
        failed.error = "no such IO"

        self.assertEqual(watch.failure, "no such IO")

        self.assertFalse(watch.is_subscribed)
        self.assertEqual(len(FakeService.made[0].subscriptions), 1)
        instance.close()

    async def test_a_failed_subscription_is_made_again_on_play(self):
        instance = InstanceIo("host", True, STORES)
        watch = instance.watch(BUS, ["reg1"])
        self.assertTrue(await until(lambda: watch.is_subscribed))
        failed = FakeService.made[0].subscriptions[0]
        failed.current = FAILED
        failed.reason = nova_sim_sdk.StreamReason.NOT_FOUND

        instance.pause()
        instance.resume()

        self.assertEqual(len(FakeService.made[0].subscriptions), 2)
        self.assertTrue(await until(lambda: watch.is_subscribed))
        instance.close()

    async def test_a_subscription_that_timed_out_is_made_again_after_a_delay(self):
        instance = InstanceIo("host", True, STORES)
        watch = instance.watch(BUS, ["reg1"])
        self.assertTrue(await until(lambda: watch.is_subscribed))
        failed = FakeService.made[0].subscriptions[0]
        failed.current = FAILED
        failed.reason = nova_sim_sdk.StreamReason.TIMEOUT
        failed.error = "timed out"

        self.assertEqual(watch.failure, "timed out")
        made_at_once = len(FakeService.made[0].subscriptions)

        self.assertEqual(made_at_once, 1)
        self.assertTrue(failed.closed)
        self.assertTrue(
            await until(
                lambda: (
                    watch.is_subscribed and len(FakeService.made[0].subscriptions) == 2
                )
            )
        )
        self.assertIsNone(watch.failure)
        instance.close()

    async def test_an_unknown_io_is_not_made_again_on_its_own(self):
        instance = InstanceIo("host", True, STORES)
        watch = instance.watch(BUS, ["reg1"])
        self.assertTrue(await until(lambda: watch.is_subscribed))
        failed = FakeService.made[0].subscriptions[0]
        failed.current = FAILED
        failed.reason = nova_sim_sdk.StreamReason.NOT_FOUND

        await until(lambda: watch.is_subscribed, timeout=0.3)

        self.assertEqual(len(FakeService.made[0].subscriptions), 1)
        instance.close()

    async def test_a_subscription_refused_at_once_is_begun_again(self):
        FakeService.subscribe_errors = [
            nova_sim_sdk.NovaError.InvalidState(message="the service is busy")
        ]
        instance = InstanceIo("host", True, STORES)

        with mock.patch.object(nova_io.carb, "log_warn"):
            watch = instance.watch(BUS, ["reg1"])
            self.assertTrue(await until(lambda: watch.is_subscribed))

        self.assertIsNone(watch.failure)
        self.assertEqual(len(FakeService.made[0].subscriptions), 1)
        instance.close()

    async def test_watches_report_it_when_no_service_can_be_made(self):
        def refused(host, secure):
            raise nova_sim_sdk.NovaError.Auth(message="refused", status=401)

        stores = SimpleNamespace(providers=RESOLVER, sign_in_for=refused)
        instance = InstanceIo("host", True, stores)

        with mock.patch.object(nova_io.carb, "log_error"):
            watch = instance.watch(BUS, ["reg1"])
            self.assertTrue(await until(lambda: watch.failure is not None))

        self.assertIn("host", watch.failure)
        self.assertFalse(watch.is_subscribed)
        instance.close()

    async def test_a_service_refused_at_first_is_made_once_the_user_signs_in(self):
        signed_in = []

        def sign_in_for(host, secure):
            if not signed_in:
                raise nova_sim_sdk.NovaError.Auth(message="refused", status=401)
            return STORES.sign_in_for(host, secure)

        stores = SimpleNamespace(providers=RESOLVER, sign_in_for=sign_in_for)
        instance = InstanceIo("host", True, stores)

        with mock.patch.object(nova_io.carb, "log_error") as log_error:
            watch = instance.watch(BUS, ["reg1"])
            self.assertTrue(await until(lambda: watch.failure is not None))
            await until(lambda: watch.failure is None, timeout=0.3)
            signed_in.append(True)
            self.assertTrue(await until(lambda: watch.value("reg1") == 3))

        self.assertEqual(log_error.call_count, 1)
        instance.close()

    async def test_watches_report_a_host_the_session_refuses(self):
        def refused(host, secure):
            raise NovaSdkError("the host is empty")

        stores = SimpleNamespace(providers=RESOLVER, sign_in_for=refused)
        instance = InstanceIo("host", True, stores)

        with mock.patch.object(nova_io.carb, "log_error"):
            watch = instance.watch(BUS, ["reg1"])
            self.assertTrue(await until(lambda: watch.failure is not None))

        self.assertIn("host", watch.failure)
        self.assertEqual(FakeService.made, [])
        instance.close()


class TestIoWrites(FakeSdkTestCase):
    def _written(self) -> list:
        return [values["GO#1"] for made in FakeService.made for values in made.writes]

    async def _write_slowly_and_wait_for_the_first(self, instance: InstanceIo) -> None:
        FakeService.write_seconds = 0.1
        instance.write_in_background(CONTROLLER, "GO#1", 1)
        self.assertTrue(await until(lambda: FakeService.writes_in_flight == 1))

    async def test_the_value_handed_over_last_lands_after_a_slow_write(self):
        instance = nova_io.instance_io("host", False)
        await self._write_slowly_and_wait_for_the_first(instance)

        # Two nodes on one IO: the first hands over 2, the second 0 after it.
        instance.write_in_background(CONTROLLER, "GO#1", 2)
        instance.write_in_background(CONTROLLER, "GO#1", 0)

        self.assertTrue(await until(lambda: self._written() == [1, 0]))
        await asyncio.sleep(0.15)
        self.assertEqual(self._written(), [1, 0])

    async def test_a_pause_drops_the_writes_still_waiting(self):
        instance = nova_io.instance_io("host", False)
        await self._write_slowly_and_wait_for_the_first(instance)
        instance.write_in_background(CONTROLLER, "GO#1", 2)

        nova_io.pause_all()
        instance.write_in_background(CONTROLLER, "GO#1", 3)
        self.assertTrue(await until(lambda: FakeService.writes_in_flight == 0))
        await asyncio.sleep(0.15)
        written_while_stopped = self._written()
        nova_io.resume_all()
        instance.write_in_background(CONTROLLER, "GO#1", 4)

        self.assertEqual(written_while_stopped, [1])
        self.assertTrue(await until(lambda: self._written() == [1, 4]))

    async def test_a_value_handed_over_after_play_lands_after_a_slow_write(self):
        instance = nova_io.instance_io("host", False)
        await self._write_slowly_and_wait_for_the_first(instance)

        # The write to 1 is still under way through the pause and the PLAY.
        nova_io.pause_all()
        nova_io.resume_all()
        instance.write_in_background(CONTROLLER, "GO#1", 5)

        self.assertTrue(await until(lambda: self._written() == [1, 5]))

    async def test_a_failed_write_does_not_stop_later_writes(self):
        instance = nova_io.instance_io("host", False)
        FakeService.write_errors = [
            nova_sim_sdk.NovaError.InvalidState(message="refused"),
            asyncio.CancelledError(),
        ]

        with mock.patch.object(nova_io.carb, "log_error") as log_error:
            for _ in range(3):
                instance.write_in_background(CONTROLLER, "GO#1", 4)
                await asyncio.sleep(0.1)

        self.assertEqual(log_error.call_count, 1)
        self.assertTrue(await until(lambda: self._written() == [4]))
