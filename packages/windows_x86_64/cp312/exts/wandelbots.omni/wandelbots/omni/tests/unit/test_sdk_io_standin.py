"""Controller and bus IOs, the IO nodes and a token that changes against
nova-sim-sdk's stand-in NOVA instance.

Runs only when ``NOVA_STANDIN`` names the stand-in binary
(``nova-sim-standin`` from nova-sim-sdk's ``nova-sim-testkit``). Its IOs:
controller ``standin`` has ``OUT#1``..``OUT#4``, ``IN#1``..``IN#4``
(booleans), ``AO#1`` (float) and ``GO#1`` (integer); the bus of ``cell`` has
``reg1`` (integer) and ``coil1`` (bool).
"""

import atexit
import os
import ssl
import subprocess
import tempfile
import time
import unittest
import urllib.request
from types import SimpleNamespace
from typing import Optional
from unittest import mock

import nova_sim_sdk
import omni.kit.app
import omni.kit.test
import usdrt.Sdf

import wandelbots.omni.nova_sdk.io as nova_io
from wandelbots.omni.nova_sdk.io import InstanceIo, IoSource, IoValueType
from wandelbots.omni.ogn import io_nodes
from wandelbots.omni.ogn.nodes import OgnOnBusIOChange as on_bus_io_change_node
from wandelbots.omni.ogn.nodes import OgnOnIOChange as on_io_change_node
from wandelbots.omni.ogn.nodes import OgnReadBusIO as read_bus_io_node
from wandelbots.omni.ogn.nodes import OgnReadIO as read_io_node
from wandelbots.omni.ogn.nodes import OgnWriteBusIO as write_bus_io_node
from wandelbots.omni.ogn.nodes import OgnWriteIO as write_io_node

from .test_nova_sdk_io import until

STANDIN = os.environ.get("NOVA_STANDIN")
CELL = "cell"
CONTROLLER = "standin"
CONTROLLER_IOS = IoSource(CELL, CONTROLLER)
BUS_IOS = IoSource(CELL)
ROBOT = "/World/robot"


class StandInTestCase(omni.kit.test.AsyncTestCase):
    STANDIN_ARGS: list[str] = []

    async def setUp(self):
        # Port 0 lets the stand-in pick one; its first line names its host.
        self._process = subprocess.Popen(
            [STANDIN, "0", *self.STANDIN_ARGS], stdout=subprocess.PIPE, text=True
        )
        first_line = self._process.stdout.readline()
        self.host = first_line.strip().rsplit(" ", 1)[-1]
        # Other tests may have stopped the timeline, which pauses the streams.
        nova_io.resume_all()

    async def tearDown(self):
        nova_io.close_all()
        self._process.terminate()
        self._process.wait(timeout=10)
        self._process.stdout.close()


@unittest.skipUnless(STANDIN, "NOVA_STANDIN names no stand-in binary")
class TestIosAgainstStandIn(StandInTestCase):
    async def test_a_written_controller_output_comes_back_as_a_change(self):
        watch = nova_io.watch(self.host, False, CONTROLLER_IOS, ["OUT#1"])
        self.assertTrue(await until(lambda: watch.value("OUT#1") is False))

        await nova_io.write(self.host, False, CONTROLLER_IOS, {"OUT#1": True})

        self.assertTrue(await until(lambda: watch.value("OUT#1") is True))
        self.assertEqual(watch.take_change(), ("OUT#1", True))

    async def test_an_analog_and_a_group_io_keep_their_types(self):
        watch = nova_io.watch(self.host, False, CONTROLLER_IOS, ["AO#1", "GO#1"])
        analog = await nova_io.value_type(self.host, False, CONTROLLER_IOS, "AO#1")
        group = await nova_io.value_type(self.host, False, CONTROLLER_IOS, "GO#1")
        await nova_io.write(self.host, False, CONTROLLER_IOS, {"AO#1": 0.25, "GO#1": 7})

        self.assertTrue(
            await until(
                lambda: watch.value("AO#1") == 0.25 and watch.value("GO#1") == 7
            )
        )
        self.assertEqual((analog, group), (IoValueType.FLOAT, IoValueType.INTEGER))
        self.assertIs(type(watch.value("AO#1")), float)
        self.assertIs(type(watch.value("GO#1")), int)

    async def test_a_bus_io_is_watched_and_written(self):
        watch = nova_io.watch(self.host, False, BUS_IOS, ["reg1"])
        value_type = await nova_io.value_type(self.host, False, BUS_IOS, "reg1")
        self.assertTrue(await until(lambda: watch.value("reg1") is not None))

        await nova_io.write(self.host, False, BUS_IOS, {"reg1": 5})

        self.assertTrue(await until(lambda: watch.value("reg1") == 5))
        self.assertEqual(value_type, IoValueType.INTEGER)
        self.assertEqual(watch.take_change(), ("reg1", 5))

    async def test_an_unknown_io_reports_why(self):
        watch = nova_io.watch(self.host, False, CONTROLLER_IOS, ["NOPE"])

        self.assertTrue(await until(lambda: watch.failure is not None))
        self.assertIsNone(watch.value("NOPE"))
        self.assertIn("404", watch.failure or "")


def control(host: str, path: str, ca_file: Optional[str] = None) -> None:
    """POST to one of the stand-in's own controls."""
    scheme, context = "http", None
    if ca_file:
        scheme, context = "https", ssl.create_default_context(cafile=ca_file)
    request = urllib.request.Request(f"{scheme}://{host}{path}", method="POST")
    with urllib.request.urlopen(request, timeout=5, context=context) as answer:  # nosec B310
        answer.read()


_TLS_INSTANCE: Optional[subprocess.Popen] = None
_TLS_SHUTDOWN = None


def _start_tls_instance() -> tuple[str, str]:
    """The instance behind TLS wants the provider's token. The SDK reads the
    CA it trusts once per process, so the instance starts with the module,
    before any TLS call, and every test of the class shares it.

    Kit also imports this module under ``wandelbots.omni.ogn``, when
    OmniGraph's node registration scans the extension's folders. Only the
    copy imported as a test module starts the instance: a second one would
    set its own CA, so the tests would trust the wrong one. Its stderr goes
    nowhere, so an instance left running never holds the test runner's
    output open."""
    global _TLS_INSTANCE
    if not __name__.startswith("wandelbots.omni.tests."):
        return "", ""
    _TLS_INSTANCE = subprocess.Popen(
        [STANDIN, "--tls", "--token", "standin-at-0"],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    host = _TLS_INSTANCE.stdout.readline().strip().rsplit(" ", 1)[-1]
    ca_file = _TLS_INSTANCE.stdout.readline().strip().removeprefix("ca ")
    os.environ["NOVA_SIM_SDK_CA_FILE"] = ca_file
    atexit.register(_TLS_INSTANCE.kill)
    # Kit does not run atexit handlers, and a process that imports the module
    # without running its tests (the startup test) never reaches
    # tearDownClass: stop the instance when Kit shuts down.
    global _TLS_SHUTDOWN
    _TLS_SHUTDOWN = (
        omni.kit.app.get_app()
        .get_shutdown_event_stream()
        .create_subscription_to_pop(
            lambda _event: _stop_tls_instance(),
            name="wandelbots.omni.tests.tls_standin",
        )
    )
    return host, ca_file


def _stop_tls_instance() -> None:
    """Stop the instance once, from tearDownClass or Kit's shutdown."""
    global _TLS_INSTANCE
    instance, _TLS_INSTANCE = _TLS_INSTANCE, None
    if instance is not None:
        instance.kill()
        instance.wait(timeout=10)
        instance.stdout.close()


TLS_HOST, TLS_CA_FILE = _start_tls_instance() if STANDIN else ("", "")


@unittest.skipUnless(STANDIN, "NOVA_STANDIN names no stand-in binary")
class TestTokenAgainstStandIn(omni.kit.test.AsyncTestCase):
    """The TLS instance, and a second stand-in as the provider that hands out
    the next token on a refresh."""

    @classmethod
    def tearDownClass(cls):
        _stop_tls_instance()

    async def setUp(self):
        self.host, self.ca_file = TLS_HOST, TLS_CA_FILE
        # The instance keeps the token of the last test.
        control(self.host, "/standin/token?token=standin-at-0", self.ca_file)
        self._provider = subprocess.Popen(
            [STANDIN, "0"], stdout=subprocess.PIPE, text=True
        )
        provider_host = self._provider.stdout.readline().strip().rsplit(" ", 1)[-1]
        control(provider_host, f"/standin/portal-host?host={self.host}")
        configs = nova_sim_sdk.AuthConfigStore()
        configs.add(
            "lab", "Lab", nova_sim_sdk.AuthConfig.auth0(f"http://{provider_host}", "x")
        )
        self.tempdir = tempfile.TemporaryDirectory()
        credentials = nova_sim_sdk.CredentialStore(
            os.path.join(self.tempdir.name, "credentials.json")
        )
        credentials.store_token("lab", "standin-at-0", 3600)
        credentials.store_refresh_token("lab", "standin-rt-0")
        sdk = nova_sim_sdk.Session(configs, credentials)
        sdk.reload()
        self.credentials = credentials
        # One sign-in for the instance, as the extension's session keeps it.
        self.sign_in = sdk.sign_in_for(
            nova_sim_sdk.NovaTarget(host=self.host, secure=True)
        )
        self.session = SimpleNamespace(
            providers=sdk.resolver,
            sign_in_for=lambda host, secure: self.sign_in if secure else None,
        )

    async def tearDown(self):
        self._provider.terminate()
        self._provider.wait(timeout=10)
        self._provider.stdout.close()
        self.tempdir.cleanup()

    def _expire_token(self, number: int) -> None:
        control(self.host, f"/standin/token?token=standin-at-{number}", self.ca_file)
        control(self.host, "/standin/drop-connections", self.ca_file)

    async def test_a_token_that_changes_mid_stream_is_renewed_by_the_sdk(self):
        instance = InstanceIo(self.host, True, self.session)
        watch = instance.watch(BUS_IOS, ["reg1"])
        self.assertTrue(await until(lambda: watch.value("reg1") is not None))

        self._expire_token(1)
        await instance.write(BUS_IOS, {"reg1": 7})

        self.assertTrue(await until(lambda: watch.value("reg1") == 7))
        self.assertEqual(watch.take_change(), ("reg1", 7))
        self.assertTrue(await until(lambda: watch.is_subscribed))
        self.assertIsNone(watch.failure)
        self.assertEqual(self.credentials.token("lab"), "standin-at-1")
        instance.close()

    async def test_a_stream_gets_changes_again_after_the_token_changed(self):
        instance = InstanceIo(self.host, True, self.session)
        watch = instance.watch(BUS_IOS, ["reg1"])
        self.assertTrue(await until(lambda: watch.is_subscribed))

        self._expire_token(1)
        self.assertTrue(await until(lambda: watch.is_subscribed, 10.0))
        await instance.write(BUS_IOS, {"reg1": 8})

        self.assertTrue(await until(lambda: watch.take_change() == ("reg1", 8)))
        self.assertEqual(watch.value("reg1"), 8)
        instance.close()


class FakeNodeDatabase:
    def __init__(self, state, io_id: str, **inputs):
        self.per_instance_state = state
        self.inputs = SimpleNamespace(
            robot=[usdrt.Sdf.Path("/World/robot")], io_id=io_id, **inputs
        )
        self.outputs = SimpleNamespace(value_bool=False, value_int=0, value_float=0.0)
        self.warnings: list[str] = []

    def log_warn(self, message: str) -> None:
        self.warnings.append(message)

    def log_error(self, message: str) -> None:
        raise AssertionError(message)


@unittest.skipUnless(STANDIN, "NOVA_STANDIN names no stand-in binary")
class TestIoNodesAgainstStandIn(StandInTestCase):
    async def setUp(self):
        await super().setUp()
        stream = SimpleNamespace(
            host=self.host, secure_connection=False, cell=CELL, controller=CONTROLLER
        )
        configuration = SimpleNamespace(
            enabled=True, motion_stream_configuration=stream
        )
        motion_groups = SimpleNamespace(
            get_motion_group_configuration=lambda path: configuration
        )
        patch = mock.patch.object(
            io_nodes, "get_motion_group_service", return_value=motion_groups
        )
        patch.start()
        self.addCleanup(patch.stop)

    def _patch_node(self, node_module):
        # Every node computes through io_nodes.
        interface = mock.MagicMock()
        interface.get_execution_enabled.return_value = True
        timeline = mock.MagicMock()
        timeline.is_playing.return_value = True
        timeline.is_stopped.return_value = False
        patches = [
            mock.patch.object(io_nodes, "get_interface", return_value=interface),
            mock.patch.object(io_nodes, "timeline", timeline),
        ]
        for patch in patches:
            patch.start()
            self.addCleanup(patch.stop)

    async def _compute_until_read(self, node, db) -> float:
        started = time.monotonic()
        first = node.compute(db)
        first_seconds = time.monotonic() - started

        self.assertFalse(first, "the value cannot be there before a frame passed")
        self.assertTrue(await until(lambda: node.compute(db)))
        return first_seconds

    async def test_read_io_computes_without_waiting_for_the_value(self):
        await nova_io.write(self.host, False, CONTROLLER_IOS, {"AO#1": 0.75})
        self._patch_node(read_io_node)
        db = FakeNodeDatabase(read_io_node.OgnReadIOState(), "AO#1")

        first_seconds = await self._compute_until_read(read_io_node.OgnReadIO, db)

        self.assertLess(first_seconds, 1.0)
        self.assertAlmostEqual(db.outputs.value_float, 0.75)

    async def test_read_bus_io_gives_the_integer_output(self):
        await nova_io.write(self.host, False, BUS_IOS, {"reg1": 9})
        self._patch_node(read_bus_io_node)
        db = FakeNodeDatabase(read_bus_io_node.OgnReadBusIOState(), "reg1")

        await self._compute_until_read(read_bus_io_node.OgnReadBusIO, db)

        self.assertEqual(db.outputs.value_int, 9)

    async def test_on_io_change_warns_when_the_io_cannot_be_watched(self):
        for node_module, node, state in [
            (
                on_io_change_node,
                on_io_change_node.OgnOnIOChange,
                on_io_change_node.OgnOnIOChangeState(),
            ),
            (
                on_bus_io_change_node,
                on_bus_io_change_node.OgnOnBusIOChange,
                on_bus_io_change_node.OgnOnBusIOChangeState(),
            ),
        ]:
            self._patch_node(node_module)
            db = FakeNodeDatabase(state, "NOPE")
            node.compute(db)

            self.assertTrue(await until(lambda: node.compute(db) or db.warnings))

            self.assertIn("404", db.warnings[-1])

    async def test_read_io_stops_with_the_timeline(self):
        self._patch_node(read_io_node)
        state = read_io_node.OgnReadIOState()
        db = FakeNodeDatabase(state, "OUT#3")
        await self._compute_until_read(read_io_node.OgnReadIO, db)
        sdk_watch = state.io_watch

        nova_io.pause_all()

        self.assertFalse(sdk_watch.is_subscribed)
        nova_io.resume_all()
        self.assertTrue(await until(lambda: sdk_watch.is_subscribed))

    async def test_write_io_lands_once_the_type_is_known(self):
        self._patch_node(write_io_node)
        db = FakeNodeDatabase(
            write_io_node.OgnWriteIOState(),
            "GO#1",
            value_bool=False,
            value_int=42,
            value_float=0.0,
        )
        watch = nova_io.watch(self.host, False, CONTROLLER_IOS, ["GO#1"])

        started = time.monotonic()
        write_io_node.OgnWriteIO.compute(db)
        first_seconds = time.monotonic() - started

        self.assertLess(first_seconds, 1.0)
        self.assertTrue(await until(lambda: watch.value("GO#1") == 42))
        self.assertTrue(write_io_node.OgnWriteIO.compute(db))

    async def test_write_bus_io_lands(self):
        self._patch_node(write_bus_io_node)
        db = FakeNodeDatabase(
            write_bus_io_node.OgnWriteBusIOState(),
            "coil1",
            value_bool=True,
            value_int=0,
            value_float=0.0,
        )
        watch = nova_io.watch(self.host, False, BUS_IOS, ["coil1"])

        write_bus_io_node.OgnWriteBusIO.compute(db)

        self.assertTrue(await until(lambda: watch.value("coil1") is True))
        self.assertTrue(write_bus_io_node.OgnWriteBusIO.compute(db))
