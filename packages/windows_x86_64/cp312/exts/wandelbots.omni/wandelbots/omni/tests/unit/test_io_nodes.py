"""The IO nodes' shared ``compute`` on a stand-in for ``nova_sdk.io``: what
a write node sends and when, the type lookup and its retries, and when
exec_out fires."""

import asyncio
import os
import tempfile
from types import SimpleNamespace
from typing import Optional
from unittest import mock

import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.usd
import usdrt.Sdf

from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.io import IoNotFound, IoValueType
from wandelbots.omni.ogn import io_nodes

from .test_nova_sdk_io import until


class FakeWatch:
    def __init__(self, ios: list[str]):
        self.ios = ios
        self.failure: Optional[str] = None
        self.closed = False
        self.values: dict = {}
        # Handed out one per take_change, oldest first.
        self.changes: list = []

    def value(self, io: str):
        return self.values.get(io)

    def take_change(self):
        return self.changes.pop(0) if self.changes else None

    def close(self) -> None:
        self.closed = True


class FakeIo:
    """``nova_sdk.io``'s watch, write, type lookup and stop count. The type
    lookup fails *type_failures* times first."""

    def __init__(self, type_failures: int = 0):
        self.type_failures = type_failures
        self.type_lookups = 0
        self.written: list = []
        self.watches: list[FakeWatch] = []
        self.stops = 0
        # Raised by the next type lookups, one each.
        self.type_errors: list[BaseException] = []

    def stop_count(self) -> int:
        return self.stops

    async def value_type(self, host, secure, source, io):
        if self.type_errors:
            raise self.type_errors.pop(0)
        self.type_lookups += 1
        if self.type_lookups <= self.type_failures:
            raise NovaSdkError(f"{source} does not answer")
        return IoValueType.INTEGER

    def write_in_background(self, host, secure, source, io, value):
        self.written.append({io: value})

    def watch(self, host, secure, source, ios):
        self.watches.append(FakeWatch(ios))
        return self.watches[-1]


class FakeActionGraph:
    """``omni.graph.action_core``'s interface for one node: whether exec_in
    fired, how often exec_out fired, and the latent state. As Kit's stubs
    describe it, starting or ending the latent state is a request, one per
    compute, which ``finish_compute`` applies."""

    def __init__(self):
        self.exec_in = True
        self.exec_out_fired = 0
        self.latent = False
        self._requested: Optional[bool] = None

    def get_execution_enabled(self, name: str) -> bool:
        return name == "inputs:exec_in" and self.exec_in

    def set_execution_enabled(self, name: str) -> None:
        if name == "outputs:exec_out":
            self.exec_out_fired += 1

    def get_latent_state(self) -> bool:
        return self.latent

    def start_latent_state(self) -> None:
        if self.latent or self._requested is not None:
            raise RuntimeError("The node is already in a latent state")
        self._requested = True

    def end_latent_state(self) -> None:
        if not self.latent or self._requested is not None:
            raise RuntimeError("The node is not in a latent state")
        self._requested = False

    def finish_compute(self) -> None:
        if self._requested is not None:
            self.latent = self._requested
        self._requested = None


class FakeDatabase:
    def __init__(self, state, value_int: int = 0):
        self.per_instance_state = state
        self.inputs = SimpleNamespace(
            robot=[usdrt.Sdf.Path("/World/robot")],
            io_id="GO#1",
            value_bool=False,
            value_int=value_int,
            value_float=0.0,
        )
        self.outputs = SimpleNamespace(value_bool=False, value_int=0, value_float=0.0)
        self.warnings: list[str] = []

    def log_warn(self, message: str) -> None:
        self.warnings.append(message)

    def log_error(self, message: str) -> None:
        raise AssertionError(message)


class IoNodeTestCase(omni.kit.test.AsyncTestCase):
    def _patch(self, target, attribute, **kwargs):
        patcher = mock.patch.object(target, attribute, **kwargs)
        self.addCleanup(patcher.stop)
        return patcher.start()

    def _setup(self, io: FakeIo):
        stream = SimpleNamespace(
            host="nova", secure_connection=False, cell="cell", controller="ctrl"
        )
        configuration = SimpleNamespace(
            enabled=True, motion_stream_configuration=stream
        )
        # Robot prim path to its configuration; any other robot has *configuration*.
        self.configurations: dict = {}
        self._patch(
            io_nodes,
            "get_motion_group_service",
            return_value=SimpleNamespace(
                get_motion_group_configuration=lambda path: self.configurations.get(
                    path, configuration
                )
            ),
        )
        self._patch(io_nodes, "nova_io", new=io)
        self.graph = FakeActionGraph()
        self._patch(io_nodes, "get_interface", return_value=self.graph)
        self.timeline = mock.MagicMock()
        self.timeline.is_playing.return_value = True
        self.timeline.is_stopped.return_value = False
        self._patch(io_nodes, "timeline", new=self.timeline)
        self._patch(io_nodes, "RETRY_FIRST_SECONDS", new=0.01)
        self._patch(io_nodes, "RETRY_MAX_SECONDS", new=0.02)
        self._patch(io_nodes.carb, "log_warn")
        self.state = io_nodes.WritingState()
        self.db = FakeDatabase(self.state)


class TestWriteNode(IoNodeTestCase):
    def _compute(self, db=None) -> bool:
        db = db or self.db
        try:
            return io_nodes.compute_write(db, db.per_instance_state)
        finally:
            self.graph.finish_compute()

    async def _compute_until_written(self, db=None) -> None:
        fired = self.graph.exec_out_fired
        self.assertTrue(
            await until(lambda: self._compute(db) and self.graph.exec_out_fired > fired)
        )

    async def test_a_value_equal_to_the_last_one_is_sent_again(self):
        io = FakeIo()
        self._setup(io)
        pick, place = self.db, FakeDatabase(io_nodes.WritingState())
        pick.inputs.value_int, place.inputs.value_int = 1, 0

        for db in (pick, place, pick):
            await self._compute_until_written(db)

        self.assertEqual(io.written, [{"GO#1": 1}, {"GO#1": 0}, {"GO#1": 1}])

    async def test_a_failed_type_lookup_is_tried_again(self):
        io = FakeIo(type_failures=3)
        self._setup(io)
        self.db.inputs.value_int = 7

        while self.state.value_type is None and io.type_lookups < 20:
            self._compute()
            await asyncio.sleep(0.005)

        self.assertEqual(io.type_lookups, 4)
        self.assertEqual(self.graph.exec_out_fired, 0)
        self.assertTrue(self._compute())
        self.assertEqual(self.graph.exec_out_fired, 1)
        self.assertTrue(await until(lambda: io.written == [{"GO#1": 7}]))

    async def test_a_node_triggered_once_writes_and_fires_once_the_type_is_known(self):
        io = FakeIo(type_failures=2)
        self._setup(io)
        self.db.inputs.value_int = 3

        self.assertTrue(self._compute())
        self.assertTrue(self.graph.latent)
        self.graph.exec_in = False
        await self._compute_until_written()

        self.assertTrue(await until(lambda: io.written == [{"GO#1": 3}]))
        self.assertEqual(self.graph.exec_out_fired, 1)
        self.assertFalse(self.graph.latent)
        self.assertFalse(self._compute())

    async def test_a_waiting_node_writes_after_a_pause(self):
        io = FakeIo(type_failures=10_000)
        self._setup(io)
        self.db.inputs.value_int = 3
        self._compute()
        self.graph.exec_in = False

        self.timeline.is_playing.return_value = False
        io.stops += 1
        self._compute()
        waiting_while_paused = self.graph.latent
        written_while_paused = list(io.written)
        io.type_failures = 0
        self.timeline.is_playing.return_value = True
        await self._compute_until_written()

        self.assertTrue(waiting_while_paused)
        self.assertEqual(written_while_paused, [])
        self.assertEqual(io.written, [{"GO#1": 3}])
        self.assertFalse(self.graph.latent)

    async def test_stopping_the_timeline_ends_the_lookup_retries(self):
        io = FakeIo(type_failures=10_000)
        self._setup(io)
        self._compute()
        self.assertTrue(await until(lambda: io.type_lookups >= 2))

        self.timeline.is_playing.return_value = False
        self.timeline.is_stopped.return_value = True
        self.assertFalse(self._compute())
        await asyncio.sleep(0.05)
        lookups = io.type_lookups
        await asyncio.sleep(0.1)

        self.assertEqual(io.type_lookups, lookups)
        self.assertEqual(io.written, [])
        self.assertFalse(self.graph.latent)

    async def test_pausing_the_ios_ends_the_lookup_retries_of_an_idle_node(self):
        io = FakeIo(type_failures=10_000)
        self._setup(io)
        self._compute()
        self.assertTrue(await until(lambda: io.type_lookups >= 2))

        io.stops += 1
        await asyncio.sleep(0.05)
        lookups = io.type_lookups
        await asyncio.sleep(0.1)
        self.assertEqual(io.type_lookups, lookups)

        io.type_failures = 0
        await self._compute_until_written()
        self.assertTrue(await until(lambda: io.written == [{"GO#1": 0}]))

    async def test_a_cancelled_type_lookup_is_started_again(self):
        io = FakeIo()
        self._setup(io)
        io.type_errors = [asyncio.CancelledError()]

        await self._compute_until_written()

        self.assertTrue(await until(lambda: io.written == [{"GO#1": 0}]))

    async def test_an_unknown_io_is_not_looked_up_again_until_play(self):
        io = FakeIo()
        self._setup(io)
        io.type_errors = [IoNotFound("cell/ctrl has no IO GO#1")]
        self.db.inputs.value_int = 3
        self.assertTrue(self._compute())
        self.graph.exec_in = False

        self.assertTrue(await until(lambda: not self._compute()))
        await asyncio.sleep(0.1)
        for _ in range(3):
            self.graph.exec_in = True
            self._compute()
        unknown = (io.type_lookups, list(io.written), self.graph.latent)
        self.timeline.is_playing.return_value = False
        self._compute()
        self.timeline.is_playing.return_value = True
        await self._compute_until_written()

        self.assertEqual(unknown, (0, [], False))
        self.assertEqual(io_nodes.carb.log_warn.call_count, 1)
        self.assertEqual(io.written, [{"GO#1": 3}])


class TestWatchNode(IoNodeTestCase):
    async def test_read_io_gives_the_value_and_fires_exec_out(self):
        io = FakeIo()
        self._setup(io)
        state = io_nodes.WatchingState()
        db = FakeDatabase(state)
        io_nodes.compute_read(db, state)
        io.watches[0].values["GO#1"] = 5

        self.assertTrue(io_nodes.compute_read(db, state))

        self.assertEqual(db.outputs.value_int, 5)
        self.assertEqual(self.graph.exec_out_fired, 1)

    async def test_on_change_hands_out_the_changes_oldest_first(self):
        io = FakeIo()
        self._setup(io)
        state = io_nodes.WatchingState()
        db = FakeDatabase(state)
        io_nodes.compute_on_change(db, state)
        io.watches[0].changes = [("GO#1", 1), ("GO#1", 2)]

        self.assertTrue(io_nodes.compute_on_change(db, state))
        self.assertEqual(db.outputs.value_int, 1)
        self.assertTrue(io_nodes.compute_on_change(db, state))
        self.assertEqual(db.outputs.value_int, 2)
        self.assertFalse(io_nodes.compute_on_change(db, state))
        self.assertEqual(self.graph.exec_out_fired, 2)

    async def test_a_robot_without_configuration_is_looked_up_again(self):
        io = FakeIo()
        self._setup(io)
        state = io_nodes.WatchingState()
        robot = [usdrt.Sdf.Path("/World/robot")]
        self.configurations["/World/robot"] = None

        with self.assertRaises(ValueError):
            state.update(robot, "GO#1")
        del self.configurations["/World/robot"]
        state.update(robot, "GO#1")

        self.assertEqual(len(io.watches), 1)

    async def test_a_robot_without_configuration_is_warned_about_once(self):
        io = FakeIo()
        self._setup(io)
        state = io_nodes.WatchingState()
        db = FakeDatabase(state)
        self.configurations["/World/robot"] = None

        for _ in range(3):
            io_nodes.compute_read(db, state)
        warned_while_unknown = len(db.warnings)
        del self.configurations["/World/robot"]
        io_nodes.compute_read(db, state)
        self.configurations["/World/robot"] = None
        db.inputs.io_id = "GO#2"
        for _ in range(3):
            io_nodes.compute_read(db, state)

        self.assertEqual(warned_while_unknown, 1)
        self.assertEqual(len(db.warnings), 2)

    async def test_a_failed_watch_is_warned_about_once_per_reason(self):
        io = FakeIo()
        self._setup(io)
        state = io_nodes.WatchingState()
        db = FakeDatabase(state)
        io_nodes.compute_on_change(db, state)

        io.watches[0].failure = "no such IO"
        for _ in range(3):
            io_nodes.compute_on_change(db, state)
        io.watches[0].failure = "refused"
        io_nodes.compute_on_change(db, state)

        self.assertEqual(db.warnings, ["no such IO", "refused"])

    async def test_switching_to_a_robot_that_cannot_be_used_ends_the_watch(self):
        io = FakeIo()
        self._setup(io)
        self.configurations["/World/disabled"] = SimpleNamespace(enabled=False)
        self.configurations["/World/unknown"] = None
        for robot in ("/World/disabled", "/World/unknown"):
            with self.subTest(robot=robot):
                state = io_nodes.WatchingState()
                db = FakeDatabase(state)
                io_nodes.compute_read(db, state)
                watch = io.watches[-1]

                db.inputs.robot = [usdrt.Sdf.Path(robot)]
                io_nodes.compute_read(db, state)

                self.assertTrue(watch.closed)
                self.assertIs(io.watches[-1], watch)


NODE_VERSIONS = {
    "OgnReadIO": 3,
    "OgnReadBusIO": 2,
    "OgnOnIOChange": 3,
    "OgnOnBusIOChange": 2,
    "OgnWriteIO": 3,
    "OgnWriteBusIO": 2,
}
GRAPH = "/World/IoGraph"


class TestNodeVersionUpgrade(omni.kit.test.AsyncTestCase):
    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def _save_graph_with_old_nodes(self, path: str) -> None:
        await omni.usd.get_context().new_stage_async()
        og.Controller.edit(
            {"graph_path": GRAPH, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: [
                    (name, f"wandelbots.omni.{name}") for name in NODE_VERSIONS
                ]
            },
        )
        await omni.kit.app.get_app().next_update_async()
        stage = omni.usd.get_context().get_stage()
        for name, version in NODE_VERSIONS.items():
            attribute = stage.GetPrimAtPath(f"{GRAPH}/{name}").GetAttribute(
                "node:typeVersion"
            )
            self.assertEqual(attribute.Get(), version, name)
            attribute.Set(version - 1)
        stage.Export(path)

    async def test_a_graph_with_older_io_nodes_loads_them_upgraded(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = os.path.join(directory.name, "io_graph.usda")
        await self._save_graph_with_old_nodes(path)
        await omni.usd.get_context().new_stage_async()

        with mock.patch.object(
            io_nodes, "update_node_version", wraps=io_nodes.update_node_version
        ) as upgrade:
            await omni.usd.get_context().open_stage_async(path)
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()

        upgraded = {
            str(call.args[0].get_prim_path()).rsplit("/", 1)[-1]: call.args[1:]
            for call in upgrade.call_args_list
        }
        self.assertEqual(
            upgraded,
            {name: (version - 1, version) for name, version in NODE_VERSIONS.items()},
        )
        for name in NODE_VERSIONS:
            self.assertTrue(og.Controller.node(f"{GRAPH}/{name}").is_valid(), name)

    async def test_a_node_from_a_newer_release_is_not_downgraded(self):
        node = SimpleNamespace(get_prim_path=lambda: "/World/IoGraph/OgnWriteIO")

        self.assertFalse(io_nodes.update_node_version(node, 4, 3))
        self.assertTrue(io_nodes.update_node_version(node, 2, 3))
