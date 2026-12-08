import asyncio
import os
import subprocess
import sys
from unittest import mock

import numpy as np
import omni.kit.test
from pxr import Gf, Tf, Usd, UsdGeom, Vt

import wandelbots.usd as wb_schema  # type: ignore
from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.utils import mesh as mesh_module
from wandelbots.omni.utils.ghost_mesh_cache import (
    GHOST_MESH_PENDING_KEY,
    GhostMeshCache,
    _PendingBuild,
)
from wandelbots.omni.utils.mesh import GHOST_MESH_BUILD_TOKEN_KEY, MeshUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

TOOL_PATH = "/World/Robot/Tool"
STAMP = "geometry-stamp-a"


class FakeMeshPrim:
    """Stands in for a UsdGeom.Mesh in GhostMeshCache.store_mesh."""

    def GetPointsAttr(self):
        return self

    def GetFaceVertexIndicesAttr(self):
        return self

    def GetFaceVertexCountsAttr(self):
        return self

    def Get(self):
        return "mesh-data"


def make_offset(translation: Gf.Vec3d) -> Gf.Matrix4d:
    rotation = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 30))
    return rotation * Gf.Matrix4d().SetTranslate(translation)


class _FakeAttr:
    def __init__(self, value):
        self._value = value

    def Get(self):
        return self._value


class _FakeMesh:
    """Stands in for a UsdGeom.Mesh with distinct points/indices/counts."""

    def __init__(self, points, indices, counts):
        self._points, self._indices, self._counts = points, indices, counts

    def GetPointsAttr(self):
        return _FakeAttr(self._points)

    def GetFaceVertexIndicesAttr(self):
        return _FakeAttr(self._indices)

    def GetFaceVertexCountsAttr(self):
        return _FakeAttr(self._counts)


class TestGhostMeshCache(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        GhostMeshCache.clear()
        self.offset = make_offset(Gf.Vec3d(10, 0, 25))
        GhostMeshCache.store_mesh(TOOL_PATH, STAMP, self.offset, FakeMeshPrim())

    async def tearDown(self):
        GhostMeshCache.clear()

    async def test_exact_find(self):
        found = GhostMeshCache.find_mesh(TOOL_PATH, self.offset, STAMP)
        self.assertIsNotNone(found)

    async def test_a_mesh_that_reads_back_empty_is_not_cached(self):
        """A ghost deleted mid-build reads back empty. Caching that hands an
        empty mesh to every later ghost of the same tool."""
        GhostMeshCache.clear()
        GhostMeshCache.store_mesh(
            TOOL_PATH, STAMP, self.offset, _FakeMesh(None, None, None)
        )

        self.assertIsNone(GhostMeshCache.find_mesh(TOOL_PATH, self.offset, STAMP))

    async def test_approximate_find_within_tolerance(self):
        near_offset = make_offset(Gf.Vec3d(10.005, 0, 25))
        self.assertIsNotNone(GhostMeshCache.find_mesh(TOOL_PATH, near_offset, STAMP))

    async def test_miss_on_different_offset(self):
        far_offset = make_offset(Gf.Vec3d(15, 0, 25))
        self.assertIsNone(GhostMeshCache.find_mesh(TOOL_PATH, far_offset, STAMP))

    async def test_miss_on_different_tool(self):
        self.assertIsNone(
            GhostMeshCache.find_mesh("/World/OtherTool", self.offset, STAMP)
        )

    async def test_miss_on_changed_geometry(self):
        # An in-stage edit of the tool produces a different stamp: the stale
        # cached mesh must not be reused.
        self.assertIsNone(
            GhostMeshCache.find_mesh(TOOL_PATH, self.offset, "geometry-stamp-b")
        )

    async def test_clear_empties_cache(self):
        GhostMeshCache.clear()
        self.assertEqual(GhostMeshCache._mesh_cache, [])


class TestGhostMeshRepair(omni.kit.test.AsyncTestCase):
    """Covers repair_pending_ghost_meshes: a ghost mesh left with the pending
    marker set - e.g. a Kit Duplicate made while the original's background
    build was still running."""

    async def setUp(self):
        GhostMeshCache.clear()
        self.stage: Usd.Stage = Usd.Stage.CreateInMemory("TestGhostMeshRepair")

        tool_prim = self.stage.DefinePrim("/World/Tool", "Xform")
        tool_prim.ApplyAPI(wb_schema.ToolAPI)
        UsdGeom.Xform.Define(self.stage, "/World/Tool/TCP")
        self.tool_prim = tool_prim
        self.tcp_path = "/World/Tool/TCP"

        self.ghost_mesh = UsdGeom.Mesh.Define(self.stage, "/World/Ghost")
        self.ghost_prim = self.ghost_mesh.GetPrim()
        self.ghost_prim.ApplyAPI(wb_schema.GhostObjectAPI)
        wb_schema.GhostObjectAPI.Get(
            self.stage, self.ghost_prim.GetPath()
        ).GetSourceTcpRel().AddTarget(self.tcp_path)
        self.ghost_prim.SetCustomDataByKey(GHOST_MESH_PENDING_KEY, True)

    async def tearDown(self):
        GhostMeshCache.clear()

    async def test_repair_uses_cache_without_rebuilding(self):
        relative_tcp_transform, _ = GhostMeshCache.compute_transforms(
            self.tool_prim, self.tcp_path
        )
        source_stamp = GhostMeshCache.compute_source_stamp(self.tool_prim)
        cached_points = Vt.Vec3fArray([(0, 0, 0), (1, 0, 0), (0, 1, 0)])
        cached_indices = Vt.IntArray([0, 1, 2])
        cached_counts = Vt.IntArray([3])
        GhostMeshCache.store_mesh(
            self.tool_prim.GetPath().pathString,
            source_stamp,
            relative_tcp_transform,
            _FakeMesh(cached_points, cached_indices, cached_counts),
        )

        def _fail_if_called(*_args, **_kwargs):
            raise AssertionError("cache hit must not start a background build")

        original_fill = MeshUtils.fill_ghost_mesh_progressively
        MeshUtils.fill_ghost_mesh_progressively = _fail_if_called
        try:
            GhostObjectUtils._repair_ghost_mesh(self.ghost_prim)
        finally:
            MeshUtils.fill_ghost_mesh_progressively = original_fill

        self.assertEqual(
            list(self.ghost_mesh.GetPointsAttr().Get()), list(cached_points)
        )
        self.assertIsNone(self.ghost_prim.GetCustomDataByKey(GHOST_MESH_PENDING_KEY))
        self.assertFalse(
            GhostMeshCache.is_building(self.ghost_prim.GetPath().pathString)
        )
        self.assertEqual(
            self.ghost_mesh.GetSubdivisionSchemeAttr().Get(), UsdGeom.Tokens.none
        )

    async def test_repair_pass_skips_paths_already_building(self):
        ghost_path = self.ghost_prim.GetPath().pathString
        GhostMeshCache._pending_builds[ghost_path] = _PendingBuild(
            object(), "", "", np.identity(4)
        )

        def _fail_if_called(_prim):
            raise AssertionError(
                "a ghost already tracked as in-flight must not be repaired again"
            )

        original_repair = GhostObjectUtils._repair_ghost_mesh
        GhostObjectUtils._repair_ghost_mesh = staticmethod(_fail_if_called)
        try:
            with use_stage(self.stage):
                GhostObjectUtils.repair_pending_ghost_meshes()
        finally:
            GhostObjectUtils._repair_ghost_mesh = original_repair
            GhostMeshCache._pending_builds.pop(ghost_path, None)

    async def test_cancel_deleted_builds_cancels_only_the_missing_ghosts_build(self):
        missing_path = "/World/GhostDeleted"
        live_path = self.ghost_prim.GetPath().pathString
        missing_build = asyncio.get_event_loop().create_future()
        live_build = asyncio.get_event_loop().create_future()
        GhostMeshCache._pending_builds[missing_path] = _PendingBuild(
            missing_build, "", "", np.identity(4)
        )
        GhostMeshCache._pending_builds[live_path] = _PendingBuild(
            live_build, "", "", np.identity(4)
        )
        try:
            GhostMeshCache.cancel_deleted_builds(self.stage)

            self.assertNotIn(missing_path, GhostMeshCache._pending_builds)
            self.assertTrue(missing_build.cancelled())
            self.assertIn(live_path, GhostMeshCache._pending_builds)
            self.assertFalse(live_build.cancelled())
        finally:
            GhostMeshCache._pending_builds.clear()

    async def test_repair_pass_cancels_a_deleted_ghosts_build(self):
        """get_next_free_path hands the path back out, so a build left
        running under it would keep the next ghost there waiting behind it."""
        missing_path = "/World/GhostDeleted"
        live_path = self.ghost_prim.GetPath().pathString
        missing_build = asyncio.get_event_loop().create_future()
        GhostMeshCache._pending_builds[missing_path] = _PendingBuild(
            missing_build, "", "", np.identity(4)
        )
        # Keeps the fixture's pending ghost out of a real rebuild.
        GhostMeshCache._pending_builds[live_path] = _PendingBuild(
            asyncio.get_event_loop().create_future(), "", "", np.identity(4)
        )
        try:
            with use_stage(self.stage):
                GhostObjectUtils.repair_pending_ghost_meshes()

            self.assertNotIn(missing_path, GhostMeshCache._pending_builds)
            self.assertTrue(missing_build.cancelled())
        finally:
            GhostMeshCache._pending_builds.clear()

    async def test_repair_piggybacks_on_in_flight_build_for_same_tool(self):
        # Simulates the common case: the ghost this one was duplicated from
        # (a different prim, same tool+TCP) is still building.
        relative_tcp_transform, _ = GhostMeshCache.compute_transforms(
            self.tool_prim, self.tcp_path
        )
        source_path = self.tool_prim.GetPath().pathString
        source_stamp = GhostMeshCache.compute_source_stamp(self.tool_prim)
        original_path = "/World/OriginalGhost"
        original_build = asyncio.get_event_loop().create_future()
        GhostMeshCache._pending_builds[original_path] = _PendingBuild(
            original_build,
            source_path,
            source_stamp,
            np.asarray(relative_tcp_transform),
        )

        def _fail_if_called(*_args, **_kwargs):
            raise AssertionError("a piggybacked duplicate must not start its own build")

        original_fill = MeshUtils.fill_ghost_mesh_progressively
        MeshUtils.fill_ghost_mesh_progressively = _fail_if_called
        try:
            GhostObjectUtils._repair_ghost_mesh(self.ghost_prim)

            # The original's build finishes and populates the cache, exactly
            # as its own done callback would.
            cached_points = Vt.Vec3fArray([(0, 0, 0), (1, 0, 0), (0, 1, 0)])
            cached_indices = Vt.IntArray([0, 1, 2])
            cached_counts = Vt.IntArray([3])
            GhostMeshCache.store_mesh(
                source_path,
                source_stamp,
                relative_tcp_transform,
                _FakeMesh(cached_points, cached_indices, cached_counts),
            )
            original_build.set_result(None)
            await asyncio.sleep(0)  # let the piggybacked done-callback run
        finally:
            MeshUtils.fill_ghost_mesh_progressively = original_fill
            GhostMeshCache._pending_builds.pop(original_path, None)

        self.assertEqual(
            list(self.ghost_mesh.GetPointsAttr().Get()), list(cached_points)
        )
        self.assertIsNone(self.ghost_prim.GetCustomDataByKey(GHOST_MESH_PENDING_KEY))


TRIANGLE_VERTICES = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype=np.float64)
TRIANGLE_INDICES = np.array([[0, 1, 2]], dtype=np.int32)


class TestGhostMeshBuild(omni.kit.test.AsyncTestCase):
    """Covers MeshUtils.fill_ghost_mesh_progressively around its worker
    round trips: the build hands geometry to a worker process and resumes
    later, so it must recheck the target before writing the result back."""

    async def setUp(self):
        GhostMeshCache.clear()
        self.stage: Usd.Stage = Usd.Stage.CreateInMemory("TestGhostMeshBuild")
        self.source_prim = self.stage.DefinePrim("/World/Tool", "Xform")
        source_mesh = UsdGeom.Mesh.Define(self.stage, "/World/Tool/Geometry")
        source_mesh.CreatePointsAttr().Set(
            Vt.Vec3fArray([(0, 0, 0), (1, 0, 0), (0, 1, 0)])
        )
        source_mesh.CreateFaceVertexIndicesAttr().Set(Vt.IntArray([0, 1, 2]))
        source_mesh.CreateFaceVertexCountsAttr().Set(Vt.IntArray([3]))

        self.target_path = "/World/Ghost"
        self.build_token = "build-token-of-the-first-ghost"
        UsdGeom.Mesh.Define(self.stage, self.target_path).GetPrim().SetCustomDataByKey(
            GHOST_MESH_BUILD_TOKEN_KEY, self.build_token
        )

        # The real build shells out to a worker process for its native mesh
        # libraries, so the test drives that boundary instead: it releases
        # each pass by hand to control what the stage looks like on resume.
        self.build_calls = []
        self.release_build = asyncio.get_event_loop().create_future()
        self.build_started = asyncio.get_event_loop().create_future()
        # Set to hand the path over while the refinement worker runs, the one
        # takeover the test cannot stage from outside the build.
        self.hand_over_while_refining = False
        self._original_build = mesh_module._build_watertight_in_subprocess
        mesh_module._build_watertight_in_subprocess = self._fake_build

    async def tearDown(self):
        mesh_module._build_watertight_in_subprocess = self._original_build
        GhostMeshCache.clear()

    async def _fake_build(self, submeshes, decompose: bool = True):
        self.build_calls.append(decompose)
        if not self.build_started.done():
            self.build_started.set_result(None)
        await self.release_build
        if decompose and self.hand_over_while_refining:
            self._hand_the_path_to_a_later_ghost()
        return TRIANGLE_VERTICES, TRIANGLE_INDICES

    def _start_build(self) -> asyncio.Task:
        return MeshUtils.fill_ghost_mesh_progressively(
            source_prim=self.source_prim,
            target_path=self.target_path,
            build_token=self.build_token,
            mesh_offset_transform=Gf.Matrix4d().SetIdentity(),
        )

    def _hand_the_path_to_a_later_ghost(self) -> Usd.Prim:
        """Delete the ghost and let the next one take its path, the way
        get_next_free_path hands a freed path straight back out."""
        self.stage.RemovePrim(self.target_path)
        later_ghost = UsdGeom.Mesh.Define(self.stage, self.target_path).GetPrim()
        later_ghost.SetCustomDataByKey(
            GHOST_MESH_BUILD_TOKEN_KEY, "build-token-of-the-later-ghost"
        )
        return later_ghost

    def _written_points(self):
        return (
            UsdGeom.Mesh(self.stage.GetPrimAtPath(self.target_path))
            .GetPointsAttr()
            .Get()
        )

    async def test_the_built_mesh_is_not_smoothed_by_subdivision(self):
        task = self._start_build()
        await self.build_started
        self.release_build.set_result(None)
        await task

        mesh = UsdGeom.Mesh(self.stage.GetPrimAtPath(self.target_path))
        self.assertEqual(mesh.GetSubdivisionSchemeAttr().Get(), UsdGeom.Tokens.none)

    async def _priority_seen_by_the_worker(self, refinement: bool) -> int:
        """Run a child through the same command and flags as the worker and
        read back its niceness (Linux) or priority class (Windows)."""
        if sys.platform == "win32":
            # The handle types matter: as a plain int the pseudo handle gets
            # cut to 32 bits and GetPriorityClass fails with 0.
            probe = (
                "import ctypes; from ctypes import wintypes; "
                "k = ctypes.windll.kernel32; "
                "k.GetCurrentProcess.restype = wintypes.HANDLE; "
                "k.GetPriorityClass.argtypes = [wintypes.HANDLE]; "
                "print(k.GetPriorityClass(k.GetCurrentProcess()))"
            )
        else:
            probe = "import os; print(os.nice(0))"
        # Kit's own python, like the worker: sys.executable is Kit itself here.
        command = mesh_module.low_priority_command(
            [mesh_module.get_kit_python_executable(), "-c", probe]
        )
        process = await asyncio.create_subprocess_exec(
            *command,
            stdout=asyncio.subprocess.PIPE,
            creationflags=mesh_module.low_priority_creation_flags(refinement),
        )
        stdout, _ = await process.communicate()
        return int(stdout.decode().strip().splitlines()[-1])

    async def test_the_refinement_runs_below_the_priority_of_kit(self):
        priority = await self._priority_seen_by_the_worker(refinement=True)
        if sys.platform == "win32":
            self.assertEqual(priority, subprocess.IDLE_PRIORITY_CLASS)
        else:
            # The kernel caps niceness at 19.
            self.assertEqual(priority, min(os.nice(0) + 10, 19))

    async def test_the_hull_preview_stays_above_idle_priority_on_windows(self):
        if sys.platform != "win32":
            self.skipTest("Windows process priority classes")
        priority = await self._priority_seen_by_the_worker(refinement=False)
        self.assertEqual(priority, subprocess.BELOW_NORMAL_PRIORITY_CLASS)

    async def test_a_preview_only_build_leaves_the_ghost_pending(self):
        task = GhostMeshCache.start_preview_only(
            self.source_prim, self.target_path, Gf.Matrix4d().SetIdentity()
        )
        await self.build_started
        self.release_build.set_result(None)
        self.assertIsNone(await task)

        self.assertEqual(self.build_calls, [False])
        self.assertEqual(len(self._written_points()), len(TRIANGLE_VERTICES))
        target_prim = self.stage.GetPrimAtPath(self.target_path)
        self.assertTrue(GhostMeshCache.is_pending(target_prim))
        self.assertFalse(GhostMeshCache.is_building(self.target_path))

    async def test_aborts_without_writing_when_target_is_gone(self):
        task = self._start_build()
        await self.build_started
        # The scene switched while the worker was running: the ghost the
        # build was started for no longer exists.
        self.stage.RemovePrim(self.target_path)
        self.release_build.set_result(None)

        self.assertIsNone(await task)
        # _write_triangle_mesh would have defined the prim again.
        self.assertFalse(self.stage.GetPrimAtPath(self.target_path))
        # Aborted after the preview pass instead of going on to refine.
        self.assertEqual(self.build_calls, [False])

    async def test_preview_does_not_write_over_a_later_ghost(self):
        task = self._start_build()
        await self.build_started
        later_ghost = self._hand_the_path_to_a_later_ghost()
        self.release_build.set_result(None)

        self.assertIsNone(await task)
        self.assertIsNone(self._written_points())
        self.assertEqual(self.build_calls, [False])
        # The later ghost keeps its own claim on the path.
        self.assertEqual(
            later_ghost.GetCustomDataByKey(GHOST_MESH_BUILD_TOKEN_KEY),
            "build-token-of-the-later-ghost",
        )

    async def test_refinement_does_not_write_over_a_later_ghost(self):
        self.hand_over_while_refining = True
        self.release_build.set_result(None)

        self.assertIsNone(await self._start_build())
        self.assertEqual(self.build_calls, [False, True])
        self.assertIsNone(self._written_points())

    async def test_writes_preview_and_refined_mesh(self):
        self.release_build.set_result(None)
        refined_mesh = await self._start_build()

        self.assertIsNotNone(refined_mesh)
        self.assertEqual(self.build_calls, [False, True])
        self.assertEqual(len(self._written_points()), len(TRIANGLE_VERTICES))


class TestGhostsSharingOneBuild(omni.kit.test.AsyncTestCase):
    """A second ghost of the same tool and TCP, made while the first ghost's
    refinement runs, takes the hull preview now and the refined mesh when
    that refinement ends, instead of refining again."""

    SECOND_GHOST = "/World/GhostTwo"

    async def setUp(self):
        GhostMeshCache.clear()
        self.stage: Usd.Stage = Usd.Stage.CreateInMemory("TestGhostsSharingOneBuild")
        self.tool = self.stage.DefinePrim("/World/Tool", "Xform")
        self.tool.ApplyAPI(wb_schema.ToolAPI)
        UsdGeom.Xform.Define(self.stage, "/World/Tool/TCP")
        source_mesh = UsdGeom.Mesh.Define(self.stage, "/World/Tool/Geometry")
        source_mesh.CreatePointsAttr().Set(
            Vt.Vec3fArray([(0, 0, 0), (1, 0, 0), (0, 1, 0)])
        )
        source_mesh.CreateFaceVertexIndicesAttr().Set(Vt.IntArray([0, 1, 2]))
        source_mesh.CreateFaceVertexCountsAttr().Set(Vt.IntArray([3]))

        # Each refinement waits on its own gate, and its result is whatever
        # the test sets the gate to: the vertices and indices, or None for a
        # failed build. Previews return at once.
        self.refinement_gates: list[asyncio.Future] = []
        self._original_build = mesh_module._build_watertight_in_subprocess
        mesh_module._build_watertight_in_subprocess = self._fake_build
        # The test app does not register AddXformOp, and its error log would
        # fail the run; the xform ops play no part in the shared build.
        for patch in (
            mock.patch.object(GhostObjectUtils, "add_material_to_prim"),
            mock.patch("omni.kit.commands.execute"),
        ):
            patch.start()
            self.addCleanup(patch.stop)

    async def tearDown(self):
        mesh_module._build_watertight_in_subprocess = self._original_build
        GhostMeshCache.clear()

    async def _fake_build(self, submeshes, decompose: bool = True):
        if not decompose:
            return TRIANGLE_VERTICES, TRIANGLE_INDICES
        gate = asyncio.get_event_loop().create_future()
        self.refinement_gates.append(gate)
        return await gate

    async def _until(self, condition) -> None:
        for _ in range(200):
            if condition():
                return
            await asyncio.sleep(0)
        self.fail("the condition never became true")

    async def _add_ghost(self, target_path: str, wait_for_mesh: bool = False):
        return await GhostObjectUtils._convert_prim_to_ghost_prim(
            self.tool, "/World/Tool/TCP", target_path, wait_for_mesh
        )

    async def _start_first_ghost(self) -> Usd.Prim:
        first = await self._add_ghost("/World/GhostOne")
        await self._until(lambda: len(self.refinement_gates) == 1)
        return first

    def _is_pending(self, target_path: str) -> bool:
        return GhostMeshCache.is_pending(self.stage.GetPrimAtPath(target_path))

    async def test_the_second_ghost_follows_the_running_refinement(self):
        await self._start_first_ghost()

        await self._add_ghost(self.SECOND_GHOST)
        await self._until(lambda: not GhostMeshCache.is_building(self.SECOND_GHOST))

        self.assertEqual(len(self.refinement_gates), 1)
        self.assertTrue(self._is_pending(self.SECOND_GHOST))
        self.assertTrue(GhostMeshCache.is_following(self.SECOND_GHOST))

    async def test_the_follower_gets_the_refined_mesh_when_the_build_ends(self):
        await self._start_first_ghost()
        await self._add_ghost(self.SECOND_GHOST)

        self.refinement_gates[0].set_result((TRIANGLE_VERTICES, TRIANGLE_INDICES))
        await self._until(lambda: not self._is_pending(self.SECOND_GHOST))

        second = UsdGeom.Mesh(self.stage.GetPrimAtPath(self.SECOND_GHOST))
        self.assertEqual(len(second.GetPointsAttr().Get()), len(TRIANGLE_VERTICES))
        self.assertEqual(second.GetSubdivisionSchemeAttr().Get(), UsdGeom.Tokens.none)
        self.assertFalse(GhostMeshCache.is_following(self.SECOND_GHOST))
        self.assertEqual(len(self.refinement_gates), 1)

    async def test_the_repair_pass_leaves_a_follower_alone(self):
        await self._start_first_ghost()
        await self._add_ghost(self.SECOND_GHOST)

        with (
            use_stage(self.stage),
            mock.patch.object(
                GhostMeshCache,
                "compute_source_stamp",
                wraps=GhostMeshCache.compute_source_stamp,
            ) as compute_stamp,
        ):
            GhostObjectUtils.repair_pending_ghost_meshes()

        compute_stamp.assert_not_called()

    async def test_the_follower_builds_for_itself_when_the_shared_build_fails(self):
        await self._start_first_ghost()
        await self._add_ghost(self.SECOND_GHOST)

        self.refinement_gates[0].set_result(None)
        await self._until(lambda: len(self.refinement_gates) == 2)

        self.assertTrue(GhostMeshCache.is_building(self.SECOND_GHOST))
        self.assertTrue(self._is_pending(self.SECOND_GHOST))

    async def test_waiting_for_a_follower_waits_for_its_own_build_after_a_failure(
        self,
    ):
        await self._start_first_ghost()
        waiting = asyncio.ensure_future(
            self._add_ghost(self.SECOND_GHOST, wait_for_mesh=True)
        )
        await self._until(lambda: GhostMeshCache.is_following(self.SECOND_GHOST))

        self.refinement_gates[0].set_result(None)
        await self._until(lambda: len(self.refinement_gates) == 2)
        self.assertFalse(waiting.done())

        self.refinement_gates[1].set_result((TRIANGLE_VERTICES, TRIANGLE_INDICES))
        await waiting
        self.assertFalse(self._is_pending(self.SECOND_GHOST))


class TestGhostMeshBuildOwnership(omni.kit.test.AsyncTestCase):
    """Covers the claim GhostMeshCache.start_build stamps on its target: the
    token is what tells its own ghost from the next one handed the same
    path."""

    async def setUp(self):
        GhostMeshCache.clear()
        self.stage: Usd.Stage = Usd.Stage.CreateInMemory("TestGhostMeshBuildOwnership")
        self.source_prim = self.stage.DefinePrim("/World/Tool", "Xform")
        self.target_path = "/World/Ghost"
        UsdGeom.Mesh.Define(self.stage, self.target_path)

        # Stand in for the background builds, so the test decides when each
        # done callback runs.
        self.builds: list[asyncio.Future] = []
        self._original_fill = MeshUtils.fill_ghost_mesh_progressively
        MeshUtils.fill_ghost_mesh_progressively = self._fake_fill

    async def tearDown(self):
        MeshUtils.fill_ghost_mesh_progressively = self._original_fill
        for build in self.builds:
            if not build.done():
                build.set_result(None)
        GhostMeshCache.clear()

    def _fake_fill(self, *_args, **_kwargs):
        build = asyncio.get_event_loop().create_future()
        self.builds.append(build)
        return build

    @property
    def build(self) -> asyncio.Future:
        return self.builds[0]

    def _start_build(self):
        identity = Gf.Matrix4d().SetIdentity()
        return GhostMeshCache.start_build(
            self.source_prim,
            self.target_path,
            identity,
            self.source_prim.GetPath().pathString,
            STAMP,
            identity,
        )

    async def test_start_build_stamps_a_token_on_the_target(self):
        self._start_build()

        target_prim = self.stage.GetPrimAtPath(self.target_path)
        self.assertTrue(GhostMeshCache.is_pending(target_prim))
        self.assertTrue(target_prim.GetCustomDataByKey(GHOST_MESH_BUILD_TOKEN_KEY))

    async def test_a_finished_build_clears_its_own_markers(self):
        self._start_build()
        self.build.set_result(None)
        await asyncio.sleep(0)  # let the done callback run

        target_prim = self.stage.GetPrimAtPath(self.target_path)
        self.assertIsNone(target_prim.GetCustomDataByKey(GHOST_MESH_PENDING_KEY))
        self.assertIsNone(target_prim.GetCustomDataByKey(GHOST_MESH_BUILD_TOKEN_KEY))
        self.assertFalse(GhostMeshCache.is_building(self.target_path))

    async def test_a_finished_build_leaves_a_later_ghost_alone(self):
        self._start_build()
        # Deleted and recreated at the same path while the build ran: the
        # later ghost is pending on a build of its own.
        self.stage.RemovePrim(self.target_path)
        later_ghost = UsdGeom.Mesh.Define(self.stage, self.target_path).GetPrim()
        later_ghost.SetCustomDataByKey(GHOST_MESH_PENDING_KEY, True)
        later_ghost.SetCustomDataByKey(GHOST_MESH_BUILD_TOKEN_KEY, "later-token")

        self.build.set_result(None)
        await asyncio.sleep(0)  # let the done callback run

        self.assertTrue(GhostMeshCache.is_pending(later_ghost))
        self.assertEqual(
            later_ghost.GetCustomDataByKey(GHOST_MESH_BUILD_TOKEN_KEY), "later-token"
        )
        self.assertFalse(GhostMeshCache.is_building(self.target_path))

    async def test_start_build_cancels_the_orphaned_build_at_the_path(self):
        self._start_build()
        # Deleted and handed straight back out to the next ghost before the
        # hierarchy change reached cancel_deleted_builds.
        self.stage.RemovePrim(self.target_path)
        UsdGeom.Mesh.Define(self.stage, self.target_path)

        self._start_build()

        first_build, second_build = self.builds
        self.assertTrue(first_build.cancelled())
        self.assertIs(
            GhostMeshCache._pending_builds[self.target_path].task, second_build
        )

    async def test_clear_cancels_in_flight_builds(self):
        self._start_build()

        GhostMeshCache.clear()

        self.assertTrue(self.build.cancelled())
        self.assertFalse(GhostMeshCache.is_building(self.target_path))


class _FakeWorker:
    """Stands in for the mesh worker process asyncio would start."""

    def __init__(self, output_path: str, release: asyncio.Future):
        self._output_path = output_path
        self._release = release
        self.returncode: int | None = None
        self.killed = False

    async def communicate(self) -> tuple[bytes, bytes]:
        await self._release
        np.savez(
            self._output_path, vertices=TRIANGLE_VERTICES, triangles=TRIANGLE_INDICES
        )
        self.returncode = 0
        return b"", b""

    def kill(self) -> None:
        self.killed = True

    async def wait(self) -> int:
        return -9


class TestGhostMeshBuildQueue(omni.kit.test.AsyncTestCase):
    """Covers the worker slot in mesh._build_watertight_in_subprocess: a
    cancelled build must give up its worker and the slot, and a preview must
    not wait behind a refinement."""

    async def setUp(self):
        self.workers: list[_FakeWorker] = []
        self.release_worker = asyncio.get_event_loop().create_future()
        self._exec_patch = mock.patch(
            "asyncio.create_subprocess_exec", new=self._fake_exec
        )
        self._exec_patch.start()

    async def tearDown(self):
        self._exec_patch.stop()
        if not self.release_worker.done():
            self.release_worker.set_result(None)

    async def _fake_exec(self, *args, **_kwargs) -> _FakeWorker:
        worker = _FakeWorker(output_path=args[-1], release=self.release_worker)
        self.workers.append(worker)
        return worker

    def _start_build(self, decompose: bool) -> asyncio.Task:
        return asyncio.ensure_future(
            mesh_module._build_watertight_in_subprocess(
                [(TRIANGLE_VERTICES, TRIANGLE_INDICES)], decompose=decompose
            )
        )

    async def _worker_started(self) -> _FakeWorker:
        for _ in range(100):
            if self.workers:
                return self.workers[-1]
            await asyncio.sleep(0)
        self.fail("the build never started its worker")

    async def test_cancel_kills_the_worker_and_frees_the_slot(self):
        build = self._start_build(decompose=True)
        worker = await self._worker_started()
        self.assertTrue(mesh_module._mesh_build_slot.locked())

        build.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await build

        self.assertTrue(worker.killed)
        self.assertFalse(mesh_module._mesh_build_slot.locked())

    async def test_preview_does_not_wait_for_a_running_refinement(self):
        await mesh_module._mesh_build_slot.acquire()
        try:
            self.release_worker.set_result(None)
            vertices, _ = await asyncio.wait_for(
                self._start_build(decompose=False), timeout=10
            )
        finally:
            mesh_module._mesh_build_slot.release()

        self.assertEqual(len(vertices), len(TRIANGLE_VERTICES))

    async def test_refinement_waits_for_the_slot(self):
        await mesh_module._mesh_build_slot.acquire()
        build = self._start_build(decompose=True)
        for _ in range(10):
            await asyncio.sleep(0)
        self.assertEqual(self.workers, [])

        mesh_module._mesh_build_slot.release()
        self.release_worker.set_result(None)
        vertices, _ = await asyncio.wait_for(build, timeout=10)

        self.assertEqual(len(self.workers), 1)
        self.assertEqual(len(vertices), len(TRIANGLE_VERTICES))


class TestGhostListWithoutACurrentStage(omni.kit.test.AsyncTestCase):
    """A stage event can arrive while there is no current stage; the ghost list
    and the repair it feeds then find nothing instead of raising."""

    async def test_no_current_stage_lists_no_ghosts(self):
        with mock.patch(
            "isaacsim.core.utils.stage.get_current_stage", return_value=None
        ):
            self.assertEqual([], GhostObjectUtils.get_ghost_object_prim_paths())

    async def test_no_current_stage_repairs_nothing(self):
        with mock.patch(
            "isaacsim.core.utils.stage.get_current_stage", return_value=None
        ):
            GhostObjectUtils.repair_pending_ghost_meshes()


class TestGhostListSkipsExpiredPrims(omni.kit.test.AsyncTestCase):
    """A prim that expires under the traversal is left out; the ghosts after it are
    still listed."""

    async def test_an_expired_prim_is_skipped(self):
        stage = Usd.Stage.CreateInMemory("TestGhostListSkipsExpiredPrims")
        for path in ("/World/expiring", "/World/ghost"):
            wb_schema.GhostObjectAPI.Apply(stage.DefinePrim(path, "Xform"))
        real_check = GhostObjectUtils.is_ghost_object

        def expire(prim):
            if prim.GetName() == "expiring":
                raise Tf.CppException("Used expired 'Xform' prim </World/expiring>")
            return real_check(prim)

        with (
            mock.patch(
                "isaacsim.core.utils.stage.get_current_stage", return_value=stage
            ),
            mock.patch.object(GhostObjectUtils, "is_ghost_object", side_effect=expire),
        ):
            paths = GhostObjectUtils.get_ghost_object_prim_paths()

        self.assertEqual(["/World/ghost"], paths)

    async def test_a_traversal_that_expires_keeps_the_ghosts_before(self):
        stage = Usd.Stage.CreateInMemory("TestGhostListTraversalExpires")
        ghost = stage.DefinePrim("/World/ghost", "Xform")
        wb_schema.GhostObjectAPI.Apply(ghost)

        def traverse():
            yield ghost
            raise RuntimeError("Iterator points to expired 'Xform' prim </World/gone>")

        fake_stage = mock.Mock()
        fake_stage.Traverse.side_effect = traverse
        with mock.patch(
            "isaacsim.core.utils.stage.get_current_stage", return_value=fake_stage
        ):
            paths = GhostObjectUtils.get_ghost_object_prim_paths()

        self.assertEqual(["/World/ghost"], paths)
