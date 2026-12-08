"""Two things the joint rings and zones must not get wrong about the past and
about their surroundings: a winding read before a reset is not the winding of
the joint after it, and showing an overlay never shows what the user hid."""

import math
from unittest.mock import patch

import omni.kit.app
import omni.kit.test
import omni.timeline
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

import wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service as service_module
from wandelbots.omni.core.joint_limits.limits import JointLimit, LimitState
from wandelbots.omni.core.safety.fetch import SafetyZoneSet
from wandelbots.omni.core.safety.zones import SafetyZone
from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    MotionStreamConfiguration,
    get_motion_group_configuration_from_prim,
)
from wandelbots.omni.ui.tool.motion_group_inspector.joint_limit_service import (
    JointLimitService,
)
from wandelbots.omni.visualization.joint_limits import (
    author_joint_limits,
    joint_limits_path,
    set_joint_limits_visible,
    update_joint_limits,
)
from wandelbots.omni.visualization.safety_zones import (
    author_safety_zones,
    set_safety_zones_visible,
    set_zone_visible,
    zone_path,
)

ROBOT = "/World/robot"
JOINT = f"{ROBOT}/joint_1"
_MEASURED = "state:angular:physics:position"


def _own_visibility(prim):
    return UsdGeom.Imageable(prim).GetVisibilityAttr().Get()


def _hide(prim):
    UsdGeom.Imageable(prim).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)


class TestWindingIsNeverGuessed(omni.kit.test.AsyncTestCase):
    """The bodies tell a joint's angle modulo a turn. While the simulation runs
    the measured state gives the turn; otherwise the position is unknown, however
    little time has passed since it was last read."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        UsdGeom.Xform.Define(self.stage, ROBOT)
        # Bodies, so PhysX has something to build the joint from when the
        # timeline plays.
        link_0 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        link_1 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_1")
        UsdPhysics.RigidBodyAPI.Apply(link_1.GetPrim())
        self.turn = link_1.AddRotateYOp()
        self.turn.Set(0.0)
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, JOINT)
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        # A range of 720 degrees: no single winding of a reading fits it.
        joint.CreateLowerLimitAttr(-360.0)
        joint.CreateUpperLimitAttr(360.0)
        self.measured = joint.GetPrim().CreateAttribute(
            _MEASURED, Sdf.ValueTypeNames.Float
        )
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
        ).apply_to_prim(self.stage)
        self.config = get_motion_group_configuration_from_prim(
            self.stage.GetPrimAtPath(ROBOT)
        )
        self.limit = JointLimit("joint_1", -math.pi, math.pi)
        self.running = True

        async def fetch(_configuration, joint_names):
            return [self.limit for _ in joint_names]

        self._patches = [
            patch.object(service_module, "fetch_joint_limits", fetch),
            patch.object(
                service_module, "motion_group_joint_paths", lambda _p: [JOINT]
            ),
            patch.object(service_module, "is_simulation_running", lambda: self.running),
        ]
        for started in self._patches:
            started.start()
        self.service = JointLimitService()
        self.addCleanup(self.service.stop_following)
        await self.service.load(self.config)

    async def tearDown(self):
        for started in self._patches:
            started.stop()
        omni.timeline.get_timeline_interface().stop()
        await omni.usd.get_context().new_stage_async()

    def _bodies_at(self, degrees, measured=None):
        self.turn.Set(degrees)
        if measured is None:
            self.measured.Clear()
        else:
            self.measured.Set(measured)

    def _position(self):
        return self.service.angles(self.config)[0]

    async def _reset_the_timeline(self):
        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        await omni.kit.app.get_app().next_update_async()
        timeline.stop()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def test_a_joint_read_past_half_a_turn_while_running_keeps_its_turn(self):
        self._bodies_at(-10.0, measured=350.0)
        self.assertAlmostEqual(math.radians(350.0), self._position(), places=4)
        self.assertEqual(LimitState.OUTSIDE, self.limit.state(self._position()))

    async def test_the_turn_is_forgotten_when_the_timeline_is_reset(self):
        self._bodies_at(-10.0, measured=350.0)
        self.assertAlmostEqual(math.radians(350.0), self._position(), places=4)

        await self._reset_the_timeline()
        self.running = False
        self._bodies_at(0.0)

        # Unwrapped against the old 350 this would read 360 and be outside.
        self.assertIsNone(self._position())
        self.assertEqual(LimitState.UNKNOWN, self.limit.state(self._position()))

    async def test_the_turn_is_unknown_when_the_simulation_is_not_running(self):
        self._bodies_at(-10.0, measured=350.0)
        self.assertAlmostEqual(math.radians(350.0), self._position(), places=4)

        self.running = False
        self._bodies_at(-9.0)

        self.assertIsNone(self._position())

    async def test_a_joint_moved_unobserved_is_not_read_as_a_short_turn(self):
        # Read at 0 degrees while the simulation ran, then the bodies stand at
        # +200 degrees, which they show as -160, inside -180..180: the move was
        # not seen, so it is not told.
        self._bodies_at(0.0, measured=0.0)
        self.assertAlmostEqual(0.0, self._position(), places=4)

        self.running = False
        self._bodies_at(200.0)

        self.assertIsNone(self._position())
        self.assertEqual(LimitState.UNKNOWN, self.limit.state(self._position()))


class _RingScene(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestOverlayVisibility")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        self.robot = UsdGeom.Xform.Define(self.stage, ROBOT).GetPrim()
        link_0 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        link_1 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_1")
        link_1.AddRotateYOp().Set(0.0)
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, JOINT)
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([f"{ROBOT}/link_0"])
        joint.CreateBody1Rel().SetTargets([f"{ROBOT}/link_1"])
        joint.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, 0.5))
        self.limit = JointLimit("joint_1", math.radians(-90.0), math.radians(60.0))

    def _group(self):
        return self.stage.GetPrimAtPath(joint_limits_path(ROBOT))

    def _needle(self):
        return self.stage.GetPrimAtPath(f"{joint_limits_path(ROBOT)}/Joint_0/Needle")

    def _author(self):
        return author_joint_limits(self.stage, ROBOT, [JOINT], [self.limit])


class TestRingsLeaveWhatTheUserHidAlone(_RingScene):
    async def test_a_hidden_group_stays_hidden_when_the_needle_comes_back(self):
        self._author()
        update_joint_limits(self.stage, ROBOT, [None])
        set_joint_limits_visible(self.stage, ROBOT, False)

        update_joint_limits(self.stage, ROBOT, [math.radians(10.0)])

        self.assertEqual(UsdGeom.Tokens.invisible, _own_visibility(self._group()))

    async def test_a_hidden_robot_stays_hidden_when_the_needle_comes_back(self):
        self._author()
        update_joint_limits(self.stage, ROBOT, [None])
        _hide(self.robot)

        update_joint_limits(self.stage, ROBOT, [math.radians(10.0)])

        self.assertEqual(UsdGeom.Tokens.invisible, _own_visibility(self.robot))
        self.assertEqual(
            UsdGeom.Tokens.invisible,
            UsdGeom.Imageable(self._group()).ComputeVisibility(),
        )

    async def test_the_needle_itself_comes_back_with_a_position(self):
        self._author()
        update_joint_limits(self.stage, ROBOT, [None])
        self.assertEqual(UsdGeom.Tokens.invisible, _own_visibility(self._needle()))

        update_joint_limits(self.stage, ROBOT, [math.radians(10.0)])

        self.assertEqual(UsdGeom.Tokens.inherited, _own_visibility(self._needle()))

    async def test_showing_the_rings_does_not_show_a_hidden_robot(self):
        self._author()
        set_joint_limits_visible(self.stage, ROBOT, False)
        _hide(self.robot)

        set_joint_limits_visible(self.stage, ROBOT, True)

        self.assertEqual(UsdGeom.Tokens.inherited, _own_visibility(self._group()))
        self.assertEqual(UsdGeom.Tokens.invisible, _own_visibility(self.robot))

    async def test_a_needle_that_is_already_right_is_not_written_again(self):
        self._author()
        update_joint_limits(self.stage, ROBOT, [math.radians(10.0)])
        before = self.stage.GetRootLayer().ExportToString()
        update_joint_limits(self.stage, ROBOT, [math.radians(10.0)])
        self.assertEqual(before, self.stage.GetRootLayer().ExportToString())


class TestZonesLeaveWhatTheUserHidAlone(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = Usd.Stage.CreateInMemory("TestZoneVisibility")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")
        self.robot = UsdGeom.Xform.Define(self.stage, ROBOT).GetPrim()
        link_0 = UsdGeom.Xform.Define(self.stage, f"{ROBOT}/link_0")
        UsdPhysics.RigidBodyAPI.Apply(link_0.GetPrim())
        part = wb_v2_models.Collider(
            shape=wb_v2_models.ColliderShape(
                wb_v2_models.Sphere(shape_type="sphere", radius=100.0)
            ),
            pose=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
        )
        author_safety_zones(
            self.stage,
            ROBOT,
            SafetyZoneSet(
                zones=[
                    SafetyZone(zone_id="1", name="", parts=(part,), restricted=True)
                ],
                mounting=wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
            ),
        )

    async def test_showing_the_zones_does_not_show_a_hidden_robot(self):
        set_safety_zones_visible(self.stage, ROBOT, False)
        _hide(self.robot)

        set_safety_zones_visible(self.stage, ROBOT, True)

        self.assertEqual(UsdGeom.Tokens.invisible, _own_visibility(self.robot))
        group = self.stage.GetPrimAtPath(f"{ROBOT}/SafetyZones")
        self.assertEqual(UsdGeom.Tokens.inherited, _own_visibility(group))

    async def test_showing_one_zone_does_not_show_the_hidden_group(self):
        set_safety_zones_visible(self.stage, ROBOT, False)

        set_zone_visible(self.stage, ROBOT, "1", True)

        group = self.stage.GetPrimAtPath(f"{ROBOT}/SafetyZones")
        self.assertEqual(UsdGeom.Tokens.invisible, _own_visibility(group))
        zone = self.stage.GetPrimAtPath(zone_path(ROBOT, "1"))
        self.assertEqual(UsdGeom.Tokens.inherited, _own_visibility(zone))
