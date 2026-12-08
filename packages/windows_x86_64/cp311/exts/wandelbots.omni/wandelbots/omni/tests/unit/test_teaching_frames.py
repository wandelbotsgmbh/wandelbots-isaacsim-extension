"""Dataset frames: the reference a taught pose is stored against.

Every prim that holds poses is a frame. What is tested here is the bookkeeping that turns
repeated resolutions into one frame per prim, nested like the stage, with identifiers
that stay put across revisions.
"""

from __future__ import annotations

import omni.kit.test
from wandelbots_api_client.v2.models import DatasetFrame

from wandelbots.omni.core.teaching_datasets.frames import (
    IDENTITY_POSE,
    PRIM_PATH_KEY,
    FrameBuilder,
    PrimFrame,
    frame_id_for_motion_group,
    within_frames,
)
from wandelbots.omni.core.teaching_datasets.slugs import is_slug
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DATASET,
    FRAME_ID,
    MOTION_GROUP,
)

TABLE = PrimFrame(
    prim_path="/World/table",
    name="table",
    world_pose=WSPose(pose=[1000.0, 0.0, 500.0, 0.0, 0.0, 0.0]),
)
FIXTURE = PrimFrame(
    prim_path="/World/table/fixture",
    name="fixture",
    world_pose=WSPose(pose=[1200.0, 0.0, 500.0, 0.0, 0.0, 0.0]),
    parent_frame_path="/World/table",
)


class TestFrameIdentifiers(omni.kit.test.AsyncTestCase):
    async def test_identifier_is_derived_from_the_motion_group(self):
        self.assertEqual(frame_id_for_motion_group(MOTION_GROUP), FRAME_ID)

    async def test_identifier_is_a_valid_slug(self):
        """The server rejects anything else with a 422."""
        for motion_group in ["0@ur10e", "12@KUKA_KR16", "3@abb.irb-2600"]:
            self.assertTrue(is_slug(frame_id_for_motion_group(motion_group)))

    async def test_identifier_is_not_prefixed_twice(self):
        """``0@ur10e`` is not a slug on its own, so the whole name is slugified once."""
        self.assertEqual(frame_id_for_motion_group("0@ur10e"), "mg-0-ur10e-base")

    async def test_empty_motion_group_is_rejected(self):
        with self.assertRaises(ValueError):
            frame_id_for_motion_group("  ")


class TestFrameBuilder(omni.kit.test.AsyncTestCase):
    async def test_pose_under_no_prim_lives_in_the_world(self):
        builder = FrameBuilder(DATASET)
        resolution = builder.resolve(None)
        self.assertIsNone(resolution.frame)
        self.assertEqual(resolution.frame_world_pose.pose, IDENTITY_POSE.pose)
        self.assertEqual(builder.frames(), [])

    async def test_the_prim_holding_a_pose_is_its_frame(self):
        builder = FrameBuilder(DATASET)
        resolution = builder.resolve(TABLE)
        self.assertEqual(resolution.frame, "table")
        self.assertEqual(resolution.frame_world_pose.pose, TABLE.world_pose.pose)

        frames = builder.frames()
        self.assertEqual([frame.frame for frame in frames], ["table"])
        self.assertEqual(list(frames[0].pose.position), TABLE.world_pose.pose[:3])
        self.assertIsNone(frames[0].reference_frame)
        self.assertEqual(frames[0].metadata[PRIM_PATH_KEY], "/World/table")

    async def test_one_frame_per_prim_however_many_poses(self):
        builder = FrameBuilder(DATASET)
        for _ in range(5):
            builder.resolve(TABLE)
        self.assertEqual(len(builder.frames()), 1)

    async def test_a_frame_hangs_from_the_prim_above_that_holds_poses(self):
        builder = FrameBuilder(DATASET)
        builder.resolve(FIXTURE)
        builder.resolve(TABLE)
        fixture = {frame.frame: frame for frame in builder.frames()}["fixture"]
        self.assertEqual(fixture.reference_frame, "table")
        self.assertEqual(list(fixture.pose.position), [200.0, 0.0, 0.0])

    async def test_a_frame_whose_parent_holds_no_published_pose_stands_in_the_world(
        self,
    ):
        builder = FrameBuilder(DATASET)
        builder.resolve(FIXTURE)
        (fixture,) = builder.frames()
        self.assertIsNone(fixture.reference_frame)
        self.assertEqual(list(fixture.pose.position), FIXTURE.world_pose.pose[:3])

    async def test_prims_of_the_same_name_get_distinct_identifiers(self):
        builder = FrameBuilder(DATASET)
        first = builder.resolve(PrimFrame("/World/a/poses", "poses", IDENTITY_POSE))
        second = builder.resolve(PrimFrame("/World/b/poses", "poses", IDENTITY_POSE))
        self.assertEqual((first.frame, second.frame), ("poses", "poses-2"))

    async def test_a_prim_keeps_the_identifier_of_the_previous_revision(self):
        previous = [
            DatasetFrame(
                frame="poses",
                name="poses",
                pose=IDENTITY_POSE.to_nova_pose(),
                dataset=DATASET,
                metadata={PRIM_PATH_KEY: "/World/b/poses"},
            )
        ]
        builder = FrameBuilder(DATASET, previous)
        first = builder.resolve(PrimFrame("/World/a/poses", "poses", IDENTITY_POSE))
        second = builder.resolve(PrimFrame("/World/b/poses", "poses", IDENTITY_POSE))
        self.assertEqual((first.frame, second.frame), ("poses-2", "poses"))

    async def test_a_frame_named_like_a_frame_no_prim_keeps_takes_its_place(self):
        previous = [
            DatasetFrame(
                frame="poses",
                name="poses",
                pose=IDENTITY_POSE.to_nova_pose(),
                dataset=DATASET,
                metadata={PRIM_PATH_KEY: "/World/deleted/poses"},
            )
        ]
        builder = FrameBuilder(DATASET, previous)
        prim_frame = PrimFrame("/World/a/poses", "poses", IDENTITY_POSE)
        builder.reserve([prim_frame])

        self.assertEqual("poses", builder.resolve(prim_frame).frame)

    async def test_a_robot_frame_keeps_the_identifier_the_import_matches(self):
        robot = PrimFrame("/World/ur10e", "ur10e", IDENTITY_POSE, frame_id=FRAME_ID)
        self.assertEqual(FrameBuilder(DATASET).resolve(robot).frame, FRAME_ID)


class TestRobotFramesKeepTheirIdentifier(omni.kit.test.AsyncTestCase):
    """The import reads a robot's frame identifier as link_0 of that robot."""

    ROBOT = PrimFrame("/World/ur10e", "ur10e", IDENTITY_POSE, frame_id=FRAME_ID)

    async def test_an_identifier_of_another_convention_is_not_reused_for_a_robot(self):
        converted = DatasetFrame(
            frame="base-0",
            name="$WORLD",
            pose=IDENTITY_POSE.to_nova_pose(),
            dataset=DATASET,
            metadata={PRIM_PATH_KEY: "/World/ur10e"},
        )
        builder = FrameBuilder(DATASET, [converted])

        self.assertEqual(FRAME_ID, builder.resolve(self.ROBOT).frame)

    async def test_a_prim_named_like_a_robot_frame_does_not_take_its_identifier(self):
        lookalike = PrimFrame("/World/" + FRAME_ID, FRAME_ID, IDENTITY_POSE)
        builder = FrameBuilder(DATASET)
        builder.reserve([lookalike, self.ROBOT])

        first = builder.resolve(lookalike).frame
        second = builder.resolve(self.ROBOT).frame

        self.assertEqual(FRAME_ID, second)
        self.assertNotEqual(first, second)
        self.assertEqual(2, len({frame.frame for frame in builder.frames()}))


WORLD = PrimFrame("/World", "World", WSPose(pose=[0.0] * 6))
IMPORT = PrimFrame(
    "/World/chris_ds_v1",
    "chris_ds_v1",
    WSPose(pose=[100.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    parent_frame_path="/World",
    parent_frame=WORLD,
)
POSES = PrimFrame(
    "/World/chris_ds_v1/poses",
    "poses",
    WSPose(pose=[150.0, 20.0, 0.0, 0.0, 0.0, 0.0]),
    parent_frame_path="/World/chris_ds_v1",
    parent_frame=IMPORT,
)


class TestWithinFrames(omni.kit.test.AsyncTestCase):
    """Only the kept frames are exported; what sat in a cleared one moves up."""

    async def test_a_cleared_frame_hangs_the_one_below_from_the_next_kept_one(self):
        kept = within_frames(POSES, {"/World", "/World/chris_ds_v1/poses"})

        builder = FrameBuilder(DATASET)
        builder.resolve(kept)
        by_path = {frame.metadata[PRIM_PATH_KEY]: frame for frame in builder.frames()}

        self.assertEqual({"/World", "/World/chris_ds_v1/poses"}, set(by_path))
        poses = by_path["/World/chris_ds_v1/poses"]
        self.assertEqual(by_path["/World"].frame, poses.reference_frame)
        # Still where the stage has it: relative to the world frame now.
        for expected, actual in zip([150.0, 20.0, 0.0], poses.pose.position):
            self.assertAlmostEqual(expected, actual, places=6)

    async def test_a_cleared_frame_of_the_pose_gives_the_next_kept_one(self):
        kept = within_frames(POSES, {"/World"})

        self.assertEqual("/World", kept.prim_path)
        self.assertIsNone(kept.parent_frame)

    async def test_with_no_kept_frame_the_pose_is_in_the_world(self):
        self.assertIsNone(within_frames(POSES, set()))

    async def test_with_every_frame_kept_the_chain_stays(self):
        kept = within_frames(
            POSES, {"/World", "/World/chris_ds_v1", "/World/chris_ds_v1/poses"}
        )

        self.assertEqual("/World/chris_ds_v1", kept.parent_frame_path)
        self.assertEqual("/World", kept.parent_frame.parent_frame_path)
