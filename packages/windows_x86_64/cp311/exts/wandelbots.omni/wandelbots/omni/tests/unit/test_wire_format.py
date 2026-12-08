"""Unit tests for translating datasets between the shape of NOVA 26.9 and that of 26.8."""

from __future__ import annotations

import omni.kit.test

from wandelbots_api_client.v2.models import CreateDatasetRequest
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    UNKNOWN_TCP_KEY,
    configuration_of,
    frame_id_of,
)
from wandelbots.omni.core.teaching_datasets.datasets import parse_dataset
from wandelbots.omni.core.teaching_datasets.wire_format import (
    TCP_METADATA_KEY,
    speaks_anchored_poses,
    to_anchored_shape,
    to_legacy_request,
    to_legacy_shape,
)

BRANCH = {"wrist_branch": "NO_FLIP", "elbow_branch": "UP", "shoulder_branch": "FRONT"}


def _anchored_dataset() -> dict:
    """A dataset as NOVA 26.9 sends it: one pose in a frame, one in the world."""
    return {
        "dataset": "cell-poses",
        "revision": 3,
        "created_at": "2026-10-27T07:50:44Z",
        "updated_at": "2026-10-27T07:50:44Z",
        "frames": [
            {
                "frame": "fixture",
                "dataset": "cell-poses",
                "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0]},
                "reference_frame": None,
            }
        ],
        "poses": [
            {
                "dataset_pose": "pick",
                "dataset": "cell-poses",
                "pose": {"position": [0, 0, 717.0], "orientation": [0, 0, 0]},
                "frame": {"type": "dataset_frame", "frame": "fixture"},
                "tcp": "Gripper",
                "kinematic_configuration": {
                    "type": "specified",
                    "kinematic_branch": BRANCH,
                },
            },
            {
                "dataset_pose": "home",
                "dataset": "cell-poses",
                "pose": {"position": [500.0, 0, 900.0], "orientation": [0, 0, 0]},
                "frame": {"type": "world"},
                "tcp": "Flange",
                "kinematic_configuration": {"type": "unspecified"},
            },
        ],
        "command_routines": [],
    }


def _legacy_dataset() -> dict:
    """The same dataset as NOVA 26.8 sends it."""
    return to_legacy_shape(_anchored_dataset())


def _parse(raw: dict):
    return parse_dataset(raw, action="Reading the test dataset")


class TestReading(omni.kit.test.AsyncTestCase):
    async def test_a_26_9_dataset_parses(self):
        pick, home = _parse(_anchored_dataset()).poses

        self.assertEqual(frame_id_of(pick.frame), "fixture")
        self.assertEqual(
            configuration_of(
                pick.kinematic_configuration
            ).kinematic_branch.shoulder_branch,
            "FRONT",
        )
        self.assertIsNone(frame_id_of(home.frame))
        self.assertIsNone(configuration_of(home.kinematic_configuration))

    async def test_a_26_8_dataset_parses_into_the_same_poses(self):
        anchored = _parse(_anchored_dataset()).poses
        legacy = _parse(_legacy_dataset()).poses

        for from_26_9, from_26_8 in zip(anchored, legacy):
            self.assertEqual(from_26_8.frame, from_26_9.frame)
            self.assertEqual(
                from_26_8.kinematic_configuration, from_26_9.kinematic_configuration
            )

    async def test_each_pose_keeps_the_tcp_it_was_taught_with(self):
        pick, home = _parse(_anchored_dataset()).poses

        self.assertEqual(pick.tcp, "Gripper")
        self.assertEqual(home.tcp, "Flange")

    async def test_a_pose_of_26_8_without_a_tcp_is_on_the_flange(self):
        poses = _parse(_legacy_dataset()).poses

        self.assertEqual([pose.tcp for pose in poses], [FLANGE_TCP] * 2)

    async def test_a_pose_of_26_8_without_a_tcp_is_marked_as_not_stating_one(self):
        poses = _parse(_legacy_dataset()).poses

        for pose in poses:
            self.assertEqual(pose.metadata[UNKNOWN_TCP_KEY], "true")

    async def test_a_pose_of_26_8_with_a_tcp_is_not_marked(self):
        legacy = _legacy_dataset()
        legacy["poses"][0]["metadata"] = {TCP_METADATA_KEY: "Gripper"}

        pick = _parse(legacy).poses[0]

        self.assertNotIn(UNKNOWN_TCP_KEY, pick.metadata or {})

    async def test_a_pose_of_26_9_that_states_the_flange_is_not_marked(self):
        home = _parse(_anchored_dataset()).poses[1]

        self.assertEqual(home.tcp, FLANGE_TCP)
        self.assertNotIn(UNKNOWN_TCP_KEY, home.metadata or {})

    async def test_a_pose_of_26_8_keeps_its_tcp_in_the_metadata(self):
        legacy = _legacy_dataset()
        legacy["poses"][0]["metadata"] = {TCP_METADATA_KEY: "Gripper", "note": "x"}

        pick = _parse(legacy).poses[0]

        self.assertEqual(pick.tcp, "Gripper")
        self.assertEqual(pick.metadata, {"note": "x"})

    async def test_the_metadata_wins_over_a_flange_a_migration_stated(self):
        raw = _anchored_dataset()
        raw["poses"][1]["metadata"] = {TCP_METADATA_KEY: "Gripper"}

        self.assertEqual(_parse(raw).poses[1].tcp, "Gripper")

    async def test_a_tool_stated_on_26_9_wins_over_the_metadata(self):
        raw = _anchored_dataset()
        raw["poses"][1]["tcp"] = "Welder"
        raw["poses"][1]["metadata"] = {TCP_METADATA_KEY: "Gripper"}

        self.assertEqual(_parse(raw).poses[1].tcp, "Welder")

    async def test_a_local_pose_reference_of_26_8_names_its_pose_in_dataset_pose(self):
        reference = {"type": "local_pose", "pose_id": "pick"}

        self.assertEqual(
            to_anchored_shape(reference), {"type": "local_pose", "dataset_pose": "pick"}
        )

    async def test_an_inline_pose_of_26_8_is_anchored(self):
        inline = {
            "type": "inline_pose",
            "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0]},
            "frame": "fixture",
            "tcp": "Gripper",
        }

        anchored = to_anchored_shape(inline)

        self.assertEqual(
            anchored["frame"], {"type": "dataset_frame", "frame": "fixture"}
        )
        self.assertEqual(anchored["kinematic_configuration"], {"type": "unspecified"})
        self.assertEqual(anchored["tcp"], "Gripper")

    async def test_data_in_the_26_9_shape_passes_unchanged(self):
        raw = _anchored_dataset()

        self.assertEqual(to_anchored_shape(raw), raw)

    async def test_a_cached_cross_dataset_pose_is_left_out(self):
        reference = {
            "type": "dataset_pose",
            "cell": "cell",
            "dataset": "other",
            "dataset_pose": "pick",
            "resolved_pose": {
                "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0]}
            },
        }

        self.assertNotIn("resolved_pose", to_anchored_shape(reference))

    async def test_metadata_is_left_as_it_is(self):
        metadata = {"type": "local_pose", "pose_id": "a note"}
        raw = _legacy_dataset()
        raw["poses"][0]["metadata"] = dict(metadata)

        read = to_anchored_shape(raw)["poses"][0]["metadata"]

        self.assertEqual(read, {**metadata, UNKNOWN_TCP_KEY: "true"})


class TestPublishingTo26_8(omni.kit.test.AsyncTestCase):
    def _request(self) -> dict:
        read = _parse(_anchored_dataset())
        return CreateDatasetRequest(
            dataset=read.dataset, poses=read.poses, frames=read.frames
        ).to_dict()

    async def test_a_round_trip_gives_back_what_26_8_sent(self):
        legacy = to_legacy_request(self._request())

        for sent, received in zip(legacy["poses"], _legacy_dataset()["poses"]):
            self.assertEqual(sent["frame"], received["frame"])
            self.assertEqual(
                sent["kinematic_configuration"], received["kinematic_configuration"]
            )

    async def test_the_tcp_goes_into_the_metadata(self):
        legacy = to_legacy_request(self._request())

        self.assertTrue(all("tcp" not in pose for pose in legacy["poses"]))
        self.assertEqual(
            [pose["metadata"][TCP_METADATA_KEY] for pose in legacy["poses"]],
            ["Gripper", "Flange"],
        )

    async def test_a_local_pose_reference_names_its_pose_in_pose_id(self):
        reference = {"type": "local_pose", "dataset_pose": "pick"}

        self.assertEqual(
            to_legacy_shape(reference), {"type": "local_pose", "pose_id": "pick"}
        )

    async def test_an_inline_pose_keeps_its_tcp(self):
        inline = {
            "type": "inline_pose",
            "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0]},
            "frame": {"type": "world"},
            "tcp": "Gripper",
            "kinematic_configuration": {"type": "unspecified"},
        }

        legacy = to_legacy_shape(inline)

        self.assertEqual(legacy["tcp"], "Gripper")
        self.assertIsNone(legacy["frame"])
        self.assertIsNone(legacy["kinematic_configuration"])

    async def test_metadata_is_left_as_it_is(self):
        notes = [
            {"type": "dataset_pose", "resolved_pose": "user note"},
            {"frame": {"type": "world"}, "dataset_pose": "annotation"},
        ]
        request = self._request()
        for pose, note in zip(request["poses"], notes):
            pose["metadata"] = dict(note)

        legacy = to_legacy_shape(request)

        self.assertEqual([pose["metadata"] for pose in legacy["poses"]], notes)


class TestApiVersion(omni.kit.test.AsyncTestCase):
    async def test_26_9_and_later_speak_anchored_poses(self):
        self.assertTrue(speaks_anchored_poses("2.9.0 dev"))
        self.assertTrue(speaks_anchored_poses("2.10.1"))
        self.assertTrue(speaks_anchored_poses("3.0.0"))

    async def test_a_prefixed_version_is_read(self):
        self.assertTrue(speaks_anchored_poses("v2.9.0"))
        self.assertFalse(speaks_anchored_poses("v2.8.1"))

    async def test_older_or_unreadable_versions_do_not(self):
        self.assertFalse(speaks_anchored_poses("2.8.0 dev"))
        self.assertFalse(speaks_anchored_poses("2.7.3"))
        self.assertFalse(speaks_anchored_poses("unknown"))


class TestUnknownTcpOnTheWire(omni.kit.test.AsyncTestCase):
    """A pose that states no TCP goes back to a server of 26.8 without one."""

    def _published(self) -> dict:
        read = to_anchored_shape(_legacy_dataset())
        return to_legacy_request({"poses": read["poses"]})

    async def test_the_placeholder_is_not_written_as_the_tcp(self):
        for pose in self._published()["poses"]:
            self.assertNotIn("tcp", pose)
            self.assertNotIn(TCP_METADATA_KEY, pose.get("metadata") or {})

    async def test_the_marker_is_not_written_to_the_server(self):
        for pose in self._published()["poses"]:
            self.assertNotIn(UNKNOWN_TCP_KEY, pose.get("metadata") or {})

    async def test_a_marker_survives_a_server_of_26_9(self):
        raw = _anchored_dataset()
        raw["poses"][1]["metadata"] = {UNKNOWN_TCP_KEY: "true"}

        home = _parse(raw).poses[1]

        self.assertEqual(home.metadata[UNKNOWN_TCP_KEY], "true")
