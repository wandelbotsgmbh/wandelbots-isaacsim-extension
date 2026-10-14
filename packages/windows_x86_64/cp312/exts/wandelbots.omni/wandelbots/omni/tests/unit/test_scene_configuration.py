"""Unit tests for reading an uploaded scene configuration."""

import omni.kit.test
from fastapi import HTTPException

from wandelbots.omni.router.v2.stage.base import read_scene_configuration

ROBOT = b"""
robots:
  ur:
    configuration:
      name: ur
      prim_path: /World/ur10e
      motion_stream_configuration:
        host: 172.30.1.136
        cell: cell
        motion_group: 0@ur10e
        controller: ur10e
        secure_connection: false
scene:
  uri: omniverse://localhost/scene.usd
"""


class TestReadSceneConfiguration(omni.kit.test.AsyncTestCase):
    def assert_status(self, content: bytes, status_code: int) -> None:
        with self.assertRaises(HTTPException) as raised:
            read_scene_configuration(content)
        self.assertEqual(raised.exception.status_code, status_code)

    async def test_reads_scene_uri_and_robots(self):
        uri, configurations = read_scene_configuration(ROBOT)

        self.assertEqual(uri, "omniverse://localhost/scene.usd")
        self.assertEqual(
            [configuration.prim_path for configuration in configurations],
            ["/World/ur10e"],
        )

    async def test_keys_without_a_value_count_as_empty(self):
        self.assertEqual(read_scene_configuration(b"scene:\nrobots:\n"), (None, []))

    async def test_text_that_is_not_yaml_is_a_bad_request(self):
        self.assert_status(b"robots: [", 400)
        self.assert_status(b"\xff\xfe", 400)

    async def test_wrong_top_level_shape_is_unprocessable(self):
        self.assert_status(b"", 422)
        self.assert_status(b"- robots\n", 422)

    async def test_wrong_scene_shape_is_unprocessable(self):
        self.assert_status(b"scene: []\n", 422)
        self.assert_status(b"scene:\n  uri: 5\n", 422)

    async def test_wrong_robot_shape_is_unprocessable(self):
        self.assert_status(b"robots: []\n", 422)
        self.assert_status(b"robots:\n  ur: []\n", 422)
        self.assert_status(b"robots:\n  ur:\n    configuration:\n", 422)
