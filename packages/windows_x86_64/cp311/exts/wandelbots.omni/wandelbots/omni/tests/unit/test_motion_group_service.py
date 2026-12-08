"""Tests for the motion group service's scene queries."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import patch

import omni.kit.test

from wandelbots.omni.manipulators.motion_group_service import MotionGroupService

_SERVICE = "wandelbots.omni.manipulators.motion_group_service"


def _configuration(is_connectable: bool):
    return SimpleNamespace(
        motion_stream_configuration=SimpleNamespace(is_connectable=is_connectable)
    )


class TestConnectableMotionGroups(omni.kit.test.AsyncTestCase):
    async def test_only_motion_groups_assigned_to_a_controller_are_listed(self):
        configurations = {
            "/World/assigned": _configuration(True),
            "/World/unassigned": _configuration(False),
            "/World/stale_api": None,
        }
        service = MotionGroupService()

        with (
            patch(
                f"{_SERVICE}.get_scene_motion_group_prim_paths",
                return_value=list(configurations),
            ),
            patch.object(
                service,
                "get_motion_group_configuration",
                side_effect=lambda prim_path: configurations[prim_path],
            ),
        ):
            self.assertEqual(
                service.get_connectable_motion_group_prim_paths(), ["/World/assigned"]
            )
