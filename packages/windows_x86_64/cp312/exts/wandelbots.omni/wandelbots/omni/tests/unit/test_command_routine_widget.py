"""The Property window section of a command routine prim."""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.ui.schema.widgets.command_routine_widget import (
    property_display_name,
    property_order,
)
from wandelbots.omni.usd.command_routine_properties import (
    DEFAULT_TCP_VELOCITY_ATTRIBUTE,
    DESCRIPTION_ATTRIBUTE,
    MOTION_GROUP_RELATIONSHIP,
    NAMESPACE,
    PUBLISHED_REVISION_ATTRIBUTE,
    SCHEMA_VERSION_ATTRIBUTE,
)


class TestCommandRoutineSection(omni.kit.test.AsyncTestCase):
    async def test_the_properties_have_readable_names(self):
        self.assertEqual(
            "Format Version", property_display_name(SCHEMA_VERSION_ATTRIBUTE)
        )
        self.assertEqual(
            "Motion Group", property_display_name(MOTION_GROUP_RELATIONSHIP)
        )
        self.assertEqual(
            "Default TCP Velocity [mm/s]",
            property_display_name(DEFAULT_TCP_VELOCITY_ATTRIBUTE),
        )

    async def test_an_unknown_property_keeps_its_name_without_the_namespace(self):
        self.assertEqual(
            "future:thing", property_display_name(NAMESPACE + "future:thing")
        )

    async def test_the_description_comes_first_and_unknown_properties_last(self):
        names = [
            NAMESPACE + "future:thing",
            PUBLISHED_REVISION_ATTRIBUTE,
            MOTION_GROUP_RELATIONSHIP,
            DESCRIPTION_ATTRIBUTE,
        ]

        self.assertEqual(
            [
                DESCRIPTION_ATTRIBUTE,
                MOTION_GROUP_RELATIONSHIP,
                PUBLISHED_REVISION_ATTRIBUTE,
                NAMESPACE + "future:thing",
            ],
            sorted(names, key=property_order),
        )
