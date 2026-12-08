"""Unit tests for the colour palette: it is the design system's simulation
theme, not a hand-kept copy of it."""

import re

import omni.kit.test
import omni.ui as ui
from wandelbots_design_tokens import THEMES, as_mapping

from wandelbots.omni.ui.colors import NOVAColor, hex_to_float_array

_HEX = re.compile(r"^#[0-9A-Fa-f]{6}([0-9A-Fa-f]{2})?$")
_SIMULATION = as_mapping(THEMES["simulation"])


class TestNovaColors(omni.kit.test.AsyncTestCase):
    async def test_every_member_is_a_colour_omni_ui_accepts(self):
        for member in NOVAColor:
            self.assertRegex(member.value, _HEX, member.name)
            self.assertEqual(4, len(hex_to_float_array(member.value)), member.name)
            ui.color(member.value)

    async def test_the_roles_follow_the_simulation_theme(self):
        expected = {
            NOVAColor.TEXT_PRIMARY: "zero-gravity.text.primary",
            NOVAColor.TEXT_SECONDARY: "zero-gravity.text.secondary",
            NOVAColor.PRIMARY_MAIN: "zero-gravity.primary.main",
            NOVAColor.PRIMARY_LIGHT: "zero-gravity.primary.light",
            NOVAColor.INFO_LIGHT: "zero-gravity.info.light",
            NOVAColor.WARNING_LIGHT: "zero-gravity.warning.light",
            NOVAColor.ERROR_MAIN: "zero-gravity.error.main",
            NOVAColor.LAYER_BASE: "zero-gravity.background.paper-elevation-1",
            NOVAColor.LAYER_DROPDOWN_BODY: "zero-gravity.background.default",
            NOVAColor.COLLAPSIBLE_SECTION_BODY: (
                "zero-gravity.background.paper-elevation-2"
            ),
            NOVAColor.TOOLTIP_FILL: "zero-gravity.components.tooltip.fill",
            NOVAColor.DIVIDER: "zero-gravity.divider",
        }
        for member, token in expected.items():
            self.assertEqual(_SIMULATION[token], member.value, member.name)

    async def test_the_joint_series_are_steps_of_the_design_system(self):
        expected = {
            NOVAColor.JOINT_SERIES_1: "colors.indigo.300",
            NOVAColor.JOINT_SERIES_2: "colors.orange.900",
            NOVAColor.JOINT_SERIES_3: "colors.purple.a400",
            NOVAColor.JOINT_SERIES_4: "colors.green.800",
            NOVAColor.JOINT_SERIES_5: "colors.blue.a700",
            NOVAColor.JOINT_SERIES_6: "colors.teal.400",
            NOVAColor.JOINT_SERIES_7: "colors.pink.600",
        }
        for member, token in expected.items():
            self.assertEqual(_SIMULATION[token], member.value, member.name)

    async def test_the_pressed_shades_are_opaque(self):
        # The simulation theme ships these transparent or unparseable and marks
        # them unused; a primary or danger button still needs a pressed shade.
        for member in (NOVAColor.PRIMARY_DARK, NOVAColor.ERROR_DARK):
            self.assertRegex(member.value, r"^#[0-9A-Fa-f]{6}$", member.name)
