"""The order motion-group sections are rendered in.

NOVA returns cells, controllers and motion groups in no particular order, and
connections the instance does not report are appended afterwards. Without a
sort, a row sits somewhere else after every rebuild - which is exactly when
someone is clicking Connect down the list.
"""

import omni.kit.test

from wandelbots.omni.instances.models import NOVAControllerData, NOVAMotionGroupData
from wandelbots.omni.ui.instances.articulations.assigned_articulations import (
    sorted_motion_groups,
)
from wandelbots.omni.ui.instances.articulations.motion_group_section import (
    event_targets_motion_group,
)


def _pair(cell: str, controller: str, motion_group: str):
    return (
        NOVAControllerData(name=controller, cell_name=cell, motion_groups=[]),
        NOVAMotionGroupData(name=motion_group, motion_group_model_name="model"),
    )


def _names(groups):
    return [(c.cell_name, c.name, m.name) for c, m in groups]


class TestSortedMotionGroups(omni.kit.test.AsyncTestCase):
    async def test_sorts_by_cell_then_controller_then_motion_group(self):
        groups = [
            _pair("cell2", "ur10e", "0@ur10e"),
            _pair("cell1", "ur5e", "0@ur5e"),
            _pair("cell1", "abb", "0@abb"),
        ]

        self.assertEqual(
            [
                ("cell1", "abb", "0@abb"),
                ("cell1", "ur5e", "0@ur5e"),
                ("cell2", "ur10e", "0@ur10e"),
            ],
            _names(sorted_motion_groups(groups)),
        )

    async def test_digits_sort_as_numbers(self):
        """NOVA indexes motion groups in the name, so a string sort would put
        10 between 1 and 2."""
        groups = [
            _pair("cell", "ctrl", "10@ur10e"),
            _pair("cell", "ctrl", "2@ur10e"),
            _pair("cell", "ctrl", "1@ur10e"),
        ]

        self.assertEqual(
            ["1@ur10e", "2@ur10e", "10@ur10e"],
            [name for _, _, name in _names(sorted_motion_groups(groups))],
        )

    async def test_the_order_does_not_depend_on_the_input_order(self):
        """The same set has to render the same way every rebuild."""
        groups = [
            _pair("cell", "b", "0@b"),
            _pair("cell", "a", "1@a"),
            _pair("cell", "a", "0@a"),
        ]

        self.assertEqual(
            _names(sorted_motion_groups(groups)),
            _names(sorted_motion_groups(list(reversed(groups)))),
        )

    async def test_case_is_ignored(self):
        groups = [_pair("cell", "Zeta", "0@z"), _pair("cell", "alpha", "0@a")]

        self.assertEqual(
            ["alpha", "Zeta"],
            [name for _, name, _ in _names(sorted_motion_groups(groups))],
        )

    async def test_missing_names_do_not_raise(self):
        """A connection the instance does not report can carry empty names."""
        groups = [_pair("", "", ""), _pair("cell", "ctrl", "0@ur10e")]

        self.assertEqual(2, len(sorted_motion_groups(groups)))

    async def test_an_empty_list_stays_empty(self):
        self.assertEqual([], sorted_motion_groups([]))


class TestConnectionEventRouting(omni.kit.test.AsyncTestCase):
    """Which section a connection event belongs to.

    Routing on the motion-group name alone rebuilds every same-named row on the
    instance, so connecting one controller redraws the siblings it was supposed
    to leave standing.
    """

    def _payload(self, **overrides):
        payload = {
            "host": "http://nova",
            "cell": "cell1",
            "controller": "ctrl",
            "motion_group": "0@ur10e",
            "prim_path": "/World/robot",
            "action": "connected",
        }
        payload.update(overrides)
        return payload

    def _targets(self, payload, **overrides):
        identity = {
            "host": "http://nova",
            "cell": "cell1",
            "controller": "ctrl",
            "motion_group": "0@ur10e",
        }
        identity.update(overrides)
        return event_targets_motion_group(payload, **identity)

    async def test_its_own_connection_matches(self):
        self.assertTrue(self._targets(self._payload()))

    async def test_the_same_name_in_another_cell_does_not_match(self):
        """Two cells can each hold a controller with a 0@ur10e."""
        self.assertFalse(self._targets(self._payload(cell="cell2")))

    async def test_the_same_name_on_another_controller_does_not_match(self):
        self.assertFalse(self._targets(self._payload(controller="other")))

    async def test_another_host_does_not_match(self):
        self.assertFalse(self._targets(self._payload(host="http://other")))

    async def test_another_motion_group_does_not_match(self):
        self.assertFalse(self._targets(self._payload(motion_group="1@ur10e")))

    async def test_a_payload_without_the_fields_does_not_match(self):
        self.assertFalse(self._targets({}))
