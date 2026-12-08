"""Turning what a user types into the signal a controller actually addresses.

A real controller answers with thousands of signals whose identifier and name are
unrelated strings: on a Yaskawa GP215, 10012#0003 is addressed as such and called
OUT#0003 in the documentation. A person types whichever is on the drawing, and the
command has to store the identifier either way.
"""

from __future__ import annotations

from dataclasses import dataclass

import omni.kit.test

from wandelbots.omni.ui.tool.command_routine_planner.commands import (
    match_ios,
    resolve_io,
)


@dataclass(frozen=True)
class _Signal:
    io: str
    name: str
    is_output: bool


_SIGNALS = [
    _Signal("10#0001", "IN#0001", False),
    _Signal("11#0002", "IN#0002", False),
    _Signal("10010#0001", "OUT#0001", True),
    _Signal("10011#0002", "OUT#0002", True),
    _Signal("10012#0003", "OUT#0003", True),
]


class TestMatchIos(omni.kit.test.AsyncTestCase):
    async def test_empty_search_offers_everything(self):
        self.assertEqual(len(match_ios(_SIGNALS, "", False)), 5)

    async def test_a_set_command_offers_only_outputs(self):
        matches = match_ios(_SIGNALS, "", True)
        self.assertEqual([entry.io for entry in matches], [s.io for s in _SIGNALS[2:]])

    async def test_search_hits_the_identifier(self):
        matches = match_ios(_SIGNALS, "10012#", True)
        self.assertEqual([entry.name for entry in matches], ["OUT#0003"])

    async def test_search_hits_the_name(self):
        # The name is the half a person is likely to have.
        matches = match_ios(_SIGNALS, "OUT#0002", True)
        self.assertEqual([entry.io for entry in matches], ["10011#0002"])

    async def test_search_ignores_case(self):
        self.assertEqual(len(match_ios(_SIGNALS, "out#", True)), 3)


class TestResolveIo(omni.kit.test.AsyncTestCase):
    async def test_a_name_resolves_to_its_identifier(self):
        entry = resolve_io(_SIGNALS, "OUT#0003", True)
        self.assertEqual(entry.io, "10012#0003")

    async def test_an_identifier_resolves_to_itself(self):
        entry = resolve_io(_SIGNALS, "10012#0003", True)
        self.assertEqual(entry.name, "OUT#0003")

    async def test_an_exact_hit_beats_a_partial_one(self):
        # "10#0001" is also a substring of nothing else here, but the exact rule is
        # what stops a full address being reinterpreted as somebody's name.
        entry = resolve_io(_SIGNALS, "10#0001", False)
        self.assertEqual(entry.name, "IN#0001")

    async def test_an_input_does_not_resolve_for_a_set_command(self):
        self.assertIsNone(resolve_io(_SIGNALS, "IN#0001", True))

    async def test_an_input_resolves_for_a_wait(self):
        entry = resolve_io(_SIGNALS, "IN#0001", False)
        self.assertEqual(entry.io, "10#0001")

    async def test_an_ambiguous_search_resolves_to_nothing(self):
        # Three signals still match, so the user has not picked one yet.
        self.assertIsNone(resolve_io(_SIGNALS, "OUT#", True))

    async def test_a_single_remaining_match_resolves(self):
        entry = resolve_io(_SIGNALS, "OUT#0001", True)
        self.assertEqual(entry.io, "10010#0001")

    async def test_an_unknown_signal_resolves_to_nothing(self):
        # It is then stored as typed: an offline cell must not block authoring.
        self.assertIsNone(resolve_io(_SIGNALS, "gripper_open", True))

    async def test_nothing_typed_resolves_to_nothing(self):
        self.assertIsNone(resolve_io(_SIGNALS, "   ", True))

    async def test_no_catalogue_resolves_to_nothing(self):
        self.assertIsNone(resolve_io([], "OUT#0003", True))
