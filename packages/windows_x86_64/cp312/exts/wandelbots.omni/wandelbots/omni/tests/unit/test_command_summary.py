"""The one-line summary a command row shows instead of its parameters.

The row has to identify a command without being opened, and the identifying part has
to come first: the summary is cut at the column edge in a narrow panel.
"""

from __future__ import annotations

import omni.kit.test

from wandelbots.omni.ui.tool.command_routine_planner.commands import (
    command_note,
    fixed_wait_seconds,
    summarize_command,
)


class TestFixedWaitSeconds(omni.kit.test.AsyncTestCase):
    async def test_the_waits_for_a_set_time_add_up(self):
        commands = [
            ("motion_command", {}),
            ("wait_for_time", {"duration_ms": 500}),
            ("set_io", {"io": "grip", "value": True}),
            ("wait_for_time", {"duration_ms": 1250}),
        ]
        self.assertAlmostEqual(1.75, fixed_wait_seconds(commands))

    async def test_a_wait_for_a_signal_adds_nothing(self):
        commands = [("wait_for_io", {"io": "part", "timeout_ms": 2000})]
        self.assertAlmostEqual(0.0, fixed_wait_seconds(commands))


class TestCommandNote(omni.kit.test.AsyncTestCase):
    async def test_an_io_command_shows_its_note(self):
        note = command_note("set_io", {"io": "grip", "intent": " close the gripper "})
        self.assertEqual("close the gripper", note)

    async def test_an_io_command_without_a_note_shows_none(self):
        self.assertEqual("", command_note("wait_for_io", {"io": "part_present"}))

    async def test_another_command_shows_no_note(self):
        self.assertEqual("", command_note("marker", {"name": "m", "intent": "why"}))


class TestSummarizeCommand(omni.kit.test.AsyncTestCase):
    async def test_set_io_shows_signal_and_value(self):
        summary = summarize_command("set_io", {"io": "digital_out[0]", "value": True})
        self.assertEqual(summary, "digital_out[0] = true")

    async def test_booleans_read_as_words_not_python_literals(self):
        summary = summarize_command("set_io", {"io": "grip", "value": False})
        self.assertEqual(summary, "grip = false")

    async def test_signal_name_comes_first(self):
        # It is what survives when the column cuts the text off.
        summary = summarize_command("wait_for_io", {"io": "part_present", "value": 1})
        self.assertTrue(summary.startswith("part_present"))

    async def test_comparator_is_shown_as_a_symbol(self):
        summary = summarize_command(
            "wait_for_io",
            {"io": "level", "value": 3, "comparator": "COMPARATOR_GREATER_EQUAL"},
        )
        self.assertEqual(summary, "level >= 3")

    async def test_timeout_is_appended_when_set(self):
        summary = summarize_command(
            "wait_for_io",
            {"io": "part_present", "value": True, "timeout_ms": 2000},
        )
        self.assertEqual(summary, "part_present == true, 2000 ms")

    async def test_timeout_is_omitted_when_unset(self):
        summary = summarize_command(
            "wait_for_io", {"io": "part_present", "value": True, "timeout_ms": None}
        )
        self.assertEqual(summary, "part_present == true")

    async def test_pause_on_io_reads_like_a_condition(self):
        summary = summarize_command(
            "pause_on_io",
            {"io": "estop", "value": True, "comparator": "COMPARATOR_NOT_EQUALS"},
        )
        self.assertEqual(summary, "estop != true")

    async def test_wait_for_time_carries_its_unit(self):
        self.assertEqual(
            summarize_command("wait_for_time", {"duration_ms": 500}), "500 ms"
        )

    async def test_marker_shows_its_name(self):
        self.assertEqual(
            summarize_command("marker", {"name": "handshake_done"}), "handshake_done"
        )

    async def test_missing_signal_is_named_rather_than_left_blank(self):
        # An empty row would look like a rendering fault instead of a command that
        # still needs filling in.
        summary = summarize_command("set_io", {"value": True})
        self.assertEqual(summary, "(no I/O) = true")
