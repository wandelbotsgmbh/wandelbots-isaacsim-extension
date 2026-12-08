"""Pure helpers for overlay commands: the one-line summary and the signal lookup.

Kept apart from the dialog so the list rows and the tests use them without a widget.
"""

from __future__ import annotations

from wandelbots.omni.io import IOEntry


def summarize_command(command_type: str, config: dict) -> str:
    """One line describing a command, so a list of five waits is not five same rows."""
    if command_type == "wait_for_time":
        return f"{config.get('duration_ms', 0)} ms"
    if command_type == "marker":
        return str(config.get("name", ""))

    io_name = str(config.get("io", "")) or "(no I/O)"
    value = _format_value(config.get("value"))
    if command_type == "set_io":
        return f"{io_name} = {value}"

    comparator = config.get("comparator", "COMPARATOR_EQUALS")
    symbol = _COMPARATOR_SYMBOLS.get(comparator, "==")
    summary = f"{io_name} {symbol} {value}"
    timeout = config.get("timeout_ms")
    if timeout:
        summary = f"{summary}, {timeout} ms"
    return summary


#: The commands that read or write a signal.
IO_COMMANDS = frozenset({"set_io", "wait_for_io", "pause_on_io"})

#: The commands that wait for a signal, as long as it takes.
SIGNAL_WAITS = frozenset({"wait_for_io", "pause_on_io"})


def fixed_wait_seconds(commands: list[tuple[str, dict]]) -> float:
    """Seconds the *commands* wait for a set time; the trajectory does not hold them."""
    return (
        sum(
            int(config.get("duration_ms") or 0)
            for command_type, config in commands
            if command_type == "wait_for_time"
        )
        / 1000.0
    )


def command_note(command_type: str, config: dict) -> str:
    """The note of an I/O command as its row shows it; empty for none or another command."""
    if command_type not in IO_COMMANDS:
        return ""
    return str(config.get("intent") or "").strip()


_COMPARATOR_SYMBOLS = {
    "COMPARATOR_EQUALS": "==",
    "COMPARATOR_NOT_EQUALS": "!=",
    "COMPARATOR_GREATER": ">",
    "COMPARATOR_GREATER_EQUAL": ">=",
    "COMPARATOR_LESS": "<",
    "COMPARATOR_LESS_EQUAL": "<=",
}


def _format_value(value: object) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def match_ios(entries: list[IOEntry], typed: str, outputs_only: bool) -> list[IOEntry]:
    """The signals worth offering for what has been typed so far.

    Both the identifier and the name are searched: on a real controller they are
    unrelated strings (10012#0003 is documented as OUT#0003) and a person has
    whichever one is on the drawing.
    """
    needle = str(typed or "").strip().lower()
    matches = []
    for entry in entries:
        if outputs_only and not entry.is_output:
            continue
        if (
            needle
            and needle not in entry.io.lower()
            and needle not in entry.name.lower()
        ):
            continue
        matches.append(entry)
    return matches


def resolve_io(
    entries: list[IOEntry], typed: str, outputs_only: bool
) -> IOEntry | None:
    """The one signal the typed text stands for, or None if it stands for none.

    Exact beats partial and identifier beats name, so a full address is never
    reinterpreted as somebody else's name. A single remaining match resolves too.
    """
    needle = str(typed or "").strip().lower()
    if not needle or not entries:
        return None
    candidates = [
        entry for entry in entries if not (outputs_only and not entry.is_output)
    ]
    for entry in candidates:
        if entry.io.lower() == needle:
            return entry
    for entry in candidates:
        if entry.name.lower() == needle:
            return entry
    matches = match_ios(entries, typed, outputs_only)
    return matches[0] if len(matches) == 1 else None
