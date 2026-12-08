"""Joint targets for every physics step, from NOVA's two motion streams.

StatePlayback follows the state stream. NOVA moves the robot on its own clock,
so the samples are placed by NOVA's time stamps and played back on a clock that
advances with simulated time and is kept on the wall clock.

CommandPlayback follows the external joint stream. There NOVA's controller
moves on one cycle per reply, so simulated time is its clock: command k belongs
to simulated time k * cycle and nothing has to be measured.

Both return the position the joints should have at the end of the coming
physics step and the velocity that takes them there. A position drive that gets
both follows without lag and without a torque pulse per sample.
"""

import math
import threading
from collections import deque
from collections.abc import Sequence
from typing import NamedTuple

# Two clocks drift apart slowly, so the fastest message of the last seconds is
# still a good measure of their offset.
_OFFSET_WINDOW_S = 10.0

# Long enough to average out frames that start late or early, short enough to
# follow a frame rate that drifts.
_RATIO_WINDOW_S = 1.0
# A frame this many times longer than the middle one is a hitch, not the pace.
# Wide on purpose: with vertical sync, frames of one and of two display
# intervals take turns, and both belong to the pace.
_HITCH_FACTOR = 3.0
# The frame rate has changed when the newest frames are all this much longer
# than the long frames before them, or this much shorter than the short ones.
_NEW_FRAME_RATE_FACTOR = 1.25
_FRAMES_FOR_NEW_FRAME_RATE = 3
_FRAMES_TO_MEASURE = 3

# Frames start a few milliseconds early or late, and with variable time
# stepping the steps of a frame end up to one step short of the wall clock.
# Playback inside this distance from the wall clock is on time.
_ON_TIME_TOLERANCE_S = 0.012
_GENTLE_CORRECTION_S = 1.0
_QUICK_CORRECTION_S = 0.15
# Catching up after a hitch stays a motion instead of a jump.
_MAX_RATE_FACTOR = 3.0
# Beyond this the stream has stalled and the target holds.
_MAX_EXTRAPOLATION_S = 0.03
# Further off than this, playback starts over on the newest state.
_RESTART_ERROR_S = 1.0
# Playback never runs further ahead of the wall clock than this, whatever the
# pace says: a pace measured on slow frames is wrong for the quick ones after.
_MAX_AHEAD_S = 0.024
# A sample this close to the one before replaces it: two messages read back
# to back say nothing about the robot's speed. Half of what the fastest
# streams leave between two samples.
_MIN_SAMPLE_GAP_S = 0.0005
# This many samples in a row older than the newest mean the sender's clock was
# set back.
_OLDER_SAMPLES_TO_START_OVER = 3
# Between two samples a moving joint changes its speed by less than this share.
_MAX_SPEED_CHANGE = 0.5
# A joint that covers the way to a sample faster than this many times its top
# speed, the limit it was given or the fastest it was seen at, did not move
# there: the robot was set to a new pose. Guessing ahead from such a sample
# would carry the target past where the robot went.
_JUMP_SPEED_FACTOR = 1.5
# Playback may guess this far ahead of the newest sample: two samples of an
# 8 ms stream. A stream whose newest sample was older than that lately,
# because it is coarse, drops messages or arrives in bursts, is played later
# by the difference. A guess further ahead goes wrong where the robot starts
# to brake, and the correction is a jolt.
_GUESS_AHEAD_S = 0.016
_STALENESS_WINDOW_S = 2.0
# Playback is never played later than this. A sample that much older is a
# stall, and following it would lag long after.
_MAX_STREAM_LATENCY_S = 0.04

# Commands NOVA is asked for beyond the steps of one frame, so a late answer
# does not leave a step without its command.
_SPARE_STEPS = 1.0
_BURST_WINDOW_FRAMES = 120
_DEFAULT_STEP_S = 1.0 / 60.0
# Sums of steps and of cycles that stand for the same time differ by rounding.
_TIME_TOLERANCE_S = 1e-9

# NOVA's command stream stands still for about 0.2 s now and then. A physics
# step waits this long in all for the commands of its streams, so that
# simulated time does not run ahead of NOVA's clock, but not longer: NOVA may
# be gone.
MAX_WAIT_FOR_COMMAND_S = 0.3
# All waiting comes off one allowance, enough for a few of NOVA's pauses in a
# row. Each rendered frame earns one physics step back, so a NOVA that is slow
# all the time can at most halve Kit's frame rate.
MAX_WAIT_ALLOWANCE_S = 1.0

JointTargets = tuple[list[float], list[float]]


class _RecentExtreme:
    """The most extreme value of the last seconds. A subclass says which of
    two values that is."""

    def __init__(self, window_s: float) -> None:
        self._window_s = window_s
        # The extreme first, then the values that take over when it gets too
        # old.
        self._candidates: deque[tuple[float, float]] = deque()

    def _is_as_extreme(self, value: float, other: float) -> bool:
        raise NotImplementedError

    def update(self, now_s: float, value: float) -> None:
        while self._candidates and self._is_as_extreme(value, self._candidates[-1][1]):
            self._candidates.pop()
        self._candidates.append((now_s, value))
        while self._candidates[0][0] < now_s - self._window_s:
            self._candidates.popleft()

    def value(self, default: float) -> float:
        if not self._candidates:
            return default
        return self._candidates[0][1]


class _RecentMinimum(_RecentExtreme):
    def _is_as_extreme(self, value: float, other: float) -> bool:
        return value <= other


class _RecentMaximum(_RecentExtreme):
    def _is_as_extreme(self, value: float, other: float) -> bool:
        return value >= other


class RemoteClockOffset:
    """Local time minus remote time, taken from the fastest recent messages.

    A message can be late by its travel time but never early, so the smallest
    difference seen is the closest to the truth.
    """

    def __init__(self) -> None:
        self._differences = _RecentMinimum(_OFFSET_WINDOW_S)

    def update(self, remote_s: float, arrival_s: float) -> None:
        self._differences.update(arrival_s, arrival_s - remote_s)

    @property
    def value_s(self) -> float:
        return self._differences.value(default=0.0)


class SimulationPace:
    """Wall seconds per simulated second, measured over the last frames.

    1 when the simulation keeps real time, 2 when a fixed 1/60 s step runs at
    30 frames per second. A hitch is left out, so it does not bend the ratio.

    The pace is a fact about the application, so one instance serves every
    stream: note_step is called once before each physics step, with a number
    that changes with every rendered frame.
    """

    def __init__(self) -> None:
        self._frames: deque[tuple[float, float]] = deque()
        self._wall_s = 0.0
        self._frame: int | None = None
        self._frame_now_s = 0.0
        self._frame_simulated_s = 0.0
        self._wall_per_simulated_s = 1.0
        self._usual_frame_s = 0.0
        self._is_measured = False

    @property
    def wall_per_simulated_s(self) -> float:
        return self._wall_per_simulated_s

    @property
    def usual_frame_s(self) -> float:
        """The length of the middle one of the last frames."""
        return self._usual_frame_s

    @property
    def is_measured(self) -> bool:
        """False until enough frames were seen; the pace is a guess then."""
        return self._is_measured

    def note_step(self, step_s: float, now_s: float, frame: int) -> None:
        if frame != self._frame:
            if self._frame is not None:
                self.add_frame(now_s - self._frame_now_s, self._frame_simulated_s)
            self._frame = frame
            self._frame_now_s = now_s
            self._frame_simulated_s = 0.0
        self._frame_simulated_s += step_s

    def add_frame(self, wall_s: float, simulated_s: float) -> None:
        self._frames.append((wall_s, simulated_s))
        self._wall_s += wall_s
        while self._wall_s > _RATIO_WINDOW_S and len(self._frames) > _FRAMES_TO_MEASURE:
            self._wall_s -= self._frames.popleft()[0]
        if len(self._frames) < _FRAMES_TO_MEASURE:
            return
        if self._frame_rate_changed():
            self._keep_newest_frames()
        self._usual_frame_s = self._middle_frame_s()
        slope = _wall_per_simulated_second(
            self._frames_without_hitches(self._usual_frame_s)
        )
        if slope is not None:
            self._wall_per_simulated_s = slope
            self._is_measured = True

    def _frame_rate_changed(self) -> bool:
        lengths = [frame[0] for frame in self._frames]
        newest = lengths[-_FRAMES_FOR_NEW_FRAME_RATE:]
        earlier = sorted(lengths[:-_FRAMES_FOR_NEW_FRAME_RATE])
        if len(earlier) < _FRAMES_FOR_NEW_FRAME_RATE:
            return False
        # The tenth shortest and tenth longest in a hundred, so that neither a
        # hitch nor one quick frame among the earlier ones sets the bar.
        short_s = earlier[len(earlier) // 10]
        long_s = earlier[(9 * len(earlier)) // 10]
        return (
            min(newest) > long_s * _NEW_FRAME_RATE_FACTOR
            or max(newest) < short_s / _NEW_FRAME_RATE_FACTOR
        )

    def _keep_newest_frames(self) -> None:
        newest = list(self._frames)[-_FRAMES_FOR_NEW_FRAME_RATE:]
        self._frames = deque(newest)
        self._wall_s = sum(frame[0] for frame in newest)

    def _middle_frame_s(self) -> float:
        lengths = sorted(frame[0] for frame in self._frames)
        return lengths[len(lengths) // 2]

    def _frames_without_hitches(
        self, usual_frame_s: float
    ) -> list[tuple[float, float]]:
        longest_s = usual_frame_s * _HITCH_FACTOR
        return [frame for frame in self._frames if frame[0] <= longest_s]


def _wall_per_simulated_second(frames: list[tuple[float, float]]) -> float | None:
    """Slope of wall time over simulated time, both counted up over the frames.

    A fitted line is disturbed far less than end minus start by frames that
    start late and by steps that do not divide a frame evenly.
    """
    simulated_s = wall_s = 0.0
    points = [(0.0, 0.0)]
    for frame_wall_s, frame_simulated_s in frames:
        wall_s += frame_wall_s
        simulated_s += frame_simulated_s
        points.append((simulated_s, wall_s))
    mean_simulated_s = sum(point[0] for point in points) / len(points)
    mean_wall_s = sum(point[1] for point in points) / len(points)
    spread = sum((point[0] - mean_simulated_s) ** 2 for point in points)
    if spread <= 0.0:
        return None
    return (
        sum(
            (point[0] - mean_simulated_s) * (point[1] - mean_wall_s) for point in points
        )
        / spread
    )


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _blend(start: Sequence[float], end: Sequence[float], share: float) -> list[float]:
    return [
        start_value + (end_value - start_value) * share
        for start_value, end_value in zip(start, end)
    ]


def _correction_factor(error_s: float, usual_frame_s: float) -> float:
    """How much faster or slower than the pace playback runs to get back on time."""
    late_s = max(abs(error_s) - _ON_TIME_TOLERANCE_S, 0.0)
    on_time_s = abs(error_s) - late_s
    # The rate holds for a whole frame, so correcting within less than two
    # frames would overshoot.
    quick_s = max(_QUICK_CORRECTION_S, 2.0 * usual_frame_s)
    change = on_time_s / _GENTLE_CORRECTION_S + late_s / quick_s
    return _clamp(
        1.0 + math.copysign(change, error_s), 1.0 / _MAX_RATE_FACTOR, _MAX_RATE_FACTOR
    )


class _Sample(NamedTuple):
    time_s: float
    positions: tuple[float, ...]
    # Per joint: False when it reached the sample in a jump, or when that
    # cannot be told yet. Playback does not guess ahead for such a joint.
    moved_there: tuple[bool, ...] = ()


def _speeds(start: _Sample, end: _Sample) -> list[float]:
    seconds = end.time_s - start.time_s
    return [
        (later - earlier) / seconds
        for earlier, later in zip(start.positions, end.positions)
    ]


def _kept_its_speed(earlier: float, later: float) -> bool:
    return abs(later - earlier) <= _MAX_SPEED_CHANGE * max(abs(later), abs(earlier))


def _velocities(
    positions: list[float], previous: list[float] | None, step_s: float
) -> list[float]:
    if previous is None:
        return [0.0] * len(positions)
    return [(new - old) / step_s for new, old in zip(positions, previous)]


class StatePlayback:
    """Plays time-stamped joint samples back, one physics step at a time.

    add_sample may be called from the thread that reads the stream. advance is
    called before every physics step, after the pace has noted that step, with
    a number that changes with every rendered frame, so several steps run in
    one frame are spread over the time since the frame before.

    The playback position moves with simulated time, at the simulation's pace,
    so the targets are as smooth as the samples. Where the last frame ended
    against the wall clock only nudges that rate: gently while playback is on
    time, quickly once it is not.

    *speed_limits* are the fastest the joints go, in the units of the samples,
    as far as that is known. With them the start of the first motion is told
    from a jump at once, not only after the joints have been seen moving.
    """

    def __init__(self, speed_limits: Sequence[float] = ()) -> None:
        self._lock = threading.Lock()
        self._offset = RemoteClockOffset()
        self._staleness = _RecentMaximum(_STALENESS_WINDOW_S)
        self._samples: deque[_Sample] = deque()
        self._speed_limits = list(speed_limits)
        self._top_speeds = list(self._speed_limits)
        self._older_sample_count = 0
        self._forget_position()

    def restart(self) -> None:
        """Start over on the newest state with the next step."""
        with self._lock:
            self._forget_position()

    def _forget_position(self) -> None:
        self._position_s: float | None = None
        self._rate = 1.0
        self._frame: int | None = None
        self._frame_wanted_s = 0.0
        self._previous_positions: list[float] | None = None
        self._target_held = False

    def add_sample(
        self, remote_time_s: float, positions: Sequence[float], arrival_s: float
    ) -> None:
        """*remote_time_s* is the sender's time stamp, or *arrival_s* again when it sends none."""
        with self._lock:
            if self._samples and not self._make_room(remote_time_s, arrival_s):
                return
            self._older_sample_count = 0
            self._offset.update(remote_time_s, arrival_s)
            sample = _Sample(remote_time_s, tuple(positions))
            self._samples.append(sample._replace(moved_there=self._moved_to(sample)))
            self._drop_unreachable_samples(remote_time_s)

    def _moved_to(self, sample: _Sample) -> tuple[bool, ...]:
        """Which joints can have moved to *sample*, see _Sample.moved_there.

        Learns each joint's top speed on the way, from motion that keeps its
        speed.
        """
        if len(self._samples) < 2:
            return (False,) * len(sample.positions)
        earlier = _speeds(self._samples[-2], self._samples[-1])
        speeds = _speeds(self._samples[-1], sample)
        if len(self._top_speeds) != len(speeds):
            # No limits were given, or not for these joints.
            self._top_speeds = [0.0] * len(speeds)
        return tuple(
            self._joint_moved(joint, before, speed)
            for joint, (before, speed) in enumerate(zip(earlier, speeds))
        )

    def _joint_moved(self, joint: int, speed_before: float, speed: float) -> bool:
        if not _kept_its_speed(speed_before, speed):
            return abs(speed) <= _JUMP_SPEED_FACTOR * self._top_speeds[joint]
        self._top_speeds[joint] = max(self._top_speeds[joint], abs(speed))
        return True

    def _make_room(self, remote_time_s: float, arrival_s: float) -> bool:
        """False for a sample that is to be ignored: not newer than the newest one."""
        gap_s = remote_time_s - self._samples[-1].time_s
        if gap_s <= 0.0:
            # The same time stamp again is a state sent twice, not a clock
            # that was set back.
            if gap_s < 0.0:
                self._older_sample_count += 1
            if self._older_sample_count < _OLDER_SAMPLES_TO_START_OVER:
                return False
            self._forget_samples()
        elif gap_s < _MIN_SAMPLE_GAP_S:
            self._samples.pop()
        else:
            self._note_staleness(arrival_s, gap_s)
        return True

    def _forget_samples(self) -> None:
        """The sender's clock was set back, so its earlier time stamps no
        longer say when. Waiting until it passes them again would freeze the
        robot for that long."""
        self._samples.clear()
        self._top_speeds = list(self._speed_limits)
        self._offset = RemoteClockOffset()
        self._staleness = _RecentMaximum(_STALENESS_WINDOW_S)
        self._forget_position()

    def _drop_unreachable_samples(self, newest_s: float) -> None:
        # Nothing reads the samples while the simulation stands, and playback
        # starts over rather than reaching this far back.
        while (
            len(self._samples) > 2
            and self._samples[1].time_s < newest_s - 2.0 * _RESTART_ERROR_S
        ):
            self._samples.popleft()

    def advance(
        self, step_s: float, now_s: float, frame: int, pace: SimulationPace
    ) -> JointTargets | None:
        """Targets for the end of the coming step, or None before the first sample."""
        with self._lock:
            if not self._samples:
                return None
            position_s, jumped = self._advance_position(step_s, now_s, frame, pace)
            # A target that was held while the stream stalled leaves for the
            # newest state in one step: a jump too, not a speed.
            jumped = jumped or self._target_held
            self._target_held = self._stream_stalled(position_s, now_s)
            positions = self._positions_at(position_s)
            # Inside the lock: the stream's thread forgets the previous
            # positions when it starts over.
            previous = None if jumped else self._previous_positions
            self._previous_positions = positions
        return positions, _velocities(positions, previous, step_s)

    def _advance_position(
        self, step_s: float, now_s: float, frame: int, pace: SimulationPace
    ) -> tuple[float, bool]:
        """The playback position after the coming step, and whether it jumped there."""
        wanted_s = now_s - self._offset.value_s - self._stream_latency_s(now_s)
        position_s = self._position_s
        if position_s is None or abs(wanted_s - position_s) > _RESTART_ERROR_S:
            self._start_frame(wanted_s, frame)
            self._position_s = wanted_s
            return wanted_s, True
        jumped = False
        if frame != self._frame:
            jumped = self._close_frame(pace, position_s)
            self._start_frame(wanted_s, frame)
        if jumped:
            position_s = wanted_s
        else:
            moved_s = position_s + self._rate * step_s
            position_s = max(position_s, min(moved_s, wanted_s + _MAX_AHEAD_S))
        self._position_s = position_s
        return position_s, jumped

    def _stream_latency_s(self, now_s: float) -> float:
        """How much later than the wall clock to play. Notes the newest
        sample's age on the way."""
        self._note_staleness(now_s, self._newest_age_s(now_s))
        stalest_s = self._staleness.value(default=0.0)
        return _clamp(stalest_s - _GUESS_AHEAD_S, 0.0, _MAX_STREAM_LATENCY_S)

    def _newest_age_s(self, now_s: float) -> float:
        return now_s - self._offset.value_s - self._samples[-1].time_s

    def _stream_stalled(self, position_s: float, now_s: float) -> bool:
        """Whether the target stands because no sample has come for too long.

        Playback that only runs ahead of a stream on time is not stalled: the
        next sample moves its target on.
        """
        beyond_s = position_s - self._samples[-1].time_s
        return min(beyond_s, self._newest_age_s(now_s)) > _MAX_EXTRAPOLATION_S

    def _note_staleness(self, now_s: float, stale_s: float) -> None:
        """How long playback has to do with a sample as its newest: the time
        to the next one by the sender's clock, and its age when a step needs
        it. The second also counts messages that arrive late."""
        if stale_s < _RESTART_ERROR_S:
            self._staleness.update(now_s, stale_s)

    def _start_frame(self, wanted_s: float, frame: int) -> None:
        self._frame = frame
        self._frame_wanted_s = wanted_s

    def _close_frame(self, pace: SimulationPace, position_s: float) -> bool:
        """Set the rate for the new frame from where the last one ended.

        True while the pace is not measured yet: the rate is a guess then, so
        the position follows the wall clock frame by frame instead.
        """
        error_s = self._frame_wanted_s - position_s
        self._rate = pace.wall_per_simulated_s * _correction_factor(
            error_s, pace.usual_frame_s
        )
        return not pace.is_measured

    def _positions_at(self, time_s: float) -> list[float]:
        samples = self._samples
        while len(samples) > 2 and samples[1].time_s <= time_s:
            samples.popleft()
        if len(samples) == 1:
            return list(samples[0].positions)
        start, end = samples[0], samples[1]
        ahead_s = min(time_s - end.time_s, _MAX_EXTRAPOLATION_S)
        share = max(1.0 + ahead_s / (end.time_s - start.time_s), 0.0)
        positions = _blend(start.positions, end.positions, share)
        if time_s <= end.time_s:
            return positions
        return [
            guess if moved else newest
            for guess, newest, moved in zip(positions, end.positions, end.moved_there)
        ]


class CommandPlayback:
    """Plays NOVA's cycle-by-cycle joint commands back on simulated time.

    add_command may be called from the thread that talks to NOVA. That thread
    answers NOVA only while wants_command is true, because every answer makes
    NOVA send the next command: keeping the commands just the lead ahead of the
    simulation keeps NOVA's clock on simulated time. When NOVA falls behind,
    wait_for_step keeps simulated time from running ahead of it.
    """

    def __init__(self, cycle_s: float) -> None:
        if cycle_s <= 0.0:
            raise ValueError(
                f"A controller cycle must be longer than 0 s, got {cycle_s} s"
            )
        self._cycle_s = cycle_s
        self._lock = threading.Lock()
        self._commands_changed = threading.Condition(self._lock)
        self._forget_commands()

    def restart(self) -> None:
        """Forget all commands: NOVA starts counting cycles anew after a connect."""
        with self._commands_changed:
            self._forget_commands()
            self._commands_changed.notify_all()

    def _forget_commands(self) -> None:
        self._commands: deque[tuple[float, ...]] = deque()
        self._first_index = 0
        self._playhead_s = 0.0
        self._step_s = _DEFAULT_STEP_S
        self._frame: int | None = None
        self._frame_steps = 0
        self._bursts: deque[int] = deque(maxlen=_BURST_WINDOW_FRAMES)
        self._previous_positions: list[float] | None = None
        self._starved_steps = 0

    @property
    def starved_steps(self) -> int:
        """Physics steps in a row that ran before NOVA had sent their command.

        A few happen whenever a frame runs more steps than the frames before.
        Many in a row mean NOVA cannot keep up with the simulation.
        """
        return self._starved_steps

    def add_command(self, positions: Sequence[float]) -> None:
        with self._commands_changed:
            self._commands.append(tuple(positions))
            self._commands_changed.notify_all()

    def misses_commands(self, step_s: float) -> bool:
        """The coming step plays commands NOVA is asked for but has not sent.

        Not before the first command, and not for a step longer than the
        lead: NOVA is asked for the rest of that only after the step has run,
        so waiting would not bring it.
        """
        with self._lock:
            return self._misses_commands(step_s)

    def wait_for_step(self, step_s: float, timeout_s: float) -> bool:
        """Wait until NOVA has sent the commands the coming step misses.

        False when they did not come within *timeout_s*.
        """
        with self._commands_changed:
            return self._commands_changed.wait_for(
                lambda: not self._misses_commands(step_s), timeout_s
            )

    def _misses_commands(self, step_s: float) -> bool:
        if not self._commands or self._has_its_lead():
            return False
        return self._starves(step_s)

    def _starves(self, step_s: float) -> bool:
        return self._playhead_s + step_s > self._newest_s() + _TIME_TOLERANCE_S

    def wants_command(self) -> bool:
        with self._lock:
            return not self._commands or not self._has_its_lead()

    def _has_its_lead(self) -> bool:
        return self._newest_s() >= self._playhead_s + self._lead_s()

    def _newest_s(self) -> float:
        return (self._first_index + len(self._commands) - 1) * self._cycle_s

    def _lead_s(self) -> float:
        """The steps one frame may run, the spare ones, and the cycle a step ends in."""
        burst_steps = max(max(self._bursts, default=1), self._frame_steps)
        return (burst_steps + _SPARE_STEPS) * self._step_s + self._cycle_s

    def advance(self, step_s: float, frame: int) -> JointTargets | None:
        """Targets for the end of the coming step, or None before the first command."""
        with self._lock:
            if not self._commands:
                return None
            self._count_step(step_s, frame)
            self._starved_steps = (
                self._starved_steps + 1 if self._starves(step_s) else 0
            )
            self._playhead_s = min(self._playhead_s + step_s, self._newest_s())
            positions = self._positions_at(self._playhead_s)
            # Inside the lock: restart, called from the stream's thread,
            # forgets the previous positions too.
            velocities = _velocities(positions, self._previous_positions, step_s)
            self._previous_positions = positions
        return positions, velocities

    def _count_step(self, step_s: float, frame: int) -> None:
        self._step_s = step_s
        if frame != self._frame:
            if self._frame is not None:
                self._bursts.append(self._frame_steps)
            self._frame = frame
            self._frame_steps = 0
        self._frame_steps += 1

    def _positions_at(self, time_s: float) -> list[float]:
        index = time_s / self._cycle_s - self._first_index
        while len(self._commands) > 2 and index >= 1.0:
            self._commands.popleft()
            self._first_index += 1
            index -= 1.0
        if len(self._commands) == 1:
            return list(self._commands[0])
        return _blend(self._commands[0], self._commands[1], _clamp(index, 0.0, 1.0))


class CommandWaitLimits:
    """How long Kit's thread may still wait for NOVA's commands.

    One for all streams that play commands. They all wait on Kit's thread, and
    while one waits the others' commands keep coming, so a limit per stream
    would never run out. Used on Kit's thread only, so it has no lock.
    """

    def __init__(
        self,
        longest_wait_s: float = MAX_WAIT_FOR_COMMAND_S,
        allowance_s: float = MAX_WAIT_ALLOWANCE_S,
    ) -> None:
        self._longest_wait_s = longest_wait_s
        self._most_allowance_s = allowance_s
        self._allowance_s = allowance_s
        self._frame: int | None = None
        self._step_deadline_s: float | None = None

    def start_step(self, step_s: float, now_s: float, frame: int) -> None:
        """Called before the streams of a physics step wait.

        *now_s* is time.perf_counter(). The first step of a rendered frame
        earns its length back. Per step, a frame that waited would earn more
        under variable time stepping, because the next frame runs more steps.
        """
        self._step_deadline_s = now_s + self._longest_wait_s
        if frame == self._frame:
            return
        self._frame = frame
        self._allowance_s = min(self._allowance_s + step_s, self._most_allowance_s)

    def time_left_s(self, now_s: float) -> float:
        """What the allowance and the step's deadline leave for a wait now."""
        return min(self._allowance_s, self.time_left_in_step_s(now_s))

    def time_left_in_step_s(self, now_s: float) -> float:
        if self._step_deadline_s is None:
            # Answering with no time at all would skip every wait, quietly.
            raise RuntimeError("start_step has to be called before a step waits")
        return max(self._step_deadline_s - now_s, 0.0)

    def spend(self, waited_s: float) -> None:
        self._allowance_s = max(self._allowance_s - waited_s, 0.0)


class PlaybackStep(NamedTuple):
    """One physics step, as a stream's playback is moved on by it."""

    length_s: float
    # time.perf_counter() when this stream's turn came. A stream before it
    # may have waited for its commands.
    now_s: float
    # Changes with every rendered frame.
    frame: int
    # Both have started this step already.
    pace: SimulationPace
    wait_limits: CommandWaitLimits
