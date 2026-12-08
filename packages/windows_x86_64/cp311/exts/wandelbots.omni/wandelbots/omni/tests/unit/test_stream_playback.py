import threading
from collections.abc import Callable

import omni.kit.test

from wandelbots.omni.manipulators.stream_playback import (
    CommandPlayback,
    CommandWaitLimits,
    RemoteClockOffset,
    SimulationPace,
    StatePlayback,
)

from .stream_doubles import CONTROLLER_CYCLE_S, PHYSICS_STEP_S
from .test_fixtures import assert_close

# The robot's speed in the motions below, rad/s.
SPEED = 2.0
# NOVA's clock is this far off the local one, and a sample travels this long.
CLOCK_OFFSET_S = 1000.0
TRAVEL_S = 0.001


def _steady_motion(sent_s: float) -> float:
    return SPEED * sent_s


def _set_to(pose: float, at_s: float, speed_before: float) -> Callable[[float], float]:
    """A robot that NOVA sets to *pose* within one cycle."""

    def robot(sent_s: float) -> float:
        return speed_before * sent_s if sent_s < at_s else pose

    return robot


def _starts_at(start_s: float) -> Callable[[float], float]:
    """A robot that rests and then moves at SPEED."""

    def robot(sent_s: float) -> float:
        return SPEED * max(sent_s - start_s, 0.0)

    return robot


class _Simulation:
    """Feeds a StatePlayback like Kit does: samples as they arrive, then the
    physics steps of each rendered frame. *robot* gives the first joint's
    position at a time on NOVA's clock and *other_joint* that of a second
    joint; *travel_s* how long the sample sent at a time is on its way."""

    def __init__(
        self,
        sample_period_s: float = 0.008,
        drops_two_in_ten: bool = False,
        arrives_in_threes: bool = False,
        robot: Callable[[float], float] = _steady_motion,
        other_joint: Callable[[float], float] | None = None,
        travel_s: Callable[[float], float] = lambda sent_s: TRAVEL_S,
        playback: StatePlayback | None = None,
    ):
        self.playback = playback or StatePlayback()
        self.pace = SimulationPace()
        self.now_s = 0.0
        self.frame = 0
        self._sample_period_s = sample_period_s
        self._drops_two_in_ten = drops_two_in_ten
        self._arrives_in_threes = arrives_in_threes
        self._robot = robot
        self._other_joint = other_joint
        self._travel_s = travel_s
        self._samples_sent = 0
        self._newest: tuple[float, list[float]] | None = None
        # While False the robot goes on, but its samples are lost.
        self.streaming = True
        self.clock_set_back_s = 0.0

    def position_at(self, now_s: float) -> float:
        """Where NOVA's robot is at local time *now_s*, as far as a sample
        that arrives then can tell. Uses the travel time of a sample sent at
        *now_s*: exact while it stays the same, close while it changes
        slowly."""
        return self._robot(now_s - self._travel_s(now_s))

    def run_frame(self, wall_s: float, steps: int = 1) -> list[tuple[float, float]]:
        """One frame *wall_s* after the last one. Returns (position, velocity)
        of the first joint for each of its steps."""
        self.now_s += wall_s
        self.frame += 1
        self._deliver_samples()
        targets = []
        for _ in range(steps):
            self.pace.note_step(PHYSICS_STEP_S, self.now_s, self.frame)
            positions, velocities = self.playback.advance(
                PHYSICS_STEP_S, self.now_s, self.frame, self.pace
            )
            targets.append((positions[0], velocities[0]))
        return targets

    def run(self, seconds: float, wall_s: float, steps: int = 1) -> list:
        targets = []
        for _ in range(round(seconds / wall_s)):
            targets.extend(self.run_frame(wall_s, steps))
        return targets

    def send_newest_again(self) -> None:
        """As a sender does that repeats a state it has sent already."""
        self.playback.add_sample(*self._newest, self.now_s)

    def lead_s(self, position: float) -> float:
        """How far ahead of NOVA's robot a target at *position* is right now,
        for a robot in steady motion."""
        return (position - self.position_at(self.now_s)) / SPEED

    def _deliver_samples(self) -> None:
        while True:
            sent_s = self._samples_sent * self._sample_period_s
            arrival_s = self._arrival_s(self._samples_sent)
            if arrival_s > self.now_s:
                return
            dropped = self._drops_two_in_ten and self._samples_sent % 10 >= 8
            if self.streaming and not dropped:
                stamp_s = sent_s - CLOCK_OFFSET_S - self.clock_set_back_s
                self._newest = (stamp_s, self._joints_at(sent_s))
                self.playback.add_sample(*self._newest, arrival_s)
            self._samples_sent += 1

    def _arrival_s(self, sample: int) -> float:
        if self._arrives_in_threes:
            # Read together with the last of its group, like the messages an
            # application reads late because it was busy.
            sample += -sample % 3
        sent_s = sample * self._sample_period_s
        return sent_s + self._travel_s(sent_s)

    def _joints_at(self, sent_s: float) -> list[float]:
        if self._other_joint is None:
            return [self._robot(sent_s)]
        return [self._robot(sent_s), self._other_joint(sent_s)]


class TestRemoteClockOffset(omni.kit.test.AsyncTestCase):
    async def test_the_fastest_message_sets_the_offset(self):
        offset = RemoteClockOffset()

        offset.update(remote_s=0.0, arrival_s=5.3)
        offset.update(remote_s=1.0, arrival_s=6.1)
        offset.update(remote_s=2.0, arrival_s=7.4)

        self.assertAlmostEqual(5.1, offset.value_s)

    async def test_a_fast_message_from_long_ago_is_forgotten(self):
        """Or the estimate could not follow two clocks that drift apart."""
        offset = RemoteClockOffset()

        offset.update(remote_s=0.0, arrival_s=5.1)
        offset.update(remote_s=60.0, arrival_s=65.3)

        self.assertAlmostEqual(5.3, offset.value_s)


class TestSimulationPace(omni.kit.test.AsyncTestCase):
    def _pace(self, frames: list[tuple[float, float]]) -> SimulationPace:
        pace = SimulationPace()
        for wall_s, simulated_s in frames:
            pace.add_frame(wall_s, simulated_s)
        return pace

    async def test_it_is_one_while_the_simulation_keeps_real_time(self):
        pace = self._pace([(PHYSICS_STEP_S, PHYSICS_STEP_S)] * 30)

        self.assertAlmostEqual(1.0, pace.wall_per_simulated_s)

    async def test_a_fixed_step_at_half_the_frame_rate_takes_two_wall_seconds(self):
        pace = self._pace([(2 * PHYSICS_STEP_S, PHYSICS_STEP_S)] * 30)

        self.assertAlmostEqual(2.0, pace.wall_per_simulated_s)

    async def test_two_frames_are_not_enough_to_measure(self):
        pace = self._pace([(2 * PHYSICS_STEP_S, PHYSICS_STEP_S)] * 2)

        self.assertFalse(pace.is_measured)
        self.assertAlmostEqual(1.0, pace.wall_per_simulated_s)

    async def test_one_hitch_does_not_bend_it(self):
        frames = [(PHYSICS_STEP_S, PHYSICS_STEP_S)] * 30
        frames.insert(20, (0.44, PHYSICS_STEP_S))

        self.assertAlmostEqual(1.0, self._pace(frames).wall_per_simulated_s)

    async def test_a_new_frame_rate_is_measured_within_a_few_frames(self):
        frames = [(PHYSICS_STEP_S, PHYSICS_STEP_S)] * 30
        frames += [(2 * PHYSICS_STEP_S, PHYSICS_STEP_S)] * 3

        self.assertAlmostEqual(2.0, self._pace(frames).wall_per_simulated_s)

    async def test_frames_that_take_turns_between_two_lengths_all_count(self):
        """With vertical sync, frames of one and of two display intervals take
        turns. Neither kind is a hitch, and together they are no new frame rate."""
        frames = [
            (PHYSICS_STEP_S, PHYSICS_STEP_S),
            (2 * PHYSICS_STEP_S, PHYSICS_STEP_S),
        ]

        pace = self._pace(frames * 20)

        self.assertAlmostEqual(1.5, pace.wall_per_simulated_s, delta=0.02)

    async def test_steps_that_do_not_divide_a_frame_evenly_average_out(self):
        """Variable time stepping: a frame of 17.5 ms runs one step of 16.7 ms
        and, every twentieth time, two."""
        frames = []
        owed_s = 0.0
        for _ in range(120):
            owed_s += 0.0175
            steps = int(owed_s / PHYSICS_STEP_S)
            owed_s -= steps * PHYSICS_STEP_S
            frames.append((0.0175, steps * PHYSICS_STEP_S))

        self.assertAlmostEqual(1.0, self._pace(frames).wall_per_simulated_s, delta=0.01)

    async def test_the_steps_of_one_frame_count_as_one_frame(self):
        """Four steps at once every 1/15 s keep real time."""
        pace = SimulationPace()
        for frame in range(30):
            for _ in range(4):
                pace.note_step(PHYSICS_STEP_S, frame * 4 * PHYSICS_STEP_S, frame)

        self.assertAlmostEqual(1.0, pace.wall_per_simulated_s)


class TestStatePlayback(omni.kit.test.AsyncTestCase):
    async def test_there_is_no_target_before_the_first_sample(self):
        targets = StatePlayback().advance(PHYSICS_STEP_S, 0.0, 0, SimulationPace())

        self.assertIsNone(targets)

    async def test_a_steady_motion_is_followed_without_lag(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)

        position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]

        # Half a millisecond of motion.
        self.assertAlmostEqual(
            simulation.position_at(simulation.now_s), position, delta=0.001
        )

    async def test_the_velocity_target_is_the_robots_velocity(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)

        velocities = [velocity for _, velocity in simulation.run(0.5, PHYSICS_STEP_S)]

        for velocity in velocities:
            self.assertAlmostEqual(SPEED, velocity, delta=0.01 * SPEED)

    async def test_the_velocity_target_takes_the_joint_to_the_position_target(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)

        (before, _), (after, velocity) = simulation.run(
            2 * PHYSICS_STEP_S, PHYSICS_STEP_S
        )

        self.assertAlmostEqual(after, before + velocity * PHYSICS_STEP_S)

    async def test_the_steps_of_one_frame_are_spread_over_the_frame(self):
        """Variable time stepping at 15 frames per second runs four steps at
        once. They must not all aim at the same state."""
        simulation = _Simulation()
        simulation.run(1.0, 4 * PHYSICS_STEP_S, steps=4)

        velocities = [
            velocity for _, velocity in simulation.run(0.5, 4 * PHYSICS_STEP_S, steps=4)
        ]

        for velocity in velocities:
            self.assertAlmostEqual(SPEED, velocity, delta=0.02 * SPEED)

    async def test_a_simulation_at_half_speed_sees_the_robot_twice_as_fast(self):
        """A fixed 1/60 s step at 30 frames per second: NOVA's robot keeps its
        own time, so per simulated second it covers twice the way."""
        simulation = _Simulation()
        simulation.run(1.0, 2 * PHYSICS_STEP_S)

        velocities = [
            velocity for _, velocity in simulation.run(0.5, 2 * PHYSICS_STEP_S)
        ]

        for velocity in velocities:
            self.assertAlmostEqual(2 * SPEED, velocity, delta=0.02 * SPEED)

    async def test_a_hitch_is_caught_up_as_a_motion_not_as_a_jump(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)

        targets = simulation.run_frame(0.3) + simulation.run(1.0, PHYSICS_STEP_S)

        fastest = max(velocity for _, velocity in targets)
        self.assertLess(fastest, 3.1 * SPEED)
        # Back within 15 ms of NOVA's robot a second later.
        self.assertAlmostEqual(
            simulation.position_at(simulation.now_s), targets[-1][0], delta=0.03
        )

    async def test_a_gap_too_long_to_catch_up_starts_over_on_the_newest_state(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)

        position, velocity = simulation.run_frame(3.0)[0]

        assert_close(self, 0.0, velocity)
        self.assertAlmostEqual(
            simulation.position_at(simulation.now_s), position, delta=0.02
        )

    async def test_restart_starts_over_on_the_newest_state(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)

        simulation.playback.restart()
        _, velocity = simulation.run_frame(PHYSICS_STEP_S)[0]

        assert_close(self, 0.0, velocity)

    async def test_a_stalled_stream_holds_the_target(self):
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)
        simulation.streaming = False

        targets = simulation.run(0.5, PHYSICS_STEP_S)

        assert_close(self, targets[-2][0], targets[-1][0])
        # Not further than the robot can have moved while the stream was
        # trusted to go on.
        self.assertLess(targets[-1][0], SPEED * 1.05)

    async def test_after_a_stall_the_target_leaves_without_a_speed(self):
        """The way NOVA's robot went meanwhile is covered in one step. As a
        speed it would be one no robot has."""
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)
        simulation.streaming = False
        held_position, _ = simulation.run(0.6, PHYSICS_STEP_S)[-1]
        simulation.streaming = True

        (position, velocity), (_, next_velocity) = simulation.run(
            2 * PHYSICS_STEP_S, PHYSICS_STEP_S
        )

        self.assertGreater(position, held_position + SPEED * 0.5)
        assert_close(self, 0.0, velocity)
        self.assertAlmostEqual(SPEED, next_velocity, delta=0.02 * SPEED)

    async def test_a_robot_set_to_a_new_pose_is_not_carried_past_it(self):
        """NOVA sets a virtual robot to a pose within one cycle. Taken for a
        speed, that jump would carry the target on, far past the pose."""
        pose = 5.0
        for speed_before in (0.0, SPEED):
            for set_at_s in (1.0, 1.008, 1.032, 1.048):
                simulation = _Simulation(robot=_set_to(pose, set_at_s, speed_before))

                targets = simulation.run(1.5, PHYSICS_STEP_S)

                with self.subTest(speed_before=speed_before, set_at_s=set_at_s):
                    furthest = max(position for position, _ in targets)
                    self.assertLessEqual(furthest, pose + 1e-9)
                    self.assertAlmostEqual(pose, targets[-1][0])

    async def test_a_known_speed_limit_lets_the_first_move_be_guessed_ahead(self):
        """Without one the first move after a connect is followed a sample
        late: nothing tells its start from a jump yet."""
        lags_s = []
        for speed_limits in ((), (SPEED,)):
            simulation = _Simulation(
                robot=_starts_at(1.0), playback=StatePlayback(speed_limits)
            )
            simulation.run(1.0, PHYSICS_STEP_S)
            position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]
            lags_s.append(-simulation.lead_s(position))

        unknown, known = lags_s
        self.assertGreater(unknown, 0.005)
        self.assertAlmostEqual(0.0, known, delta=0.001)

    async def test_speed_limits_for_another_number_of_joints_are_not_used(self):
        """Paired by position they would stand for the wrong joints."""
        simulation = _Simulation(
            robot=_starts_at(1.0), playback=StatePlayback([SPEED, SPEED])
        )
        simulation.run(1.0, PHYSICS_STEP_S)

        position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]

        self.assertGreater(-simulation.lead_s(position), 0.005)

    async def test_a_speed_limit_outlasts_a_clock_set_back(self):
        """Starting over forgets what the samples taught, not what was given."""
        simulation = _Simulation(robot=_starts_at(1.2), playback=StatePlayback([SPEED]))
        simulation.run(1.0, PHYSICS_STEP_S)
        simulation.clock_set_back_s = 0.3
        simulation.run(0.2, PHYSICS_STEP_S)

        position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]

        self.assertAlmostEqual(0.0, simulation.lead_s(position), delta=0.001)

    async def test_a_move_teaches_how_fast_the_joints_go(self):
        """Without a speed limit the first start is followed a sample late,
        the second one is not."""

        def robot(sent_s: float) -> float:
            first_move_s = min(max(sent_s - 1.0, 0.0), 0.5)
            return SPEED * (first_move_s + max(sent_s - 2.0, 0.0))

        simulation = _Simulation(robot=robot)
        simulation.run(2.0, PHYSICS_STEP_S)

        position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]

        self.assertAlmostEqual(0.0, simulation.lead_s(position), delta=0.001)

    async def test_a_robot_that_speeds_up_is_followed_after_its_first_samples(self):
        """From sample to sample its speed grows by less than the share that
        still counts as keeping it."""
        acceleration = 17.0

        def robot(sent_s: float) -> float:
            return 0.5 * acceleration * max(sent_s - 1.0, 0.0) ** 2

        simulation = _Simulation(robot=robot)
        simulation.run(1.1, PHYSICS_STEP_S)

        position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]

        speed = acceleration * (simulation.now_s - 1.0)
        behind_s = (simulation.position_at(simulation.now_s) - position) / speed
        self.assertLess(behind_s, 0.002)

    async def test_a_robot_set_to_a_pose_close_by_is_not_carried_past_it(self):
        """0.05 rad within one cycle is four times the speed the joint was
        seen at."""
        for set_at_s in (1.0, 1.008, 1.032, 1.048):
            pose = SPEED * set_at_s + 0.05
            simulation = _Simulation(robot=_set_to(pose, set_at_s, SPEED))

            targets = simulation.run(1.5, PHYSICS_STEP_S)

            with self.subTest(set_at_s=set_at_s):
                furthest = max(position for position, _ in targets)
                self.assertLessEqual(furthest, pose + 1e-9)

    async def test_one_joint_set_to_a_new_pose_is_not_carried_past_it(self):
        """While another joint moves on at its speed: every joint has to pass
        for moved, not just one."""
        pose = 5.0
        simulation = _Simulation(
            robot=_set_to(pose, 1.008, speed_before=0.0), other_joint=_steady_motion
        )

        targets = simulation.run(1.5, PHYSICS_STEP_S)

        furthest = max(position for position, _ in targets)
        self.assertLessEqual(furthest, pose + 1e-9)
        self.assertAlmostEqual(pose, targets[-1][0])

    async def test_a_stutter_does_not_throw_playback_far_ahead(self):
        """Three frames of 100 ms measure a slow simulation. That pace does
        not hold for the quick frames after them."""
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)
        simulation.run(0.3, 0.1)

        leads_s = []
        for _ in range(60):
            position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]
            leads_s.append(simulation.lead_s(position))

        self.assertLess(max(leads_s), 0.025)

    async def test_playback_ahead_of_a_stream_on_time_keeps_its_speed(self):
        """A frame rate that rises by a fifth leaves playback ahead for a
        while. That is not a stream that stalled: its next sample moves the
        target on, and the step after it needs its speed."""
        simulation = _Simulation()
        simulation.run(3.0, 1 / 30)

        velocities = [velocity for _, velocity in simulation.run(1.5, 1 / 36)]

        self.assertGreater(min(velocities), SPEED)

    async def test_a_stream_that_arrives_later_never_moves_the_target_backward(self):
        """Ten seconds after its delay rose, the quick messages leave the
        window of the clock offset, which then rises by the difference at
        once."""
        simulation = _Simulation(
            travel_s=lambda sent_s: TRAVEL_S if sent_s < 5.0 else 0.1
        )

        targets = [position for position, _ in simulation.run(16.0, PHYSICS_STEP_S)]

        steps = [later - earlier for earlier, later in zip(targets, targets[1:])]
        self.assertGreaterEqual(min(steps), 0.0)

    async def test_samples_read_back_to_back_do_not_set_the_speed(self):
        """A stream without time stamps is stamped as it is read, and two
        messages that waited are read within microseconds of each other."""
        # With this speed limit the pairs pass for motion, so only the rule
        # under test keeps the target from running off.
        playback = StatePlayback([200 * SPEED])
        pace = SimulationPace()
        for frame in range(1, 91):
            now_s = frame * PHYSICS_STEP_S
            sent_s = now_s - 0.002
            for read_s, position in (
                (now_s - 0.00105, SPEED * (sent_s - 0.5 * PHYSICS_STEP_S)),
                (now_s - 0.001, SPEED * sent_s),
            ):
                playback.add_sample(read_s, [position], read_s)
            pace.note_step(PHYSICS_STEP_S, now_s, frame)
            positions, velocities = playback.advance(PHYSICS_STEP_S, now_s, frame, pace)

        self.assertAlmostEqual(SPEED * now_s, positions[0], delta=0.01)
        self.assertAlmostEqual(SPEED, velocities[0], delta=0.01 * SPEED)

    async def test_a_stream_of_one_millisecond_is_played_back_in_full(self):
        """Its samples are too close to be two reads of one burst, and four
        steps in a frame need more than the newest of them."""
        simulation = _Simulation(sample_period_s=0.001)
        simulation.run(1.0, 4 * PHYSICS_STEP_S, steps=4)

        velocities = [
            velocity for _, velocity in simulation.run(0.5, 4 * PHYSICS_STEP_S, steps=4)
        ]

        for velocity in velocities:
            self.assertAlmostEqual(SPEED, velocity, delta=0.02 * SPEED)

    async def test_a_joint_that_starts_late_does_not_hold_the_others_back(self):
        """Without speed limits its first samples cannot be told from a jump.
        That is its own doubt, not that of a joint in steady motion."""
        simulation = _Simulation(other_joint=_starts_at(1.0))
        simulation.run(1.0, PHYSICS_STEP_S)

        velocities = [velocity for _, velocity in simulation.run(0.2, PHYSICS_STEP_S)]

        for velocity in velocities:
            self.assertAlmostEqual(SPEED, velocity, delta=0.01 * SPEED)

    async def test_a_joint_that_flickers_at_rest_does_not_hold_the_others_back(self):
        """A real robot's joints at rest report a little noise, which never
        keeps its speed from sample to sample."""

        def flicker(sent_s: float) -> float:
            return 2e-5 * (-1) ** round(sent_s / 0.008)

        simulation = _Simulation(other_joint=flicker)
        simulation.run(1.0, PHYSICS_STEP_S)

        velocities = [velocity for _, velocity in simulation.run(0.5, PHYSICS_STEP_S)]

        for velocity in velocities:
            self.assertAlmostEqual(SPEED, velocity, delta=0.01 * SPEED)

    def _lag_s(self, simulation: _Simulation) -> float:
        """How far behind NOVA's robot the target is after a while."""
        simulation.run(2.5, PHYSICS_STEP_S)
        position, _ = simulation.run_frame(PHYSICS_STEP_S)[0]
        return -simulation.lead_s(position)

    async def test_a_coarse_stream_is_played_back_later(self):
        """So a target is never guessed a whole sample period ahead: 32 ms
        between samples, of which playback may guess 16 ms."""
        lag_s = self._lag_s(_Simulation(sample_period_s=0.032))

        self.assertAlmostEqual(0.016, lag_s, delta=0.001)

    async def test_a_stream_that_drops_samples_is_played_back_later(self):
        """Two samples in a row missing leave 24 ms without news, of which
        playback may guess 16 ms."""
        lag_s = self._lag_s(_Simulation(drops_two_in_ten=True))

        self.assertAlmostEqual(0.008, lag_s, delta=0.004)

    async def test_a_stream_read_late_is_played_back_later(self):
        """Samples read three at a time leave 24 ms without news, of which
        playback may guess 16 ms."""
        lag_s = self._lag_s(_Simulation(arrives_in_threes=True))

        self.assertAlmostEqual(0.008, lag_s, delta=0.004)

    async def test_a_stream_on_time_is_played_back_without_delay(self):
        lag_s = self._lag_s(_Simulation())

        self.assertAlmostEqual(0.0, lag_s, delta=0.001)

    async def test_a_sample_that_is_not_newer_is_ignored(self):
        playback = StatePlayback()
        playback.add_sample(1.0, [0.5], 1.0)
        playback.add_sample(1.0, [9.0], 1.001)
        playback.add_sample(0.9, [9.0], 1.002)

        positions, _ = playback.advance(PHYSICS_STEP_S, 1.01, 0, SimulationPace())

        assert_close(self, [0.5], positions)

    async def test_a_state_sent_again_is_no_sign_of_a_clock_set_back(self):
        """Its time stamp is the same, not older. Starting over for it would
        cost the robot its speed for a step."""
        simulation = _Simulation()
        simulation.run(1.0, PHYSICS_STEP_S)
        for _ in range(3):
            simulation.send_newest_again()

        _, velocity = simulation.run_frame(PHYSICS_STEP_S)[0]

        self.assertAlmostEqual(SPEED, velocity, delta=0.01 * SPEED)

    async def test_older_samples_between_newer_ones_stay_ignored(self):
        """Only three in a row mean a clock that was set back. A late or
        repeated sample now and then must not add up to that."""
        playback = StatePlayback()
        playback.add_sample(1.0, [0.5], 1.0)
        for index in range(1, 4):
            newer_s = 1.0 + 0.008 * index
            playback.add_sample(newer_s, [0.5], newer_s)
            playback.add_sample(0.9, [9.0], newer_s + 0.001)

        positions, _ = playback.advance(PHYSICS_STEP_S, 1.03, 0, SimulationPace())

        assert_close(self, [0.5], positions)

    async def test_a_sender_whose_clock_was_set_back_is_followed_on(self):
        """By a little or by a lot. Waiting until its clock has passed the
        old time stamps again would freeze the robot for that long."""
        for set_back_s in (0.3, 60.0):
            simulation = _Simulation()
            simulation.run(1.0, PHYSICS_STEP_S)
            simulation.clock_set_back_s = set_back_s

            targets = simulation.run(0.1, PHYSICS_STEP_S)

            with self.subTest(set_back_s=set_back_s):
                lead_s = simulation.lead_s(targets[-1][0])
                self.assertAlmostEqual(0.0, lead_s, delta=0.001)
                # The step after starting over catches up a little. A leap
                # after a freeze is far above this.
                fastest = max(velocity for _, velocity in targets)
                self.assertLess(fastest, 2 * SPEED)


class TestCommandPlayback(omni.kit.test.AsyncTestCase):
    def _playback(self, commands: int) -> CommandPlayback:
        """Commands that move the joint by 1 per controller cycle."""
        playback = CommandPlayback(CONTROLLER_CYCLE_S)
        for index in range(commands):
            playback.add_command([float(index)])
        return playback

    async def test_there_is_no_target_before_the_first_command(self):
        playback = CommandPlayback(CONTROLLER_CYCLE_S)

        self.assertIsNone(playback.advance(PHYSICS_STEP_S, 0))

    async def test_a_cycle_has_to_take_time(self):
        with self.assertRaises(ValueError):
            CommandPlayback(0.0)

    async def test_simulated_time_is_the_controllers_time(self):
        playback = self._playback(commands=100)

        for frame in range(6):
            positions, _ = playback.advance(PHYSICS_STEP_S, frame)

        # Six steps of 1/60 s are 0.1 s, or 25 cycles of 4 ms.
        self.assertAlmostEqual(25.0, positions[0])

    async def test_the_velocity_target_takes_the_joint_to_the_position_target(self):
        playback = self._playback(commands=100)

        before, _ = playback.advance(PHYSICS_STEP_S, 0)
        after, velocities = playback.advance(PHYSICS_STEP_S, 1)

        self.assertAlmostEqual(after[0], before[0] + velocities[0] * PHYSICS_STEP_S)
        self.assertAlmostEqual(1.0 / CONTROLLER_CYCLE_S, velocities[0])

    async def test_nova_is_asked_two_steps_ahead_of_a_simulation_that_stands(self):
        playback = CommandPlayback(CONTROLLER_CYCLE_S)
        commands = 0
        while playback.wants_command():
            playback.add_command([0.0])
            commands += 1

        # One step and a spare one are 33.3 ms, and the cycle a step ends in
        # makes 37.3 ms: the commands at 0, 4, ... 40 ms.
        self.assertEqual(11, commands)

    async def test_every_step_asks_for_its_share_of_commands(self):
        playback = CommandPlayback(CONTROLLER_CYCLE_S)
        while playback.wants_command():
            playback.add_command([0.0])

        playback.advance(PHYSICS_STEP_S, 0)
        commands = 0
        while playback.wants_command():
            playback.add_command([0.0])
            commands += 1

        # A 1/60 s step holds 4.17 cycles of 4 ms.
        self.assertEqual(4, commands)

    async def test_a_frame_with_several_steps_is_asked_further_ahead(self):
        """Variable time stepping runs the steps of a frame at once, faster
        than NOVA can answer in between."""
        playback = self._playback(commands=1)
        for _ in range(4):
            playback.advance(PHYSICS_STEP_S, 0)
        playback.advance(PHYSICS_STEP_S, 1)

        commands = 1
        while playback.wants_command():
            playback.add_command([0.0])
            commands += 1

        # Four steps and a spare one are 83.3 ms, and the cycle a step ends in
        # makes 87.3 ms: the commands at 0, 4, ... 88 ms.
        self.assertEqual(23, commands)

    async def test_a_step_without_its_command_holds_the_target(self):
        playback = self._playback(commands=1)

        playback.advance(PHYSICS_STEP_S, 0)
        positions, velocities = playback.advance(PHYSICS_STEP_S, 1)

        assert_close(self, ([0.0], [0.0]), (positions, velocities))
        self.assertEqual(2, playback.starved_steps)

    async def test_playback_goes_on_from_where_it_was_held(self):
        """NOVA's clock stood while it did not answer, so nothing is skipped."""
        playback = self._playback(commands=1)
        playback.advance(PHYSICS_STEP_S, 0)
        for index in range(1, 50):
            playback.add_command([float(index)])

        positions, _ = playback.advance(PHYSICS_STEP_S, 1)

        self.assertAlmostEqual(PHYSICS_STEP_S / CONTROLLER_CYCLE_S, positions[0])

    async def test_a_step_that_has_its_command_ends_the_count_of_held_steps(self):
        """A frame that runs more steps than the ones before holds a few
        steps; that is not a NOVA that cannot keep up."""
        playback = self._playback(commands=1)
        playback.advance(PHYSICS_STEP_S, 0)
        playback.advance(PHYSICS_STEP_S, 1)
        for index in range(1, 50):
            playback.add_command([float(index)])

        playback.advance(PHYSICS_STEP_S, 2)

        self.assertEqual(0, playback.starved_steps)

    async def test_a_step_that_has_its_commands_does_not_wait(self):
        playback = self._playback(commands=100)

        self.assertTrue(playback.wait_for_step(PHYSICS_STEP_S, timeout_s=0.0))

    async def test_there_is_nothing_to_wait_for_before_the_first_command(self):
        playback = CommandPlayback(CONTROLLER_CYCLE_S)

        self.assertTrue(playback.wait_for_step(PHYSICS_STEP_S, timeout_s=0.0))

    def _assert_wait_ends_with(
        self, playback: CommandPlayback, event: Callable[[], None]
    ) -> None:
        """*event* ends the wait of a step, which another thread is in or
        about to begin, before its timeout does."""
        about_to_wait = threading.Event()
        outcomes: list[bool] = []

        def wait() -> None:
            about_to_wait.set()
            outcomes.append(playback.wait_for_step(PHYSICS_STEP_S, timeout_s=5.0))

        # A daemon, so that a wait that never ends cannot hold up the end of
        # the test run.
        waiter = threading.Thread(target=wait, daemon=True)
        waiter.start()
        self.assertTrue(about_to_wait.wait(timeout=5.0))
        event()
        waiter.join(timeout=5.0)

        self.assertEqual([True], outcomes)

    async def test_a_step_waits_for_commands_that_come_late(self):
        playback = self._playback(commands=1)

        def send_the_rest() -> None:
            for index in range(1, 10):
                playback.add_command([float(index)])

        self._assert_wait_ends_with(playback, send_the_rest)
        positions, _ = playback.advance(PHYSICS_STEP_S, 0)
        self.assertAlmostEqual(PHYSICS_STEP_S / CONTROLLER_CYCLE_S, positions[0])

    async def test_a_new_connect_ends_the_wait(self):
        """NOVA counts its cycles anew, so the commands waited for never come."""
        playback = self._playback(commands=1)

        self._assert_wait_ends_with(playback, playback.restart)

    async def test_commands_that_never_come_are_not_waited_for_for_ever(self):
        playback = self._playback(commands=1)

        self.assertFalse(playback.wait_for_step(PHYSICS_STEP_S, timeout_s=0.01))

    async def test_a_step_misses_the_commands_nova_has_not_sent(self):
        playback = self._playback(commands=1)

        self.assertTrue(playback.misses_commands(PHYSICS_STEP_S))

    async def test_a_step_that_has_its_commands_misses_none(self):
        playback = self._playback(commands=100)

        self.assertFalse(playback.misses_commands(PHYSICS_STEP_S))

    async def test_a_step_longer_than_the_lead_has_nothing_to_wait_for(self):
        """NOVA is asked no further than the lead, so no command is on its
        way. The step has to run before the lead covers it."""
        playback = CommandPlayback(CONTROLLER_CYCLE_S)
        while playback.wants_command():
            playback.add_command([0.0])

        self.assertFalse(playback.misses_commands(4 * PHYSICS_STEP_S))
        self.assertTrue(playback.wait_for_step(4 * PHYSICS_STEP_S, timeout_s=0.0))

    async def test_longer_steps_are_asked_further_ahead(self):
        playback = self._playback(commands=1)
        playback.advance(2.5 * PHYSICS_STEP_S, 0)

        commands = 1
        while playback.wants_command():
            playback.add_command([0.0])
            commands += 1

        # A step of 41.7 ms and a spare one are 83.3 ms, and the cycle a step
        # ends in makes 87.3 ms: the commands at 0, 4, ... 88 ms.
        self.assertEqual(23, commands)

    async def test_restart_forgets_the_commands(self):
        playback = self._playback(commands=20)
        playback.advance(PHYSICS_STEP_S, 0)

        playback.restart()

        self.assertIsNone(playback.advance(PHYSICS_STEP_S, 1))
        self.assertTrue(playback.wants_command())
        self.assertEqual(0, playback.starved_steps)


class TestCommandWaitLimits(omni.kit.test.AsyncTestCase):
    def _limits(self, allowance_s: float = 1.0) -> CommandWaitLimits:
        """Limits whose first step started at 10 s, in frame 0."""
        limits = CommandWaitLimits(longest_wait_s=0.3, allowance_s=allowance_s)
        limits.start_step(PHYSICS_STEP_S, now_s=10.0, frame=0)
        return limits

    async def test_asking_before_the_first_step_is_an_error(self):
        """Answered with no time at all, every wait would be skipped and
        nobody would know why."""
        with self.assertRaisesRegex(RuntimeError, "start_step"):
            CommandWaitLimits().time_left_s(10.0)

    async def test_a_step_waits_until_its_deadline_at_the_most(self):
        limits = self._limits()

        self.assertAlmostEqual(0.3, limits.time_left_s(10.0))
        self.assertAlmostEqual(0.1, limits.time_left_s(10.2))
        self.assertAlmostEqual(0.0, limits.time_left_s(10.5))

    async def test_a_try_has_the_steps_time_whatever_the_allowance_holds(self):
        limits = self._limits()
        limits.spend(1.0)

        self.assertAlmostEqual(0.0, limits.time_left_s(10.1))
        self.assertAlmostEqual(0.2, limits.time_left_in_step_s(10.1))

    async def test_waiting_comes_off_the_allowance(self):
        limits = self._limits()

        limits.spend(0.9)

        self.assertAlmostEqual(0.1, limits.time_left_s(10.0))

    async def test_the_allowance_does_not_go_below_nothing(self):
        limits = self._limits(allowance_s=0.1)
        limits.spend(0.5)

        limits.start_step(PHYSICS_STEP_S, now_s=10.6, frame=1)

        self.assertAlmostEqual(PHYSICS_STEP_S, limits.time_left_s(10.6))

    async def test_the_steps_of_one_frame_earn_one_step_back(self):
        """Under variable time stepping a frame that waited runs more steps.
        If each of them earned, the waiting would pay for itself."""
        limits = self._limits()
        limits.spend(1.0)

        for _ in range(4):
            limits.start_step(PHYSICS_STEP_S, now_s=10.6, frame=1)

        self.assertAlmostEqual(PHYSICS_STEP_S, limits.time_left_s(10.6))

    async def test_every_frame_earns_one_step_back(self):
        limits = self._limits()
        limits.spend(1.0)

        for frame in range(1, 4):
            limits.start_step(PHYSICS_STEP_S, now_s=10.6, frame=frame)

        self.assertAlmostEqual(3 * PHYSICS_STEP_S, limits.time_left_s(10.6))

    async def test_the_allowance_does_not_grow_beyond_its_maximum(self):
        """A long time of a NOVA that keeps up must not buy a long crawl."""
        limits = CommandWaitLimits(longest_wait_s=5.0, allowance_s=0.5)

        for frame in range(100):
            limits.start_step(PHYSICS_STEP_S, now_s=10.0, frame=frame)

        self.assertAlmostEqual(0.5, limits.time_left_s(10.0))
