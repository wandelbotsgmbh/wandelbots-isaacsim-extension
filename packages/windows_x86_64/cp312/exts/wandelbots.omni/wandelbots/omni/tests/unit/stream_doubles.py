"""What the motion stream tests share: the timing of the simulated controller
and physics, and a clock that only the test moves."""

CONTROLLER_CYCLE_MS = 4
CONTROLLER_CYCLE_S = CONTROLLER_CYCLE_MS / 1000.0
PHYSICS_STEPS_PER_SECOND = 60
PHYSICS_STEP_S = 1.0 / PHYSICS_STEPS_PER_SECOND


class FakeClock:
    """Stands in for time.perf_counter. Time passes only when a test says so,
    so no result depends on how fast the host runs the test."""

    def __init__(self, now_s: float = 100.0) -> None:
        self.now_s = now_s

    def __call__(self) -> float:
        return self.now_s

    def advance(self, seconds: float) -> None:
        self.now_s += seconds
