"""Plan and execute a routine with NOVA's command routines service, as one command
routine or as several parts that run one after another."""

from __future__ import annotations

import asyncio
import json
import weakref
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Optional

import carb
import omni.kit.notification_manager as nm
import omni.timeline
import omni.usd
from pxr import Usd
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.ui.widgets.status_line import StatusKind
from wandelbots.omni.ui.tool.command_routine_planner.path_baking import (
    generated_paths_by_pose,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    resolved_routines_for,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_parts import (
    last_location,
    overall_progress,
    part_label,
    starting_where,
    stitched_commands,
    stitched_trajectory,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    motion_fingerprint,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_service import (
    CONNECTION_ERRORS,
    FINAL_RUN_STATES,
    RUN_STATE_PAUSED,
    RoutineServiceError,
    get_run,
    plan_routine,
    routines_api_available,
    run_failure,
    run_state,
    start_run,
    stop_run,
    RUN_GONE_STATUSES,
)
from wandelbots.omni.ui.tool.command_routine_planner.service import (
    get_command_routine_planner_service,
)
from wandelbots.omni.ui.tool.planner_utils import get_current_joint_position
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.utils.api import ApiConfiguration

#: How often a run is asked for its state while it lasts.
POLL_INTERVAL_S = 0.25
#: Largest joint difference in radians that still counts as standing at the start.
_AT_START_TOLERANCE = 0.01
#: How long the controller gets to report the joints the robot was placed at.
PLACE_TIMEOUT_S = 3.0
#: Where the planning progress stands once the routine is being prepared for NOVA,
#: and once NOVA has it to plan.
_PLAN_STEP_RESOLVE = 0.4
_PLAN_STEP_REQUEST = 0.6
#: How often the time NOVA has been planning for counts up in the status.
PLAN_TICK_S = 1.0
#: How many polls of a run in a row may go unanswered before its progress is given
#: up; the run itself may still go on, so Stop stays offered.
POLL_RETRIES = 8
#: What reading or placing the robot can fail with, besides NOVA's own refusals.
ROBOT_ERRORS = (ApiException, RuntimeError, ValueError, *CONNECTION_ERRORS)
#: Every runner alive, so one card can tell whether another card's run needs the
#: timeline.
_RUNNERS: "weakref.WeakSet[RoutineRunner]" = weakref.WeakSet()


def routine_prim_placement(
    config: CommandRoutinePlannerConfig, stage: Usd.Stage
) -> list[list]:
    """The robot and every pose, via pose and control pose of *config* with its world
    transform, rounded so a prim that did not move compares equal. A moved target
    resets its IK, but a moved robot or helper pose changes nothing in the config."""
    paths = sorted(
        {
            path
            for pose in config.poses
            for path in (
                pose.prim_path,
                pose.path_options.via_pose_prim_path,
                *pose.path_options.control_pose_prim_paths,
            )
            if path
        }
        | ({config.robot_prim_path} if config.robot_prim_path else set())
    )
    placement: list[list] = []
    for path in paths:
        prim = stage.GetPrimAtPath(path)
        if not prim:
            placement.append([path, None])
            continue
        matrix = omni.usd.get_world_transform_matrix(prim)
        placement.append(
            [path, [round(matrix[row][col], 6) for row in range(4) for col in range(4)]]
        )
    return placement


@dataclass(frozen=True)
class RunTarget:
    """Where a routine runs; named fields so a swapped cell and controller cannot
    pass unnoticed."""

    api_configuration: ApiConfiguration
    cell: str
    controller: str
    motion_group: str


#: A controller by host, cell and name: two instances may name a controller alike.
ControllerKey = tuple[str, str, str]


def any_routine_running(controller: ControllerKey | None = None) -> bool:
    """A run on NOVA, or one being started, needs the timeline and the robot; with
    *controller*, only one on that controller counts."""
    return any(
        (runner.running or runner.executing)
        and (controller is None or runner.run_controller == controller)
        for runner in _RUNNERS
    )


class RoutineRunner:
    """Holds the plan NOVA returned for a routine and the run executing it.

    The plan is only executed while the routine is what was planned: a run executes
    the plan as it is, so an edit after planning would otherwise be ignored silently.
    """

    def __init__(
        self,
        *,
        get_config: Callable[[], CommandRoutinePlannerConfig],
        get_api_configuration: Callable[[], Optional[ApiConfiguration]],
        get_stream_parameters: Callable[[], Optional[tuple[str, str, str]]],
        on_planned: Callable[[Any], None],
        on_changed: Callable[[], None],
        fetch_missing_iks: Optional[Callable[[], Awaitable[list[str]]]] = None,
    ) -> None:
        _RUNNERS.add(self)
        self._executing = False
        self._get_config = get_config
        self._get_api_configuration = get_api_configuration
        self._get_stream_parameters = get_stream_parameters
        self._on_planned = on_planned
        self._on_changed = on_changed
        self._fetch_missing_iks = fetch_missing_iks
        # One plan per part; a routine that keeps its setup has one part.
        self._plans: list[Any] = []
        self._generated_paths: dict[int, list[dict]] = {}
        self._planned_fingerprint: Optional[str] = None
        self._task: Optional[asyncio.Task] = None
        self._run_id: Optional[str] = None
        # Where the run was started: Stop goes there even when the selection
        # changed since.
        self._run_target: Optional[tuple[ApiConfiguration, str, str]] = None
        self._run_controller: Optional[ControllerKey] = None
        # Set when the run's progress could not be read any more; the run is kept
        # so it can still be stopped.
        self._run_lost = False
        self._stop_requested = False
        # A plan asked for while NOVA was still planning; it follows that plan.
        self._planning = False
        self._plan_again = False
        self.status = ""
        #: How the status reads: "info" while working, "success" once done,
        #: "warning" when something stopped the work.
        self.status_kind: StatusKind = "info"
        #: How far along its trajectory the running routine is, 0 to 1; None while
        #: nothing runs or the robot has not moved yet.
        self.progress: Optional[float] = None
        #: The commands of each planned part, as NOVA numbers them in a run.
        self._command_counts: list[int] = []
        # The TCP each part moves with; None for a part without one.
        self._part_tcps: list[str | None] = []
        # The part a run is started for or runs; Stop between parts names it.
        self._part_index = 0
        #: Whether the planned robot's controller is virtual, so the robot can be
        #: placed anywhere along the plan.
        self.robot_placeable = False
        # By host, cell and controller: two instances may name a controller alike.
        self._placeable_by_controller: dict[tuple[str, str, str], bool] = {}
        self._place_task: Optional[asyncio.Task] = None
        # Only the latest joints wait while a placement is out.
        self._joints_to_place: Optional[list[float]] = None

    @property
    def busy(self) -> bool:
        return self._task is not None and not self._task.done()

    @property
    def running(self) -> bool:
        return self._run_id is not None

    @property
    def controller(self) -> ControllerKey | None:
        """The controller of the selected motion group."""
        api_config = self._get_api_configuration()
        params = self._get_stream_parameters()
        if api_config is None or not params:
            return None
        return (api_config.host, params[0], params[1])

    @property
    def run_controller(self) -> ControllerKey | None:
        """The controller the run was started on, which stays the one in use when
        the card selects another motion group meanwhile; else the selected one."""
        if (self.running or self.executing) and self._run_controller is not None:
            return self._run_controller
        return self.controller

    @property
    def executing(self) -> bool:
        """Execute was pressed and the run is not over: it may still be starting."""
        return self._executing

    def can_plan(self) -> bool:
        return routines_api_available() and not self.busy and not self.running

    def _routine_fingerprint(self) -> str:
        """The routine as planned: its config, and where its via and control poses
        stand, and where the robot and the poses stand."""
        config = self._get_config()
        stage = omni.usd.get_context().get_stage()
        placement = routine_prim_placement(config, stage) if stage is not None else []
        return motion_fingerprint(config) + json.dumps(placement)

    def can_execute(self) -> bool:
        """A plan exists, nothing runs, and the routine is still what was planned."""
        return (
            bool(self._plans)
            and not self.busy
            and not self.running
            and not self._robot_runs_for_another_card()
            and self._planned_fingerprint == self._routine_fingerprint()
        )

    def _robot_runs_for_another_card(self) -> bool:
        """Only asked while this card neither runs nor starts a run, so a run found
        on the controller is another card's."""
        controller = self.controller
        return controller is not None and any_routine_running(controller)

    def generated_path_into(self, pose_index: int) -> list[dict]:
        """The steps the collision-free planner generated for the motion into the
        routine's pose *pose_index*, while the routine is still what was planned;
        empty for any other motion."""
        if self._planned_fingerprint != self._routine_fingerprint():
            return []
        return list(self._generated_paths.get(pose_index, []))

    def plan(self) -> None:
        """Plan the routine on NOVA. A playing timeline is stopped first, so the
        robot is back where the stage puts it when the new plan is shown, unless
        another card's run plays on it.

        Asked while NOVA still plans, it plans again once that plan is in, so the
        last edit is always planned."""
        if self._planning:
            self._plan_again = True
            return
        if not self.can_plan():
            return
        timeline = omni.timeline.get_timeline_interface()
        if timeline.is_playing() and not any_routine_running():
            timeline.stop()
        self._start(self._plan_routine())

    def execute(self) -> None:
        if not self.can_execute():
            return
        # A slider step still on its way would move the robot off the start again.
        self._joints_to_place = None
        if self._place_task is not None:
            self._place_task.cancel()
            self._place_task = None
        self._start(self._execute_plan())

    def stop(self) -> None:
        # The part running now may end before NOVA gets the stop; the flag keeps the
        # next part from starting then.
        self._stop_requested = True
        if self._run_id is None and self._executing and self._task is not None:
            # Still placing the robot or asking NOVA to start: the start is called
            # off, and a run NOVA starts anyway is stopped once it is known.
            self._task.cancel()
            self._report_stopped_before(self._part_index)
            return
        if self._run_id is None or self._run_target is None:
            return
        api_config, cell, controller = self._run_target
        asyncio.ensure_future(self._stop(api_config, cell, controller, self._run_id))

    def place_robot(self, joints: list[float]) -> None:
        """Place the virtual robot at *joints*, as often as the slider moves.

        One placement is out at a time; the joints that arrive meanwhile replace
        each other, so the robot follows the slider without a queue building up.
        """
        if not self.robot_placeable or self.running or self.busy:
            return
        if self._robot_runs_for_another_card():
            return
        self._joints_to_place = list(joints)
        if self._place_task is None or self._place_task.done():
            self._place_task = asyncio.ensure_future(self._place_latest())

    def destroy(self) -> None:
        """Ends the work of this card. A run on NOVA is stopped: nothing would follow
        it or offer Stop any more."""
        if self._run_id is not None and self._run_target is not None:
            api_config, cell, controller = self._run_target
            asyncio.ensure_future(
                _stop_unattended(api_config, cell, controller, self._run_id)
            )
        # The cancelled plan's done-callback must not start another one.
        self._plan_again = False
        for task in (self._task, self._place_task):
            if task is not None:
                task.cancel()
        self._task = None
        self._place_task = None
        self._run_id = None
        self._run_target = None

    def _start(self, work: Awaitable[None]) -> None:
        self._task = asyncio.ensure_future(work)
        self._task.add_done_callback(lambda _task: self._after_task())
        self._on_changed()

    def _after_task(self) -> None:
        self._on_changed()
        if self._plan_again:
            # Only now: inside the plan's own task the runner still counts as busy.
            self._plan_again = False
            self.plan()

    def _target(self) -> Optional[RunTarget]:
        api_config = self._get_api_configuration()
        params = self._get_stream_parameters()
        if api_config is None or not params:
            self.report("Select and connect a motion group first.")
            return None
        cell, controller, motion_group = params
        return RunTarget(api_config, cell, controller, motion_group)

    async def _plan_routine(self) -> None:
        self._planning = True
        try:
            await self._plan_steps()
        finally:
            self._planning = False
            self.progress = None

    def _set_step(self, progress: float, text: str) -> None:
        self.progress = progress
        self._set_status(text)

    async def _plan_steps(self) -> None:
        """Plan in steps; the progress says how many are done. The IK step shows
        its own progress, and NOVA reports none while it plans, so the bar waits
        at the last step until the plan arrives."""
        target = self._target()
        stage = omni.usd.get_context().get_stage()
        if target is None or stage is None:
            return
        api_config, cell, controller = (
            target.api_configuration,
            target.cell,
            target.controller,
        )
        if not await self._solve_missing_iks():
            return
        config = self._get_config()
        requested = self._routine_fingerprint()
        self._set_step(_PLAN_STEP_RESOLVE, "Preparing the routine for NOVA ...")
        warnings: list[str] = []
        try:
            routines = await resolved_routines_for(config, stage, warnings)
            for warning in warnings:
                carb.log_warn(
                    f"Command Routine Planner: Routine '{config.name}': {warning}"
                )
            if not routines:
                self.report("The routine has no pose to plan.")
                return
            plans = await self._plan_parts(
                routines, api_config, cell, controller, collision_free_motions(config)
            )
        except RoutineServiceError as exc:
            self.report(_located(exc, "Planning failed"))
            return
        except ROBOT_ERRORS as exc:
            # Building the routine reads the robot from NOVA and the stage.
            self.report(f"Preparing the routine for NOVA failed: {exc}")
            return
        # Asked before the check below, so an edit made while it waits is caught too.
        self.robot_placeable = await self._is_placeable(api_config, cell, controller)
        if self._routine_fingerprint() != requested:
            # Shown, the plan would stand for a routine that is no longer there.
            self._set_status(
                "The routine changed while NOVA planned it; "
                + ("it is planned again." if self._plan_again else "plan it again."),
                "warning",
            )
            return
        self._commit_plan(config, routines, plans)
        self._set_status("Planned on NOVA.", "success")

    async def _solve_missing_iks(self) -> bool:
        """Whether every pose has an IK solution; says why when not."""
        # The routine starts at the first pose's IK solution and every target
        # carries the posture of its selected one.
        if self._fetch_missing_iks is None:
            return True
        self._set_status("Calculating missing IKs ...")
        try:
            unsolved = await self._fetch_missing_iks()
        except ROBOT_ERRORS as exc:
            self.report(f"Calculating the IKs failed: {exc}")
            return False
        if unsolved:
            self.report(
                f"No IK solution for {', '.join(unsolved)}: "
                "NOVA needs a reachable posture for every pose."
            )
            return False
        return True

    def _commit_plan(
        self, config: CommandRoutinePlannerConfig, routines: list[Any], plans: list[Any]
    ) -> None:
        self._command_counts = [
            len(getattr(routine, "commands", None) or []) for routine in routines
        ]
        self._plans = plans
        self._part_tcps = [getattr(routine, "tcp", None) for routine in routines]
        self._generated_paths = generated_paths_by_pose(
            stitched_commands(plans), len(config.poses)
        )
        # The bar goes back to the planner, which fills it while the curve is drawn.
        self.progress = None
        self._on_changed()
        self._on_planned(stitched_trajectory(plans))
        # Taken after the plan is shown: showing it selects, for every pose whose
        # posture the planner picks, the IK solution the plan used. That follows
        # from this plan, so it must not count as a change that disables Execute.
        self._planned_fingerprint = self._routine_fingerprint()

    async def _plan_parts(
        self,
        routines: list[Any],
        api_config: ApiConfiguration,
        cell: str,
        controller: str,
        collision_free: int,
    ) -> list[Any]:
        """Plan each part in turn; a part starts where the plan before it ends."""
        plans: list[Any] = []
        for index, routine in enumerate(routines):
            if plans:
                routine = starting_where(routine, plans[-1])
            label = part_label(index, len(routines))
            self._set_step(
                _PLAN_STEP_REQUEST, label + planning_status(0, collision_free)
            )
            plans.append(
                await self._await_plan(
                    plan_routine(api_config, cell, routine, controller),
                    collision_free,
                    label,
                )
            )
        return plans

    async def _await_plan(
        self, request: Awaitable[Any], collision_free: int, label: str = ""
    ) -> Any:
        """NOVA says nothing while it plans, so the status counts the seconds."""
        task = asyncio.ensure_future(request)
        started = asyncio.get_running_loop().time()
        try:
            while True:
                done, _ = await asyncio.wait({task}, timeout=PLAN_TICK_S)
                if done:
                    return task.result()
                seconds = int(asyncio.get_running_loop().time() - started)
                self._set_status(label + planning_status(seconds, collision_free))
        finally:
            task.cancel()

    async def _is_placeable(
        self, api_config: ApiConfiguration, cell: str, controller: str
    ) -> bool:
        key = (api_config.host, cell, controller)
        if key not in self._placeable_by_controller:
            try:
                self._placeable_by_controller[
                    key
                ] = await get_command_routine_planner_service().is_virtual_controller(
                    api_config, cell, controller
                )
            except ROBOT_ERRORS as exc:
                # Not cached: the next plan asks again. Until then the robot counts
                # as real, which is never placed.
                carb.log_warn(f"Command Routine Planner: {exc}")
                return False
        return self._placeable_by_controller[key]

    async def _place_latest(self) -> None:
        target = self._target()
        if target is None:
            return
        play_timeline()
        try:
            # Outer loop: joints that arrive while the client closes start it again.
            while self._joints_to_place is not None and not self.busy:
                # One client and one mode check per drag; each slider step then
                # costs one request, sent as soon as the previous one returned.
                async with get_command_routine_planner_service().virtual_robot_placer(
                    target.api_configuration,
                    target.cell,
                    target.controller,
                    target.motion_group,
                ) as place:
                    # A plan or run takes the robot over: it stops placing.
                    while self._joints_to_place is not None and not self.busy:
                        joints, self._joints_to_place = self._joints_to_place, None
                        await place(joints)
        except ROBOT_ERRORS as exc:
            self._joints_to_place = None
            # Back to the ghost until the next plan, so the drag does not repeat
            # the failure on every step.
            self.robot_placeable = False
            self.report(f"Moving the robot failed: {exc}")

    async def _execute_plan(self) -> None:
        target = self._target()
        if target is None:
            return
        play_timeline()
        self._run_lost = False
        self._stop_requested = False
        self._run_controller = (
            target.api_configuration.host,
            target.cell,
            target.controller,
        )
        self._executing = True
        index = 0
        run: Any = None
        unstarted_part: Optional[int] = None
        self._part_index = 0
        starting_tcp = await self._read_controller_tcp(target)
        try:
            # Each part starts where the one before ended; one that does not
            # complete ends the routine there.
            for index in range(len(self._plans)):
                if self._stop_requested:
                    unstarted_part = index
                    break
                await self._stand_at_start(target, index)
                await self._select_part_tcp(target, index, starting_tcp)
                run = await self._run_part(target, index)
                if run_state(run) != "COMPLETED":
                    break
        except RoutineServiceError as exc:
            label = part_label(index, len(self._plans))
            self.report(label + _located(exc, "Execution failed"))
            return
        finally:
            await self._select_tcp(target, starting_tcp)
            self._executing = False
            self.progress = None
        if unstarted_part is not None:
            self._report_stopped_before(unstarted_part)
            return
        self._report_run_end(run, index)

    async def _read_controller_tcp(self, target: RunTarget) -> str | None:
        """The TCP the virtual robot has before the run, so the run can give it
        back. None for a real robot, which the run never switches."""
        if not self.robot_placeable:
            return None
        try:
            return await get_command_routine_planner_service().current_tcp(
                target.api_configuration,
                target.cell,
                target.controller,
                target.motion_group,
            )
        except ROBOT_ERRORS as exc:
            carb.log_warn(
                f"Command Routine Planner: reading the TCP of '{target.controller}' "
                f"failed, it is not restored after the run: {exc}"
            )
            return None

    async def _select_part_tcp(
        self, target: RunTarget, index: int, starting_tcp: str | None
    ) -> None:
        """Make the TCP of part *index* the current one of a virtual robot, as an
        operator changes the tool on the teach pendant between parts. A part
        without a TCP runs on the one the robot had before the run, not on the
        one the previous part chose. A flange payload of the same name becomes
        current with it."""
        tcp = self._part_tcps[index] if index < len(self._part_tcps) else None
        await self._select_tcp(target, tcp or starting_tcp)

    async def _select_tcp(self, target: RunTarget, tcp: str | None) -> None:
        """The run follows its planned joints either way, so a robot that cannot
        take the TCP, a real one or an older NOVA, runs the part all the same."""
        if not tcp or not self.robot_placeable:
            return
        try:
            await get_command_routine_planner_service().select_virtual_tcp(
                target.api_configuration,
                target.cell,
                target.controller,
                target.motion_group,
                tcp,
            )
        except ROBOT_ERRORS as exc:
            carb.log_warn(
                f"Command Routine Planner: selecting the TCP '{tcp}' on "
                f"'{target.controller}' failed, the part runs without it: {exc}"
            )

    def _report_stopped_before(self, index: int) -> None:
        waiting = f"part {index + 1}" if index > 0 else "the run"
        self._set_status(f"Execution stopped before {waiting} started.", "warning")

    def _report_run_end(self, run: Any, index: int) -> None:
        label = part_label(index, len(self._plans))
        state = run_state(run)
        if state == "FAILED":
            self.report(label + _located(run_failure(run), "The run failed"))
            return
        if state == "COMPLETED":
            self._set_status("Run completed.", "success")
            return
        self._set_status(f"{label}Run {state.lower()}.", "warning")

    async def _run_part(self, target: RunTarget, index: int) -> Any:
        self._part_index = index
        run = await self._start_run(target, self._plans[index])
        self._run_id = run.run
        self._run_target = (target.api_configuration, target.cell, target.controller)
        try:
            return await self._follow(run, index)
        finally:
            if not self._run_lost:
                self._run_id = None
                self._run_target = None

    async def _start_run(self, target: RunTarget, plan: Any) -> Any:
        """Ask NOVA to start the run. Closing the card does not cancel the request:
        NOVA may start the run anyway, and nobody could stop it then."""
        api_config, cell = target.api_configuration, target.cell
        request = asyncio.ensure_future(
            start_run(api_config, cell, target.controller, plan)
        )
        try:
            return await asyncio.shield(request)
        except asyncio.CancelledError:
            request.add_done_callback(
                lambda done: _stop_started_run(
                    done, api_config, cell, target.controller
                )
            )
            raise
        except RoutineServiceError as exc:
            if not exc.retryable:
                raise
            raise RoutineServiceError(
                f"Starting the run got no answer ({exc}). NOVA may have started it "
                "anyway; if the robot moves, stop it in the NOVA app."
            ) from exc

    async def _follow(self, run: Any, index: int) -> Any:
        """Poll *run* until it ends. A poll NOVA does not answer is asked again; after
        too many in a row the progress is given up, but the run is kept, since it may
        still be going, so Stop stays offered."""
        assert self._run_target is not None
        api_config, cell, controller = self._run_target
        lengths = [last_location(plan) for plan in self._plans]
        label = part_label(index, len(self._plans))
        unanswered = 0
        while run_state(run) not in FINAL_RUN_STATES:
            if unanswered == 0:
                self.progress = overall_progress(
                    index, run_progress(run, lengths[index]), lengths
                )
                self._set_status(label + _run_status(run, self._command_counts[index]))
            await asyncio.sleep(POLL_INTERVAL_S)
            try:
                run = await get_run(api_config, cell, controller, run.run)
                unanswered = 0
            except RoutineServiceError as exc:
                unanswered += 1
                # Whatever went wrong, the run may still be going on NOVA, so it is
                # kept and Stop stays offered.
                if not exc.retryable or unanswered > POLL_RETRIES:
                    self._run_lost = True
                    raise RoutineServiceError(
                        f"The run's progress cannot be read any more: {exc} It may "
                        "still be running; Stop sends it a stop."
                    ) from exc
                self._set_status(
                    f"No answer from NOVA, asking again ({unanswered}) ...", "warning"
                )
        return run

    async def _stand_at_start(self, target: RunTarget, index: int) -> None:
        """Have the robot at the start of part *index* before NOVA is asked to run
        it; NOVA refuses a run that starts anywhere else.

        A later part starts where the part before it ended. The controller reports
        that a little later, and may settle slightly off; the routine may also have
        been edited meanwhile, and then the remaining plans are no longer its own.
        """
        if index > 0:
            if self._planned_fingerprint != self._routine_fingerprint():
                raise RoutineServiceError(
                    "The routine changed while it ran, so its remaining parts were "
                    "not started. Plan it again."
                )
            if await self._arrives_at_start(target, index):
                return
        if self.robot_placeable:
            await self._bring_to_start(target, index)
        else:
            await self._check_at_start(target, index)

    def _start_joints(self, index: int) -> list[float]:
        return list(self._plans[index].joint_trajectory.joint_positions[0])

    async def _arrives_at_start(self, target: RunTarget, index: int) -> bool:
        start = self._start_joints(index)
        try:
            await self._wait_until_at(target, start)
        except RuntimeError:
            return False
        except ROBOT_ERRORS as exc:
            raise RoutineServiceError(
                f"Reading the robot's joints failed: {exc}"
            ) from exc
        return True

    async def _bring_to_start(self, target: RunTarget, index: int) -> None:
        """The robot is placed at the start of part *index*, not driven: a placed
        robot crosses nothing on the way. Only a virtual controller can be placed.
        """
        start = self._start_joints(index)
        self._set_status("Placing the robot at the start ...")
        try:
            await get_command_routine_planner_service().set_virtual_joint_position(
                api_configuration=target.api_configuration,
                cell=target.cell,
                controller=target.controller,
                motion_group=target.motion_group,
                joint_position=start,
            )
            await self._wait_until_at(target, start)
        except ROBOT_ERRORS as exc:
            raise RoutineServiceError(
                f"Placing the robot at the start failed: {exc}"
            ) from exc

    async def _check_at_start(self, target: RunTarget, index: int) -> None:
        """A real robot is never placed or switched to another mode: the run only
        starts when it already stands where part *index* begins."""
        start = self._start_joints(index)
        try:
            current = await self._current_joints(target)
        except ROBOT_ERRORS as exc:
            raise RoutineServiceError(
                f"Reading the robot's joints failed: {exc}"
            ) from exc
        if not _joints_match(current, start):
            raise RoutineServiceError(
                "The robot is not at the start of the plan. Only a virtual robot is "
                "placed there; move this one to the start first."
            )

    async def _current_joints(self, target: RunTarget) -> list[float]:
        return await get_current_joint_position(
            target.api_configuration,
            target.cell,
            target.controller,
            target.motion_group,
        )

    async def _wait_until_at(self, target: RunTarget, joints: list[float]) -> None:
        """The controller applies a placed state a little later."""
        deadline = asyncio.get_running_loop().time() + PLACE_TIMEOUT_S
        while True:
            current = await self._current_joints(target)
            if _joints_match(current, joints):
                return
            if asyncio.get_running_loop().time() >= deadline:
                raise RuntimeError("the controller did not report the start joints")
            await asyncio.sleep(0.1)

    async def _stop(
        self, api_config: ApiConfiguration, cell: str, controller: str, run_id: str
    ) -> None:
        try:
            await stop_run(api_config, cell, controller, run_id)
        except RoutineServiceError as exc:
            # For a lost run, NOVA not knowing it means it is over; a run still
            # followed ends through its poll, and the refusal is shown.
            if not (self._run_lost and exc.status in RUN_GONE_STATUSES):
                self.report(_located(exc, "Stopping failed"))
                return
        if self._run_lost and run_id == self._run_id:
            # Nobody polls this run any more, so its end is settled here.
            self._run_lost = False
            self._run_id = None
            self._run_target = None
            self._set_status("Run stopped.", "warning")

    def _set_status(self, text: str, kind: StatusKind = "info") -> None:
        self.status = text
        self.status_kind = kind
        self._on_changed()

    def report(self, text: str) -> None:
        """Show *text* as the status, in the log and as a warning notification."""
        carb.log_warn(f"Command Routine Planner: {text}")
        self._set_status(text, "warning")
        nm.post_notification(text, duration=6.0, status=nm.NotificationStatus.WARNING)


def play_timeline() -> None:
    # The stage robot only follows the controller while the simulation runs.
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_playing():
        timeline.play()


def _joints_match(current: list[float], wanted: list[float]) -> bool:
    """Whether the robot stands at *wanted*; a different number of joints does not."""
    return len(current) == len(wanted) and all(
        abs(now - goal) <= _AT_START_TOLERANCE for now, goal in zip(current, wanted)
    )


def _stop_started_run(
    request: asyncio.Future, api_config: ApiConfiguration, cell: str, controller: str
) -> None:
    """Stop the run a start request of a closed card created after all."""
    if request.cancelled() or request.exception() is not None:
        return
    asyncio.ensure_future(
        _stop_unattended(api_config, cell, controller, request.result().run)
    )


async def _stop_unattended(
    api_config: ApiConfiguration, cell: str, controller: str, run_id: str
) -> None:
    """Stop a run whose card is gone; there is nobody left to show a failure to."""
    try:
        await stop_run(api_config, cell, controller, run_id)
    except RoutineServiceError as exc:
        carb.log_warn(f"Command Routine Planner: stopping run {run_id} failed: {exc}")


def _located(error: RoutineServiceError, what: str) -> str:
    where = (
        f" at command {error.command_index + 1}"
        if error.command_index is not None
        else ""
    )
    return f"{what}{where}: {error}"


def collision_free_motions(config: CommandRoutinePlannerConfig) -> int:
    """The motions NOVA searches a collision-free path for: every one after the
    start whose segment keeps the check and has a collision setup, its own or the
    routine's."""
    return sum(
        1
        for pose in config.poses[1:]
        if pose.collision_check and (pose.collision_setup or config.collision_setup)
    )


def planning_status(seconds: int, collision_free: int) -> str:
    if not collision_free:
        return f"Planning on NOVA ... {seconds} s"
    motions = "motion" if collision_free == 1 else "motions"
    return (
        f"Planning on NOVA ... {seconds} s ({collision_free} collision-free {motions})"
    )


def _run_status(run: Any, command_count: int) -> str:
    index = getattr(run, "current_command_index", None)
    if run_state(run) == "PREPARING" or index is None:
        return "Preparing the run ..."
    of_total = f" of {command_count}" if command_count else ""
    if run_state(run) == RUN_STATE_PAUSED:
        return f"Paused at command {index + 1}{of_total} ..."
    return f"Running command {index + 1}{of_total} ..."


def run_progress(run: Any, last_location: float) -> Optional[float]:
    """How far the run is along the trajectory, 0 to 1; None before the robot moves."""
    location = getattr(run, "current_location", None)
    if location is None or last_location <= 0:
        return None
    return min(max(float(location) / last_location, 0.0), 1.0)
