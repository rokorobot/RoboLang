"""
Running a mission in simulation (RoboLang 2.0, decision 0041; spec/simulation-v1.0.md section 18).

A mission is run on the planner's side: it starts task runs one after another in ONE world with continuous time
(clarification 9), and every task run is a complete, verified run exactly as `executor.run` makes it (its own `pre`,
limits, steps and goal). The mission decides only whether to start the next run, and it never claims more than its
runs verified (M5). `run_mission` is pure and deterministic, like `run`.
"""

from __future__ import annotations
import dataclasses
from collections.abc import Container
from dataclasses import dataclass
from decimal import Decimal

from .. import ir
from ..tokens import MAX_MISSION_RUNS
from .messages import ReceivedMessage, received, undeclared_in
from .clock import S240, NoSuchTime
from .trigger import MissedTick, Schedule, StartedBy, accepted_messages, time_of_day_moment, trigger_problem
from .executor import AppliedEvent, FinalWorld, RunResult, SimulationInputError, _State, _StepFailed, _evaluate, run
from .values import Truth, duration_ms_of
from .world import TaskScript, World

COMPLETED, BOUNDED, FAILED, STOPPED = "completed", "bounded", "failed", "stopped"  # M5
S401 = "S401"  # a task cannot fit the duration bound even once (clarification 8): the mission fails before any run
S402 = "S402"  # the `until` condition is unknown (M3, fails closed): the mission stops
S011 = "S011"  # RoboLang 2.1: the `until` names a channel the world does not declare: the mission fails before any run
NO_PROGRESS = "no_progress"  # RoboLang 2.3: a failed run left the world and the clock as found, under a time bound
NO_MORE_MESSAGES = "no_more_messages"  # RoboLang 2.5: a message trigger, nothing left to wait for (open point 6)


@dataclass(frozen=True)
class MissionFailure:
    """Why a mission is `failed` or `stopped`: `code` is the failed run's own code, or S401 or S402."""

    code: str
    run: int | None  # the number of the run it concerns (the last failed run), or None before any run
    message: str | None = None


@dataclass(frozen=True)
class TaskRun:
    index: int  # 1-based, over every task run of the mission (a retry is a run, clarification 7)
    line: int  # the 1-based place of its `run` line in the mission
    attempt: int  # 1, or 2 and more for a retry
    t_start_ms: Decimal  # mission time
    task: ir.Task
    bindings: tuple[tuple[str, str], ...]
    result: RunResult
    until: str | None  # "true", "false" or "unknown" after a run that was checked, else None
    started_by: StartedBy | None = None  # RoboLang 2.5: what started the run (a mission with a trigger only)

    @property
    def verified(self) -> bool:
        return self.result.state == "SUCCEEDED"


@dataclass(frozen=True)
class MissionResult:
    mission: ir.Mission
    bindings: tuple[tuple[str, str], ...]
    outcome: str  # completed, bounded, failed or stopped
    ended_by: str  # until, run_bound, duration_bound, run_failed, retries_used, bound_with_retry, all_failed,
    #                until_unknown, cannot_fit, undeclared_channel, no_progress (2.3), no_clock, cannot_start or
    #                no_more_messages (2.5)
    failure: MissionFailure | None
    runs: tuple[TaskRun, ...]
    events_applied: tuple[AppliedEvent, ...]
    end_t_ms: Decimal
    final_world: FinalWorld
    messages: tuple[ReceivedMessage, ...] = ()  # RoboLang 2.1: every message since the mission started
    missed: tuple[MissedTick, ...] = ()  # RoboLang 2.5: the ticks a run swallowed (T3), a mission with a time trigger

    @property
    def runs_verified(self) -> int:
        return sum(1 for r in self.runs if r.verified)

    @property
    def runs_failed(self) -> int:
        return len(self.runs) - self.runs_verified


def _time_bound(condition: ir.Condition | None) -> bool:
    """`clock_time >= T` (or `>`), alone or as one operand of an `or`: an `until` that is a bound (decision 0041)."""
    if isinstance(condition, ir.Or):
        return any(_time_bound(c) for c in condition.conditions)
    return (isinstance(condition, ir.Compare) and isinstance(condition.left, ir.LiveClock)
            and condition.left.reading == "time" and condition.op in (">", ">=")
            and isinstance(condition.right, ir.TimeLit))


def mission_task(mission: ir.Mission, dated: bool = False) -> ir.Task:
    """
    The mission as a task with no steps, which is what `load_world` binds: a world file binds a mission's parameters
    in `tasks.<mission>.bindings`, or `--bind` does, as it does for a task. It is never run, except that its `until` is
    evaluated as a task's condition is (`dated`: a RoboLang 2.7 mission, whose times carry their days).
    """
    return ir.Task(mission.name, mission.parameters, (), (), (), steps=(), dated=dated)


def min_task_ms(task: ir.Task) -> Decimal:
    """
    The least time a run of `task` that succeeds can take, from its `wait for` steps alone (a `wait until` may end at
    once, a move takes no simulated time): the shortest path through the branches, one that ends in `fail` not counted.
    """
    def shortest(steps: tuple[ir.Step, ...]) -> Decimal | None:
        total = Decimal(0)
        for step in steps:
            if isinstance(step, ir.Fail):
                return None
            if isinstance(step, ir.WaitFor):
                total += duration_ms_of(step.duration)
            elif isinstance(step, ir.If):
                options = [t for t in (shortest(step.then), shortest(step.orelse)) if t is not None]
                if not options:
                    return None
                total += min(options)
            elif isinstance(step, ir.Together):  # RoboLang 2.8: the branches run at once; the block takes the longest
                times = [shortest(branch) for branch in step.branches]
                if any(t is None for t in times):
                    return None
                total += max(times)
        return total

    return shortest(task.steps) or Decimal(0)


def _faulted_step(task: ir.Task) -> int:
    """The step a test-form fault of a whole run is put on: the first one that is not an `if`."""
    return next(i for i, (_, step) in enumerate(ir.walk(task.steps), start=1) if not isinstance(step, ir.If))


def _missed(schedule: Schedule, start: Decimal, end: Decimal, number: int, max_runs: int | None,
            max_ms: Decimal | None, until_at: Decimal | None) -> list[MissedTick]:
    """
    T3, open point 8: the ticks inside a run that the bounds would still have allowed to start a run: the run count is
    not reached by this run, the tick is before the duration, and the time-of-day `until` does not hold at the tick.
    """
    if number >= (MAX_MISSION_RUNS if max_runs is None else min(max_runs, MAX_MISSION_RUNS)):
        return []
    return [MissedTick(t, number) for t in schedule.inside(start, end)
            if (max_ms is None or t < max_ms) and (until_at is None or t < until_at)]


def run_mission(document: ir.TaskIR, mission: ir.Mission, world: World, *,
                fail_runs: Container[int] | str = ()) -> MissionResult:
    """
    Run `mission` against `world` (one loaded for `mission_task(mission)`), starting its task runs from `document`.

    `fail_runs` is a test form, not a world field: the numbers of the task runs that fail ("all": every run). A failed
    run is a scripted fault on the first step of its task (S251), which changes nothing in the world.
    """
    if world.task.name != mission.name or [n for n, _ in world.task.bindings] != [p.name for p in mission.parameters]:
        raise SimulationInputError(f"the world was not loaded for mission '{mission.name}'")
    bound = dict(world.task.bindings)
    dated = tuple(map(int, document.language_version.split("."))) >= (2, 7)  # decision 0053: times carry their days
    pseudo = mission_task(mission, dated)
    tasks = []
    for line in mission.runs:
        task = document.task(line.task)
        if task is None or len(line.arguments) != len(task.parameters):
            raise SimulationInputError(f"mission '{mission.name}' runs '{line.task}', which does not match a task")
        tasks.append(task)
    repeat, failure_policy = mission.repeat, mission.on_failure
    max_runs = None if repeat is None else repeat.max_runs
    max_ms = None if repeat is None or repeat.max_duration is None else duration_ms_of(repeat.max_duration)
    until = None if repeat is None else repeat.until
    # RoboLang 2.3 (decision 0045 C10, open point 3): under a time bound, `continue` after a run that changed neither
    # the world nor the clock would repeat that run for ever (a choice that finds no candidate fails at once), so it
    # stops
    from_2_3 = tuple(map(int, document.language_version.split("."))) >= (2, 3)
    timed = (max_ms is not None or _time_bound(until)) and from_2_3
    runs: list[TaskRun] = []
    state = _State(world)
    trigger = None if repeat is None else repeat.trigger  # RoboLang 2.5 (decision 0049)
    timed = timed and trigger is None  # a trigger waits for its next start, so a failed run never repeats at once
    missed: list[MissedTick] = []
    started: dict[int, int] = {}  # index in the accepted messages -> the number of the run it started
    accepted = accepted_messages(trigger, world, state.incoming) if isinstance(trigger, ir.MessageTrigger) else []
    queue = [0]  # the next accepted message to start a run
    last_tick: list[Decimal] = []  # the tick that started the last run

    def result(outcome: str, ended_by: str, failure: MissionFailure | None = None) -> MissionResult:
        messages = received(state.incoming, world, Decimal(0), state.clock)
        if started:  # T4, T10: the record lists each message and the run it started
            numbers = {id(accepted[i]): n for i, n in started.items()}
            arrived = [e for e in state.incoming if Decimal(0) <= e.at_ms <= state.clock]
            messages = tuple(dataclasses.replace(m, started_run=numbers.get(id(e))) for m, e in zip(messages, arrived))
        return MissionResult(mission, world.task.bindings, outcome, ended_by, failure, tuple(runs),
                             tuple(state.applied), state.clock, state.freeze(), messages, tuple(missed))

    missing = undeclared_in(until, world)  # RoboLang 2.1 (decision 0043 S4, C1): fails before any run
    if missing:
        declared = ", ".join(f"'{c}'" for c in sorted(world.channels))
        return result(FAILED, "undeclared_channel", MissionFailure(
            S011, None, f"the until condition names channel '{missing[0]}', which the world does not declare "
                        f"(channels: {declared})"))

    problem = None if trigger is None else trigger_problem(trigger, until, world, dated)
    if problem is not None:  # RoboLang 2.5 (decision 0049 T8, open point 5): no run can ever start
        return result(FAILED, problem[1], MissionFailure(problem[0], None, problem[2]))
    try:  # the time at which the time-of-day part of the `until` holds does not depend on the run: found once
        until_at = time_of_day_moment(until, world, dated)
    except NoSuchTime as error:  # RoboLang 2.7 (decision 0053 D6): fails closed before any run
        return result(FAILED, "no_such_time", MissionFailure(S240, None, f"{error}: the mission fails closed"))
    schedule = Schedule(trigger, world, dated) if isinstance(trigger, ir.EveryTrigger) else None

    if max_ms is not None:  # clarification 8: a task that cannot fit even once fails before the run
        for task in tasks:
            if min_task_ms(task) > max_ms:
                return result(FAILED, "cannot_fit", MissionFailure(
                    S401, None, f"task '{task.name}' needs at least {ir.decimal_text(min_task_ms(task) / 1000)} s from "
                                f"its waits and the duration bound is {ir.decimal_text(max_ms / 1000)} s"))

    def bound_reached() -> str | None:
        if len(runs) >= (MAX_MISSION_RUNS if max_runs is None else min(max_runs, MAX_MISSION_RUNS)):
            return "run_bound"
        if max_ms is not None and state.clock >= max_ms:
            return "duration_bound"
        return None

    def last_failure() -> MissionFailure | None:
        failed = [r for r in runs if not r.verified]
        if not failed:
            return None
        return MissionFailure(failed[-1].result.failure.code, failed[-1].index)

    def until_value() -> Truth:
        state.message_origin = Decimal(0)  # C8: the until sees every message since the mission started
        state.day_origin = Decimal(0)  # 2.7 (decision 0053 point 10): a day in the until counts from the mission start
        try:
            return _evaluate(pseudo, state, bound, until)
        except _StepFailed:  # a clock reading that cannot be taken (S237, S238, S240) is unknown, as in a comparison
            return Truth.UNKNOWN

    def finish(reached: str, attempt: int = 1) -> MissionResult:
        if attempt > 1:  # a retry was pending: the mission never claims what no run verified (M5)
            return result(FAILED, "bound_with_retry", last_failure())
        if runs and not any(r.verified for r in runs):
            return result(FAILED, "all_failed", last_failure())
        return result(COMPLETED if reached == "until" else BOUNDED, reached)

    def until_check() -> MissionResult | None:
        """T6: the `until`, checked before a triggered start as it is after a run (true ends, unknown fails closed)."""
        if until is None:
            return None
        value = until_value()
        if value is Truth.TRUE:
            return finish("until")
        if value is Truth.UNKNOWN:
            return result(FAILED, "until_unknown", MissionFailure(
                S402, runs[-1].index if runs else None, "the until condition is unknown before this start, so the "
                                                        "mission stops"))
        return None

    def await_start() -> tuple[StartedBy | None, MissionResult | None]:
        """
        RoboLang 2.5 (decision 0049 T2 to T7): wait, idle, for the next tick or the next queued message. The mission
        wakes at that start, at the end of its duration and at the time its time-of-day `until` holds; at each it checks
        the `until` (T6) and then the duration (a tick at exactly the duration starts nothing, open point 7), and it
        starts a run only at a start. A message trigger with no message left to come ends `bounded` (open point 6).
        """
        while True:
            if isinstance(trigger, ir.EveryTrigger):
                try:
                    start_at = schedule.at_or_after(state.clock)
                    if last_tick and start_at <= last_tick[0]:  # a tick starts one run, even after a short run
                        start_at = schedule.after(last_tick[0])
                except NoSuchTime as error:  # RoboLang 2.7 (decision 0053 D6): a daily tick on a time that is gone
                    return None, result(FAILED, "no_such_time", MissionFailure(
                        S240, runs[-1].index if runs else None, f"{error}: the mission fails closed"))
            else:
                start_at = None if queue[0] >= len(accepted) else max(state.clock, accepted[queue[0]].at_ms)
            wakes = [t for t in (start_at, max_ms, until_at) if t is not None and t > state.clock]
            wake = state.clock if start_at == state.clock else min(wakes) if wakes else None
            if wake is None:
                return None, result(BOUNDED, NO_MORE_MESSAGES) if not runs or any(r.verified for r in runs) \
                    else result(FAILED, "all_failed", last_failure())
            state.advance(wake)
            ended = until_check()
            if ended is not None:
                return None, ended
            if max_ms is not None and state.clock >= max_ms:
                return None, finish("duration_bound")
            if wake == start_at:
                if isinstance(trigger, ir.EveryTrigger):
                    last_tick[:] = [wake]
                    return StartedBy("tick", wake), None
                event = accepted[queue[0]]
                queue[0] += 1
                return StartedBy("message", event.at_ms, event.target, event.value.text, event.value.sender), None

    while True:  # one pass through the `run` lines per turn
        for place, (line, task) in enumerate(zip(mission.runs, tasks), start=1):
            attempt = 1
            while True:
                reached = bound_reached() if repeat is not None else None
                if reached is None and len(runs) >= MAX_MISSION_RUNS:
                    reached = "run_bound"
                if reached is not None:
                    return finish(reached, attempt)
                cause = None
                if trigger is not None:  # RoboLang 2.5: a run starts at its tick or its message, a retry at once
                    cause, ended = await_start() if attempt == 1 else (StartedBy("retry", state.clock), None)
                    if ended is not None:
                        return ended
                number = len(runs) + 1
                if cause is not None and cause.kind == "message":
                    started[queue[0] - 1] = number
                bindings = tuple((p.name, bound[a]) for p, a in zip(task.parameters, line.arguments))
                faults = (_faulted_step(task),) if fail_runs == "all" or number in fail_runs else ()
                run_world = dataclasses.replace(world, task=TaskScript(task.name, bindings, faults, None))
                started_at = state.clock
                before = state.freeze() if timed else None
                outcome = run(task, run_world, state)
                entry = TaskRun(number, place, attempt, started_at, task, bindings, outcome, None, cause)
                runs.append(entry)
                if isinstance(trigger, ir.EveryTrigger):  # T3: a tick inside the run is skipped and recorded
                    try:
                        missed += _missed(schedule, started_at, state.clock, number, max_runs, max_ms, until_at)
                    except NoSuchTime:  # the next tick does not exist: the wait for the next start reports it
                        pass
                if outcome.state == "SUCCEEDED":
                    if until is not None:
                        value = until_value()
                        runs[-1] = dataclasses.replace(entry, until=value.value)
                        if value is Truth.TRUE:
                            return result(COMPLETED, "until")
                        if value is Truth.UNKNOWN:
                            return result(FAILED, "until_unknown", MissionFailure(
                                S402, number, "the until condition is unknown after this run, so the mission stops"))
                    break
                if failure_policy.policy == "stop":
                    return result(FAILED, "run_failed", last_failure())
                if failure_policy.policy == "retry":
                    if attempt > failure_policy.retries:
                        return result(FAILED, "retries_used", last_failure())
                    attempt += 1
                    continue
                if timed and state.clock == started_at and state.freeze() == before:
                    return result(FAILED, NO_PROGRESS, last_failure())  # the next run would be this one again
                break  # continue: the failed run is recorded, never counted as done, and the mission goes on
        if repeat is None:
            if not any(r.verified for r in runs):
                return result(FAILED, "all_failed", last_failure())
            return result(COMPLETED, "run_verified")
