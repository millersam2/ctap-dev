"""The execution loop (§8.6, Defs 8.1-8.2): one episode of one planner on one world's releases.

At each decision epoch (the robot is free):
1. releases up to now join O (Def 8.1 item 1: during an action they joined when it ended; an arrival exactly at an
   epoch counts as before the decision); a request a prepared item serves is done at once;
2. the planner is asked again if anything was released since the last decision or its plan ran out; otherwise the
   rest of its plan is followed (item 2); a budget-limited search's partial plan is used and counted (item 3);
3. the preparation policy runs before the next step (§8.7: greedily when nothing is open, at most one recipe before
   the plan otherwise), for every planner but myopic and the oracle (the oracle prepares in its own plan);
4. the next move runs; a wait ends early when a release comes. With nothing to do the robot waits for the next
   release or pending effect (item 5).
The clock is frozen while the planner decides (item 4). The episode ends at T_end, the first time t >= E with nothing
open and the robot free; at the safety cap H = E + overtime the tasks still open are charged R = V_0^* (Eq 8.15).
"""

from __future__ import annotations

import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field

from ..core.config import doc
from ..core.context import EpisodeContext
from ..core.domain import Domain
from ..core.dynamics import Move, Outcome, Wait, done_now, run
from ..core.events import Release, join
from ..core.lateness import lateness
from ..core.state import SysState, Task, robot_free
from ..planning.planners.base import Planner
from ..planning.prep import PrepConfig, PrepPolicy
from ..planning.solver import Solver
from ..views import make_view

NO_PREP = ("myopic", "oracle")  # myopic does not prepare (§8.7); the oracle prepares in its own plan


@dataclass(frozen=True, kw_only=True)
class RunnerConfig:
    overtime: float = doc(120.0, "the safety cap is H = E + overtime (Def 8.2)")
    prep: PrepConfig = doc(PrepConfig(), "the preparation policy (§8.7)")
    trace: bool = doc(False, "record every epoch in the result")


@dataclass
class Episode:
    """What one episode records (written as one JSON line by the experiments)."""

    planner: str
    lateness: float = 0.0  # total, including R at the cap
    tasks: list[dict] = field(default_factory=list)  # per task: id, kind, release, due, done, lateness
    t_end: float = 0.0
    decisions: int = 0  # epochs at which the planner was asked
    reuses: int = 0  # epochs that followed the rest of the plan (Def 8.1 item 2)
    budget_failures: int = 0  # decisions that used a partial plan (Def 8.1 item 3)
    planning_seconds: float = 0.0
    expanded: int = 0
    solves: int = 0
    overflows: int = 0  # requests that found every level taken (Def 4.5 item 4)
    served_on_arrival: int = 0
    prepared: list[str] = field(default_factory=list)  # recipes run, in order
    prep_capped: int = 0  # decisions at which the n_prep cap was reached (§8.7)
    capped: bool = False  # reached H (Def 8.2)
    cost_to_finish: float = 0.0  # R, if capped
    illegal_moves: int = 0
    trace: list[dict] = field(default_factory=list)


@dataclass(eq=False)
class Runner:
    domain: Domain
    cfg: RunnerConfig = field(default_factory=RunnerConfig)

    def __post_init__(self) -> None:
        self.ctx = EpisodeContext.of(self.domain)
        self._prep: PrepPolicy | None = None

    @property
    def prep(self) -> PrepPolicy:
        if self._prep is None:  # shared by every planner of this runner, so they prepare alike
            self._prep = PrepPolicy(self.domain, self.ctx.believed, self.cfg.prep)
        return self._prep

    def run(
        self, planner: Planner, releases: tuple[Release, ...], observe: Callable[[Outcome], None] | None = None
    ) -> Episode:
        """One episode; `observe` sees every executed move's outcome (its pieces), e.g. to sample states from."""
        d, ep = self.domain, Episode(planner.name)
        view = make_view(planner.view)
        prepares = planner.name not in NO_PREP
        t0 = time.perf_counter()
        planner.reset(self.ctx)  # the oracle searches here
        ep.planning_seconds += time.perf_counter() - t0
        horizon = d.arrivals.end + self.cfg.overtime
        todo = list(releases)
        plan: list[Move] = []
        prepping: list[Move] = []  # the rest of the chosen recipes: run to the end unless something is released
        released = True  # the first epoch decides
        tasks: dict[int, Task] = {}
        sh = SysState(d.initial, ())

        while True:
            t = sh.time
            while todo and todo[0].time <= t:  # Def 8.1 item 1
                j = join(sh, todo.pop(0), d)
                sh, released = j.after, True
                tasks[j.task.id] = j.task
                ep.overflows += j.overflow
                if j.served_on_arrival:
                    ep.served_on_arrival += 1
                    self._finish(ep, j.task, j.task.release)  # lateness 0 (Def 6.2)
            for task in done_now(sh):  # a goal that already holds as the task joins
                sh = SysState(sh.state, tuple(x for x in sh.open if x is not task))
                self._finish(ep, task, t)

            if not todo and not sh.open and robot_free(sh.state, d.robot) and t >= d.arrivals.end:
                ep.t_end = t
                break
            if t >= horizon:  # Def 8.2: charge what the open tasks would still cost
                ep.capped, ep.t_end = True, t
                ep.cost_to_finish = Solver(d).value(sh) if sh.open else 0.0
                ep.lateness += ep.cost_to_finish + sum(max(0.0, t - max(j.release, j.due)) for j in sh.open)
                break

            if released:
                prepping = []  # a release interrupts preparation: the planner sees the new state
            searched = False
            if not prepping:
                searched = released or not plan
                if searched:
                    plan = self._decide(planner, view.render(sh, self.ctx), ep)
                    released = False
                else:
                    ep.reuses += 1
                if prepares and (not sh.open or plan):  # §8.7: case 1 with nothing open, case 2 before the plan
                    choice = self.prep.choose(sh, tuple(plan))
                    ep.prep_capped += choice.capped
                    if choice.actions:
                        ep.prepared += choice.names
                        prepping = list(choice.actions)
                        plan = []  # the plan is searched again once they are done
            if self.cfg.trace:
                ep.trace.append(
                    {"t": t, "open": [j.id for j in sh.open], "searched": searched, "plan": _names(prepping or plan)}
                )

            if prepping:
                move = prepping.pop(0)
            else:
                move = plan.pop(0) if plan else self._idle(sh, todo, horizon)
            if not isinstance(move, Wait) and not sh.state.satisfies_precondition(move):
                ep.illegal_moves += 1  # recorded; the robot waits for the next event and the planner is asked again
                move, plan, prepping, released = self._idle(sh, todo, horizon), [], [], True
            if isinstance(move, Wait):
                nxt = todo[0].time if todo else horizon
                if nxt < move.until:  # Def 4.3: a release ends the wait; the rest of it stays in the plan
                    plan.insert(0, move)
                    move = Wait(nxt)
            out = run(sh, move, d.busy)
            if observe is not None:
                observe(out)
            for task_id, c in out.completed.items():
                self._finish(ep, tasks[task_id], c)
            sh = out.after

        ep.lateness += sum(x["late"] for x in ep.tasks)
        return ep

    def _decide(self, planner: Planner, obs: object, ep: Episode) -> list[Move]:
        t0 = time.perf_counter()  # the clock is frozen while the planner decides (Def 8.1 item 4)
        dec = planner.decide(obs)
        ep.planning_seconds += time.perf_counter() - t0
        ep.decisions += 1
        ep.expanded += _count(dec.info, "expanded")
        ep.solves += _count(dec.info, "solves")
        if dec.plan and dec.info.get("success") is False:
            ep.budget_failures += 1
        return list(dec.plan)

    def _idle(self, sh: SysState, todo: list[Release], horizon: float) -> Wait:
        """Nothing to do: wait for the next release or pending effect (Def 8.1 item 5), at most until H."""
        times = [u for u, _ in sh.state.upcoming_effects if u > sh.time]
        if todo:
            times.append(todo[0].time)
        return Wait(min(times, default=horizon))

    @staticmethod
    def _finish(ep: Episode, task: Task, done: float) -> None:
        late = lateness(task, done)
        ep.tasks.append(
            {"id": task.id, "kind": task.kind, "release": task.release, "due": task.due, "done": done, "late": late}
        )


def _count(info: Mapping[str, object], key: str) -> int:
    v = info.get(key, 0)
    return int(v) if isinstance(v, int | float) else 0


def _names(plan: list[Move]) -> list[str]:
    return [m.name for m in plan]
