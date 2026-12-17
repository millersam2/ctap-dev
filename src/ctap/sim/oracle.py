"""The hindsight oracle (§5.1, Eq 5.1): one search that knows every release of the episode in advance.

Releases join as the plan's moves pass them, under the execution loop's rule (Def 8.1 item 1: during an action, when
it ends), and the oracle may use preparation-only operators (preparing before a release is allowed). Its plan is then
run by the same execution loop as every planner, which scores it. With an optimal search its cost is a lower bound
on every online method; with a budget-limited one it is only a perfect-information baseline (recorded).
"""

from __future__ import annotations

import bisect
import time
from dataclasses import dataclass, field

from ..core.config import doc
from ..core.context import EpisodeContext
from ..core.domain import Domain
from ..core.dynamics import Move, Outcome, Wait, done_now, run
from ..core.events import Release, join, late_before_joining
from ..core.lateness import open_task_cost, open_time
from ..core.state import SysState
from ..planning.heuristic import AdmissibleHeuristic
from ..planning.heuristic.rtg import Graph, relax
from ..planning.planners.base import Decision
from ..planning.search import SearchConfig, is_done, search
from ..planning.solver import TIE_BREAK


@dataclass(frozen=True, kw_only=True)
class OracleConfig:
    search: SearchConfig = doc(SearchConfig(budget=200000, seconds=600.0), "the oracle's one search")


@dataclass(eq=False)
class Hindsight:
    """The episode's releases as the search's `Releases`, and Eq 5.1 as its `Problem`."""

    domain: Domain
    releases: tuple[Release, ...]
    h: AdmissibleHeuristic

    def __post_init__(self) -> None:
        self._times = [e.time for e in self.releases]

    def joined(self, sh: SysState, t0: float) -> tuple[SysState, float]:
        """sh with the releases in (t0, sh.time] joined, and their lateness before joining."""
        late = 0.0
        for e in self.releases[bisect.bisect_right(self._times, t0) : bisect.bisect_right(self._times, sh.time)]:
            j = join(sh, e, self.domain)
            sh = j.after
            if not j.served_on_arrival:
                late += late_before_joining(j.task, sh.time)
        done = done_now(sh)  # a task whose goal already holds is done as it joins
        return (SysState(sh.state, tuple(j for j in sh.open if j not in done)), late) if done else (sh, late)

    def join(self, outcome: Outcome) -> tuple[SysState, float]:
        return self.joined(outcome.after, outcome.start)

    def times(self, sh: SysState) -> list[float]:
        return self._times[bisect.bisect_right(self._times, sh.time) :]

    def key(self, sh: SysState) -> int:
        return bisect.bisect_right(self._times, sh.time)

    def step_cost(self, outcome: Outcome) -> float:
        return open_task_cost(outcome) + TIE_BREAK * open_time(outcome)

    def is_goal(self, sh: SysState) -> bool:
        return is_done(sh, self.domain.robot) and not self.times(sh)

    def terminal_cost(self, sh: SysState) -> float:
        return 0.0

    def heuristic(self, sh: SysState) -> float:
        parts = self.h.parts(sh)  # the open tasks only: releases still to come cost at least 0
        return parts.total + TIE_BREAK * parts.open_time


@dataclass(eq=False)
class OraclePlanner:
    """A planner that searched once at reset (knowing `releases`) and follows that plan."""

    releases: tuple[Release, ...]
    cfg: OracleConfig = field(default_factory=OracleConfig)
    name: str = "oracle"
    view: str = "symbolic"

    def reset(self, ctx: EpisodeContext) -> None:
        d = ctx.domain
        actions = (*d.actions, *d.prep_actions)
        h = AdmissibleHeuristic(Graph.of(relax(actions, d.busy)), ctx.believed, prices_waiting=False)
        world = Hindsight(d, self.releases, h)
        root, _ = world.joined(SysState(d.initial, ()), -1.0)
        t0 = time.perf_counter()
        r = search(root, world, d, self.cfg.search, releases=world, actions=actions)
        self.info = {
            "cost": r.cost,
            "success": r.success,
            "timed_out": r.timed_out,
            "expanded": r.expanded,
            "generated": r.generated,
            "seconds": time.perf_counter() - t0,
        }
        self._timed = self._schedule(root, r.plan, world)
        self._reported = False

    def decide(self, obs: object) -> Decision:
        """The rest of the plan from obs.time: a wait in progress continues (an arrival ended it early)."""
        assert isinstance(obs, SysState)
        t = obs.time
        rest: list[Move] = []
        for start, move in self._timed:
            if start >= t - 1e-9:
                rest.append(move)
            elif isinstance(move, Wait) and move.until > t + 1e-9:
                rest.append(move)
        info = {} if self._reported else dict(self.info)
        self._reported = True
        return Decision(rest[0] if rest else None, tuple(rest), info)

    def _schedule(self, sh: SysState, plan: tuple[Move, ...], world: Hindsight) -> list[tuple[float, Move]]:
        """Each move of the plan with its start time."""
        timed = []
        for move in plan:
            timed.append((sh.time, move))
            out = run(sh, move, world.domain.busy)
            sh = world.join(out)[0]
        return timed
