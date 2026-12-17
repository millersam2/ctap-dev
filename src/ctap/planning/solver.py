"""V_0^*: the best lateness with no arrivals (Def 6.1, Eq 8.1a), by a myopic search; and the shortest way back.

The exact estimator (§8.5(a)) and the end term (Eq 8.4) are built on these solves. Values are cached on what V_0^*
depends on (§8.5, Caching): the fluents, the pending effects relative to the clock, and the open tasks' goals with
due times relative to the clock (a task already late counts as due now: from t its lateness is C_j - t either way).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from railroad.core import Action, State

from ..core.config import doc
from ..core.domain import Domain
from ..core.dynamics import Move, Outcome, Wait, run
from ..core.lateness import open_task_cost, open_time
from ..core.prep import robot_at
from ..core.state import SysState, fluents_of, robot_free
from .heuristic import AdmissibleHeuristic
from .search import SearchConfig, is_done, search

TIE_BREAK = 1e-3  # epsilon of Eq 8.0


class SolveError(RuntimeError):
    """A deterministic solve did not reach its goal within its budget (never silently used as a value, §8.5(c))."""


@dataclass(frozen=True, kw_only=True)
class SolverConfig:
    search: SearchConfig = doc(SearchConfig(budget=50000), "the budget of each nested solve")
    key_digits: int = doc(6, "relative times in cache keys are rounded to this many decimals")


@dataclass(frozen=True)
class Solution:
    lateness: float  # V_0^*: lateness only, the tie-break excluded
    plan: tuple[Move, ...]
    end: SysState  # the state where the plan ends (nothing open, robot free)


@dataclass
class SolverStats:
    solves: int = 0
    hits: int = 0
    expanded: int = 0


class _Myopic:
    """Eq 8.1a as a search problem: each move pays the open tasks' lateness plus the tie-break; stopping is free."""

    def __init__(self, domain: Domain, h: AdmissibleHeuristic) -> None:
        self.robot, self.h = domain.robot, h

    def step_cost(self, outcome: Outcome) -> float:
        return open_task_cost(outcome) + TIE_BREAK * open_time(outcome)

    def is_goal(self, sh: SysState) -> bool:
        return is_done(sh, self.robot)

    def terminal_cost(self, sh: SysState) -> float:
        return 0.0

    def heuristic(self, sh: SysState) -> float:
        parts = self.h.parts(sh)
        return parts.total + TIE_BREAK * parts.open_time


class _Back:
    """The shortest time until `place` holds with the robot free (the walk back of Eq 8.2a)."""

    def __init__(self, robot: str, place: str) -> None:
        self.robot, self.place = robot, place

    def step_cost(self, outcome: Outcome) -> float:
        return outcome.after.time - outcome.start

    def is_goal(self, sh: SysState) -> bool:
        return self.place in fluents_of(sh.state) and robot_free(sh.state, self.robot)

    def terminal_cost(self, sh: SysState) -> float:
        return 0.0

    def heuristic(self, sh: SysState) -> float:
        return 0.0


@dataclass(eq=False)
class Solver:
    domain: Domain
    cfg: SolverConfig = field(default_factory=SolverConfig)
    stats: SolverStats = field(default_factory=SolverStats)

    def __post_init__(self) -> None:
        h = AdmissibleHeuristic.of(self.domain, self.domain.arrivals, prices_waiting=False)
        self._problem = _Myopic(self.domain, h)
        self._best: dict[tuple, tuple[float, tuple[Action, ...]]] = {}

    def key(self, sh: SysState) -> tuple:
        t, n = sh.time, self.cfg.key_digits
        pending = tuple(sorted((round(u - t, n), str(e)) for u, e in sh.state.upcoming_effects))
        tasks = tuple(sorted((tuple(sorted(j.goal)), round(max(0.0, j.due - t), n)) for j in sh.open))
        return fluents_of(sh.state), pending, tasks

    def value(self, sh: SysState) -> float:
        """V_0^*(s_hat), cached."""
        return self.best(sh)[0]

    def best(self, sh: SysState) -> tuple[float, tuple[Action, ...]]:
        """V_0^*(s_hat) and the actions of a best plan, cached. Its waits are dropped: they name absolute times, and a
        cached plan serves every clock time with the same key (`replay_asap` restores them)."""
        if is_done(sh, self.domain.robot):
            return 0.0, ()
        k = self.key(sh)
        hit = self._best.get(k)
        if hit is None:
            sol = self.solve(sh)
            hit = self._best[k] = sol.lateness, tuple(m for m in sol.plan if not isinstance(m, Wait))
        else:
            self.stats.hits += 1
        return hit

    def solve(self, sh: SysState) -> Solution:
        """The best plan with no arrivals, its lateness, and where it ends."""
        r = search(sh, self._problem, self.domain, self.cfg.search)
        self.stats.solves += 1
        self.stats.expanded += r.expanded
        if not r.success:
            raise SolveError(f"V0* solve failed at t={sh.time:g} with {len(sh.open)} open (expanded {r.expanded})")
        lateness, end = self.replay(sh, r.plan)
        return Solution(lateness, r.plan, end)

    def replay(self, sh: SysState, plan: tuple[Move, ...]) -> tuple[float, SysState]:
        """A plan's lateness from sh (no tie-break) and the state it ends in."""
        total = 0.0
        for move in plan:
            out = run(sh, move, self.domain.busy)
            total += open_task_cost(out)
            sh = out.after
        return total, sh

    def replay_asap(self, sh: SysState, actions: tuple[Action, ...]) -> float:
        """The lateness from sh (no tie-break) of doing `actions` in order, each as soon as the robot is free and its
        preconditions hold, waiting for the next pending effect otherwise; then waiting until every task is done
        (§8.5, Eisner–Severance with plan replay)."""
        total = 0.0
        for a in (*actions, None):
            while not (sh.state.satisfies_precondition(a) if a is not None else is_done(sh, self.domain.robot)):
                times = [u for u, _ in sh.state.upcoming_effects]
                if not times:
                    raise SolveError(f"replay stuck before {a.name if a else 'the end'} at t={sh.time:g}")
                out = run(sh, Wait(max(min(times), sh.time)), self.domain.busy)
                total, sh = total + open_task_cost(out), out.after
            if a is not None:
                out = run(sh, a, self.domain.busy)
                total, sh = total + open_task_cost(out), out.after
        return total

    def back(self, s: State, place: str) -> State:
        """The state after the shortest way to make `place` (a fluent such as "at r1 counter") hold with the robot
        free, from s with nothing open."""
        sh = SysState(s, ())
        problem = _Back(self.domain.robot, place)
        if problem.is_goal(sh):
            return s
        r = search(sh, problem, self.domain, self.cfg.search)
        if not r.success:
            raise SolveError(f"no way back to {place!r} from t={s.time:g}")
        return self.replay(sh, r.plan)[1].state


def location(s: State, robot: str) -> str | None:
    """The robot's location fluent in s ("at r1 counter"), if the domain has one."""
    place = robot_at(s, robot)
    return None if place is None else f"at {robot} {place}"
