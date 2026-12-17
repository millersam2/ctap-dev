"""The adapter between railroad's `ctap_search` (C++) and the Python side: system states, step costs, the goal (§8.4).

`search(root, problem, domain)` runs A* (focal search when epsilon > 0) over system states. The C++ search generates
the moves (applicable actions, waits until pending effects, the waits this adapter names) and keeps the dominance
tables (Eq 8.12); every cost comes from the `Problem`, which sees each move's `Outcome` (its pieces, Eq 4.4).

Waits end at events (Def 4.3): pending effects (named by the C++ search) and the open tasks' deadlines (named here).
A search that knows the future (the hindsight oracle, Eq 5.1) passes `Releases`, which add tasks as moves pass their
release times.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Protocol

from railroad._bindings import ctap_search
from railroad.core import Action, State

from ..core.config import doc
from ..core.domain import Domain
from ..core.dynamics import Move, Outcome, Wait, run
from ..core.state import SysState, robot_free

_MASK = (1 << 64) - 1


class Problem(Protocol):
    """What one search optimizes: the step cost of a move, the goal, the cost of stopping there, and h."""

    def step_cost(self, outcome: Outcome) -> float: ...
    def is_goal(self, sh: SysState) -> bool: ...
    def terminal_cost(self, sh: SysState) -> float: ...
    def heuristic(self, sh: SysState) -> float: ...


class Releases(Protocol):
    """Tasks released during the search (the oracle): they join after each move, and are waits' end times too."""

    def join(self, outcome: Outcome) -> tuple[SysState, float]:
        """The state after the move with the releases it passed joined, and their lateness before joining."""
        ...

    def times(self, sh: SysState) -> list[float]:
        """Release times still to come: a wait may end at one."""
        ...

    def key(self, sh: SysState) -> int:
        """What has been released by sh: copies compare only if equal (a later copy may have served a release)."""
        ...


@dataclass(frozen=True, kw_only=True)
class SearchConfig:
    budget: int = doc(20000, "node expansions per search")
    epsilon: float = doc(0.0, "focal bound; 0 is A*")
    seconds: float = doc(-1.0, "wall-clock budget per search; < 0: none")


@dataclass(frozen=True)
class SearchResult:
    plan: tuple[Move, ...]
    cost: float
    success: bool  # a goal was reached (else: the best partial plan, Def 8.1 item 3)
    timed_out: bool
    expanded: int
    generated: int
    info: Mapping[str, float] = field(default_factory=dict)


@dataclass(frozen=True, eq=False)
class _Node:
    """A search node's handle: the system state, and the move's outcome that reached it (None at the root)."""

    sh: SysState
    outcome: Outcome | None
    joined_late: float = 0.0  # lateness of tasks released during the move, before they joined (Releases)

    @property
    def state(self) -> State:
        return self.sh.state


class _Model:
    """The callbacks `ctap_search` calls (see ctap_search.hpp)."""

    def __init__(self, problem: Problem, domain: Domain, releases: Releases | None) -> None:
        self.problem, self.busy, self.robot, self.releases = problem, dict(domain.busy), domain.robot, releases

    def make(self, parent: _Node, move: Action | float, state: State) -> _Node:
        out = run(parent.sh, move if isinstance(move, Action) else Wait(float(move)), self.busy)
        if self.releases is None:
            return _Node(out.after, out)
        return _Node(*_joined(self.releases, out))

    def step_cost(self, s: _Node, move: Action | float, s2: _Node) -> float:
        assert s2.outcome is not None
        return self.problem.step_cost(s2.outcome) + s2.joined_late

    def idle_cost(self, s: _Node, t0: float, t1: float) -> float:
        """The cost of waiting from t0 to t1 in s's world state (Eq 8.12): s was reached at t1, and an equal-keyed
        copy at t0 has the same fluents, pending effects and open tasks."""
        earlier = SysState(State(t0, s.state.fluents, s.state.upcoming_effects), s.sh.open)
        return self.problem.step_cost(run(earlier, Wait(t1), self.busy))

    def heuristic(self, s: _Node) -> float:
        return self.problem.heuristic(s.sh)

    def is_goal(self, s: _Node) -> bool:
        return self.problem.is_goal(s.sh)

    def terminal_cost(self, s: _Node) -> float:
        return self.problem.terminal_cost(s.sh)

    def key_extra(self, s: _Node) -> int:
        """The open tasks, by id (Eq 8.12 compares copies with the same open tasks)."""
        released = 0 if self.releases is None else self.releases.key(s.sh)
        return hash((frozenset(j.id for j in s.sh.open), released)) & _MASK

    def wait_times(self, s: _Node) -> list[float]:
        t = s.sh.time
        later = [] if self.releases is None else self.releases.times(s.sh)
        return sorted({j.due for j in s.sh.open if j.due > t} | set(later))


def _joined(releases: Releases, out: Outcome) -> tuple[SysState, Outcome, float]:
    after, late = releases.join(out)
    return after, out, late


def search(
    root: SysState,
    problem: Problem,
    domain: Domain,
    cfg: SearchConfig | None = None,
    releases: Releases | None = None,
    actions: tuple[Action, ...] | None = None,
) -> SearchResult:
    """The best plan from root for `problem`; `actions` defaults to the domain's search actions (the oracle adds the
    preparation-only ones)."""
    cfg = cfg or SearchConfig()
    if math.isinf(problem.heuristic(root)):  # the goal cannot be reached even without deletes
        return SearchResult((), math.inf, False, False, 0, 0)
    acts = list(domain.actions if actions is None else actions)
    model = _Model(problem, domain, releases)
    r = ctap_search(_Node(root, None), acts, model, cfg.budget, cfg.epsilon, cfg.seconds)
    plan = tuple(Wait(m) if isinstance(m, float) else m for m in r["plan"])
    return SearchResult(plan, r["cost"], r["success"], r["timed_out"], r["expanded"], r["generated"])


def is_done(sh: SysState, robot: str) -> bool:
    """The search's goal for every objective (Eq 8.6b): nothing open and the robot free."""
    return not sh.open and robot_free(sh.state, robot)
