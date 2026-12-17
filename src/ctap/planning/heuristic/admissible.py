"""The admissible heuristic of §8.4, derived from the action model alone:

    h(s_hat) = sum_j max(0, C_j underbar - max(d_j, t))  +  h^LM-cut with costs c(a) = 1/2 lambda_0^min b_a^2.

The first term is lateness no plan can avoid (the relaxed temporal planning graph, `rtg`). The second is waiting no
plan can avoid: every plan uses one action of each landmark, and requests arriving during an action of busy time b_a
wait at least 1/2 lambda_0^min b_a^2 in expectation (Eq 5.7). It is admissible only for an objective that charges
requests during the plan (CTAP); myopic and End-AP use the first term alone (`prices_waiting=False`).

lambda_0^min is taken over [t, E), so the waiting term assumes the plan's actions start before E (§9, assumption 10).
`prices_waiting=False` is the always-admissible alternative, to be compared once the planners run (§10).

`HParts.open_time` bounds the tie-break of Eq 8.0 the same way (each open task stays open until at least its earliest
relaxed completion); a search adds tie_break * open_time to h, which keeps h admissible for score + tie-break.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ...core.arrivals import ArrivalModel
from ...core.domain import Domain
from ...core.state import SysState, fluents_of
from .lmcut import Op, lmcut
from .rtg import Graph, RelaxedAction, earliest_completion, earliest_times, pending_adds, relax, unavoidable_lateness


@dataclass(frozen=True)
class HParts:
    lateness: float  # unavoidable lateness of the open tasks
    waiting: float  # LM-cut with the waiting costs (0 when the objective does not price waiting)
    open_time: float = 0.0  # sum_j (C_j underbar - t): a lower bound on the tie-break's integral of |O| (Eq 8.0)

    @property
    def total(self) -> float:
        return self.lateness + self.waiting


@dataclass(frozen=True, eq=False)
class AdmissibleHeuristic:
    """h(s_hat) for one domain and the arrival model the planner believes (A-PPP). Only search actions enter the
    relaxation: preparation-only operators never reach the search (Def 8.3)."""

    graph: Graph
    arrivals: ArrivalModel
    prices_waiting: bool = True

    @staticmethod
    def of(domain: Domain, arrivals: ArrivalModel, prices_waiting: bool = True) -> AdmissibleHeuristic:
        return AdmissibleHeuristic(Graph.of(relax(domain.actions, domain.busy)), arrivals, prices_waiting)

    @property
    def actions(self) -> tuple[RelaxedAction, ...]:
        return self.graph.actions

    def parts(self, sh: SysState) -> HParts:
        if not sh.open:
            return HParts(0.0, 0.0)
        times = earliest_times(sh.state, self.graph)
        lateness = unavoidable_lateness(sh, times)
        open_time = sum(earliest_completion(j.goal, times, sh.time) - sh.time for j in sh.open)
        if math.isinf(lateness) or not self.prices_waiting:
            return HParts(lateness, 0.0, open_time)
        return HParts(lateness, self.waiting(sh), open_time)

    def __call__(self, sh: SysState) -> float:
        return self.parts(sh).total

    def waiting(self, sh: SysState) -> float:
        """h^LM-cut_c from s_hat: pending effects fire at no cost, so their adds count as already true."""
        lam = self.arrivals.lam0_min(sh.time)
        if lam == 0.0:
            return 0.0
        init = fluents_of(sh.state) | {f for _, f in pending_adds(sh.state)}
        goal = frozenset().union(*(j.goal for j in sh.open))
        ops = [Op(a.pre, frozenset(f for _, f in a.adds), 0.5 * lam * a.busy**2) for a in self.actions]
        return lmcut(init, goal, ops)
