"""The admissible heuristic of §8.4, derived from the action model alone:

    h(s_hat) = sum_j max(0, C_j underbar - max(d_j, t))  +  h^LM-cut with costs c(a) = 1/2 lambda_0^min b_a^2.

The first term is lateness no plan can avoid (the relaxed temporal planning graph, `rtg`). The second is waiting no
plan can avoid: every plan uses one action of each landmark, and requests arriving during an action of busy time b_a
wait at least 1/2 lambda_0^min b_a^2 in expectation (Eq 5.7). It is admissible only for an objective that charges
requests during the plan (CTAP); myopic and End-AP use the first term alone (`prices_waiting=False`).

lambda_0^min is taken over [t, E), so the waiting term assumes the plan's actions start before E (§9, assumption 10).
`prices_waiting=False` is the always-admissible alternative, to be compared once the planners run (§10).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ...core.arrivals import ArrivalModel
from ...core.domain import Domain
from ...core.state import SysState, fluents_of
from .lmcut import Op, lmcut
from .rtg import RelaxedAction, earliest_times, pending_adds, relax, unavoidable_lateness


@dataclass(frozen=True)
class HParts:
    lateness: float  # unavoidable lateness of the open tasks
    waiting: float  # LM-cut with the waiting costs (0 when the objective does not price waiting)

    @property
    def total(self) -> float:
        return self.lateness + self.waiting


@dataclass(frozen=True, eq=False)
class AdmissibleHeuristic:
    """h(s_hat) for one domain and the arrival model the planner believes (A-PPP). Only search actions enter the
    relaxation: preparation-only operators never reach the search (Def 8.3)."""

    actions: tuple[RelaxedAction, ...]
    arrivals: ArrivalModel
    prices_waiting: bool = True

    @staticmethod
    def of(domain: Domain, arrivals: ArrivalModel, prices_waiting: bool = True) -> AdmissibleHeuristic:
        return AdmissibleHeuristic(relax(domain.actions, domain.busy), arrivals, prices_waiting)

    def parts(self, sh: SysState) -> HParts:
        if not sh.open:
            return HParts(0.0, 0.0)
        lateness = unavoidable_lateness(sh, earliest_times(sh.state, self.actions))
        if math.isinf(lateness) or not self.prices_waiting:
            return HParts(lateness, 0.0)
        return HParts(lateness, self.waiting(sh))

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
