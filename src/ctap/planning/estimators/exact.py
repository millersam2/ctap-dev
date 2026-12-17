"""The exact estimator (§8.5(a)): Delta V_k as the difference of two optimal no-arrival solves (Eq 6.1).

Correct by definition, and the reference the other estimators are checked against. Both solves are cached by the
`Solver` (§8.5, Caching), and the baseline V_0^*(s_hat) is shared by every type that does not strip a prepared item.
Along a wait it is computed by Eisner–Severance with plan replay (§8.5).
"""

from __future__ import annotations

import operator
from collections.abc import Callable
from dataclasses import dataclass, field

from railroad.core import Action

from ...core.domain import Domain
from ...core.dynamics import at_time
from ...core.state import SysState
from ..piecewise import Linear, lower, sample
from ..solver import SolveError, Solver
from .base import rem, service_floor, when_free, with_request

MAX_PLANS = 50  # a guard: each round of Eisner–Severance adds a plan, and a piece has few


@dataclass(eq=False)
class ExactEstimator:
    domain: Domain
    solver: Solver
    name: str = "exact"
    includes_knock_on: bool = True
    tol: float = 1e-6
    _floors: dict[str, float] = field(default_factory=dict)

    def dV(self, sh: SysState, kind: str) -> float:
        total, sh = when_free(sh, self.domain)  # the request is late through rem, then priced from t_free
        for i, r in enumerate(self.domain.request_type(kind).specific):
            base, plus = with_request(sh, kind, i, self.domain)
            total += r.prob * (self.solver.value(plus) - self.solver.value(base))
        return total

    def dV_along(self, sh: SysState, kind: str, t1: float) -> Linear:
        total = Linear.constant(0.0, sh.time, t1)
        for i, r in enumerate(self.domain.request_type(kind).specific):
            plus = self._value_along(lambda u, i=i: self._pair(sh, u, kind, i)[1], sh.time, t1)
            base = self._value_along(lambda u, i=i: self._pair(sh, u, kind, i)[0], sh.time, t1)
            total = total.combine(plus.combine(base, operator.sub), lambda x, y, p=r.prob: x + p * y)
        return total

    def lower_bound(self, sh: SysState, kind: str) -> float:
        if kind not in self._floors:
            self._floors[kind] = service_floor(self.domain, kind)
        return rem(sh, self.domain.robot) + self._floors[kind]

    def _value_along(self, state_at: Callable[[float], SysState], a: float, b: float) -> Linear:
        """V_0^*(state_at(u)) for u in [a, b], with each open task's lateness counted from its due time (the part
        before u is the same for every plan and cancels in Eq 6.1), by Eisner–Severance with plan replay (§8.5)."""
        plans: dict[tuple[Action, ...], Linear] = {}

        def solve_at(u: float) -> float:
            sh = state_at(u)
            v, actions = self.solver.best(sh)
            if actions not in plans:
                plans[actions] = sample(lambda x: self._replayed(state_at(x), actions), a, b, self.tol)
                if abs(plans[actions](u) - _from_due(sh, v)) > 1e-6 * (1 + abs(v)):  # replay must reproduce the solve
                    raise SolveError(f"replay of a best plan at t={u:g} differs from its solve")
            return _from_due(sh, v)

        checked = {a, b}
        for u in checked:
            solve_at(u)
        for _ in range(MAX_PLANS):
            env, switches = lower(plans.values())
            new = [x for x in switches if x not in checked]
            checked.update(new)
            cheaper = [solve_at(x) < env(x) - self.tol for x in new]  # solve every new switch before deciding
            if not any(cheaper):
                return env
        raise SolveError(f"Eisner–Severance did not settle on [{a:g}, {b:g}] within {MAX_PLANS} rounds")

    def _pair(self, sh: SysState, u: float, kind: str, i: int) -> tuple[SysState, SysState]:
        return with_request(at_time(sh, u), kind, i, self.domain)

    def _replayed(self, sh: SysState, actions: tuple[Action, ...]) -> float:
        return _from_due(sh, self.solver.replay_asap(sh, actions))


def _from_due(sh: SysState, lateness_from_now: float) -> float:
    """Lateness counted from due times rather than from now: add what the open tasks have already accrued."""
    return lateness_from_now + sum(max(0.0, sh.time - j.due) for j in sh.open)
