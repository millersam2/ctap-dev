"""The end term V_AP (Eqs 8.2, 8.2a, 8.2b, 8.4): requests after the plan, priced at the end state.

From the end state s_g (nothing open, robot free) and a window [w, E):
- the first request is priced at s_g: c_1 = sum_k P_k dV_k(s_g);
- later ones at the state one service and a return later: c_2 = sum_k P_k(T) sum_i p_i sum_k' P_k' dV_k'(s_g^(1),k,i);
- both with every prepared item removed (s~_g), and each prepared item that holds earns one credit
  kappa_i = sigma_i (1 - exp(-Lambda_i)) (Eq 8.2b).

With the rate and mix piecewise constant, each segment [lo, hi) of the window contributes
exp(-Lambda(w, lo)) (1 - exp(-m)) first requests and the rest of its m = lambda (hi - lo) as later ones; with a
constant mix this is Eq 8.4. CTAP's window starts at the plan's end T (Eq 8.4); End-AP's at the decision time (Eq 8.2).
The values per state are cached on the solver's time-relative key, so only the weights are recomputed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ...core.arrivals import ArrivalModel
from ...core.domain import Domain
from ...core.dynamics import request
from ...core.state import SysState
from ..estimators.base import HYPOTHETICAL, Estimator, clamped
from ..solver import Solver, location


@dataclass(frozen=True)
class _Values:
    c1: dict[str, float]  # type -> clamped dV at s~_g
    c2: dict[tuple[str, int, str], float]  # (first type, its specific request, next type) -> clamped dV one service on
    sigma: dict[tuple[str, int], float]  # (type, specific) -> what serving it costs from s~_g (Eq 8.2b)


@dataclass(eq=False)
class EndTerm:
    domain: Domain
    estimator: Estimator
    solver: Solver
    arrivals: ArrivalModel
    _cache: dict[tuple, _Values] = field(default_factory=dict)

    def __call__(self, sh: SysState, window_start: float) -> float:
        segments = list(self.arrivals.segments(window_start, self.arrivals.end))
        if not segments:
            return 0.0
        v = self._values(sh)
        p_first = self.arrivals.P(sh.time)
        c2_by_next: dict[str, float] = {}
        for (k, i, k2), x in v.c2.items():
            w = p_first.get(k, 0.0) * self.domain.request_type(k).specific[i].prob
            c2_by_next[k2] = c2_by_next.get(k2, 0.0) + w * x

        total, before = 0.0, 0.0
        for lo, hi, lam, mix in segments:
            m = lam * (hi - lo)
            first = math.exp(-before) * (1.0 - math.exp(-m))
            c1 = sum(p * v.c1[k] for k, p in mix.items() if p > 0)
            c2 = sum(p * c2_by_next[k] for k, p in mix.items() if p > 0)
            total += first * c1 + (m - first) * c2
            before += m
        return total - self.credits(sh, v, segments)

    def credits(self, sh: SysState, v: _Values, segments: list[tuple[float, float, float, dict[str, float]]]) -> float:
        """sum_i kappa_i (Eq 8.2b) over the prepared items that hold in s_g."""
        total = 0.0
        for k_type in self.domain.request_types:
            for i, r in enumerate(k_type.specific):
                if not any(item in sh.fluents for item in r.prepared):
                    continue
                lam_i = sum(lam * (hi - lo) * mix.get(k_type.name, 0.0) * r.prob for lo, hi, lam, mix in segments)
                total += v.sigma[(k_type.name, i)] * (1.0 - math.exp(-lam_i))
        return total

    def _values(self, sh: SysState) -> _Values:
        bare = self._strip(sh)
        key = self.solver.key(bare)
        v = self._cache.get(key)
        if v is None:
            v = self._cache[key] = self._compute(bare)
        return v

    def _strip(self, sh: SysState) -> SysState:
        """s~_g: every prepared item removed (Eq 8.2b)."""
        items = frozenset(i for k in self.domain.request_types for r in k.specific for i in r.prepared)
        present = items & sh.fluents
        return SysState(self.domain.apply(sh.state, frozenset(), present), sh.open) if present else sh

    def _compute(self, bare: SysState) -> _Values:
        kinds = [k.name for k in self.domain.request_types]
        c1 = {k: clamped(self.estimator, bare, k) for k in kinds}
        place = location(bare.state, self.domain.robot)
        c2: dict[tuple[str, int, str], float] = {}
        sigma: dict[tuple[str, int], float] = {}
        for k in kinds:
            for i in range(len(self.domain.request_type(k).specific)):
                served = self.solver.solve(request(bare, k, i, HYPOTHETICAL, self.domain).after)
                sigma[(k, i)] = served.lateness
                after = served.end.state if place is None else self.solver.back(served.end.state, place)
                one_on = SysState(after, ())
                for k2 in kinds:
                    c2[(k, i, k2)] = clamped(self.estimator, one_on, k2)
        return _Values(c1, c2, sigma)
