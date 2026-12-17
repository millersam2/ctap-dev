"""Requests during a move: the interruption integral (Eqs 8.6, 8.6a) and the pairwise waiting term W_a (Eq 8.7).

The integral is split into the move's pieces (Eq 4.4) and, within each, into segments where lambda_0 and P_k are
constant (§8.5, Evaluating along a step). While the robot is busy, the wait for it, rem = t_free - u, is integrated
exactly and the rest of the clamped Delta V is constant, so it is evaluated once. On a wait the estimator returns
Delta V_k along the piece as a piecewise-linear function (`dV_along`), which is clamped and integrated exactly.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from ...core.arrivals import ArrivalModel
from ...core.domain import Domain
from ...core.dynamics import Outcome, Piece, Wait, free_at
from ..estimators.base import Estimator, clamped, service_floor
from ..piecewise import at_least


@dataclass(eq=False)
class Interruption:
    """The expected cost of the requests that arrive during a move, priced by an estimator."""

    domain: Domain
    estimator: Estimator
    arrivals: ArrivalModel
    tol: float = 1e-6
    _floors: dict[str, float] = field(default_factory=dict)

    def integral(self, outcome: Outcome) -> float:
        """The integral of lambda_0(u) dV_bar(s_hat_u) du over the move (Eq 8.6, or Eq 8.6a for a wait)."""
        return sum(self._piece(p) for p in outcome.pieces)

    def W(self, outcome: Outcome) -> float:
        """Eq 8.7 for an action: 1/2 Lambda_0^2 s_bar, s_bar = sum_k P_k floor_k at its start; 0 for a wait."""
        if outcome.move is None or isinstance(outcome.move, Wait):
            return 0.0
        t, t_end = outcome.start, outcome.after.time
        s_bar = sum(p * self.floor(k) for k, p in self.arrivals.P(t).items())
        return 0.5 * self.arrivals.Lam0(t, t_end) ** 2 * s_bar

    def floor(self, kind: str) -> float:
        if kind not in self._floors:
            self._floors[kind] = service_floor(self.domain, kind)
        return self._floors[kind]

    def _piece(self, p: Piece) -> float:
        t_free = free_at(p.state.state, self.domain.robot)
        segments = list(self.arrivals.segments(p.t0, p.t1))
        if t_free >= p.t1:  # busy: rem exactly, and the rest of the clamped Delta V is constant (one evaluation)
            r0 = t_free - p.t0
            kinds = {k for _, _, _, mix in segments for k, q in mix.items() if q}
            rest = {k: clamped(self.estimator, p.state, k) - r0 for k in kinds}
            total = 0.0
            for lo, hi, lam, mix in segments:
                waits = ((t_free - lo) ** 2 - (t_free - hi) ** 2) / 2
                total += lam * (waits + (hi - lo) * sum(q * rest[k] for k, q in mix.items() if q))
            return total
        assert t_free <= p.t0, "a piece ends when the robot becomes free"
        along = {
            k: at_least(self.estimator.dV_along(p.state, k, p.t1), self.estimator.lower_bound(p.state, k))
            for _, _, _, mix in segments
            for k, q in mix.items()
            if q > 0
        }
        return sum(
            lam * q * along[k].integral(lo, hi) for lo, hi, lam, mix in segments for k, q in mix.items() if q > 0
        )
