"""The estimator seam: Delta V_k (Eq 6.1), its lower bound (Eq 8.13), and the clamped average over the mix (Eq 6.2).

An estimator implements `dV`, `dV_along`, `lower_bound` and `includes_knock_on`. Everything else (the clamp, the
average, the pairwise waiting term, the end term) is built on them, so a new estimator plugs into every objective
unchanged.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Protocol

from ...core.domain import Domain, SpecificRequest
from ...core.dynamics import Wait, at_time, free_at, request, run
from ...core.state import SysState
from ..piecewise import Linear, sample

HYPOTHETICAL = -1  # the task id of a request that is only imagined (Eq 6.1); real ids are >= 0


class Estimator(Protocol):
    name: str
    includes_knock_on: bool  # if False, the objective adds K_a (Eq 8.10)

    def dV(self, sh: SysState, kind: str) -> float:
        """Delta V_k(s_hat), Eq 6.1, averaged over the type's specific requests ("What a type is", §6.1)."""
        ...

    def lower_bound(self, sh: SysState, kind: str) -> float:
        """A value dV never falls below (Eq 8.13)."""
        ...

    def dV_along(self, sh: SysState, kind: str, t1: float) -> Linear:
        """Delta V_k(s_hat_u) for u in [sh.time, t1], where sh is a wait piece (robot free, nothing fires before t1),
        as a piecewise-linear function of u (§8.5, Evaluating along a step). Unclamped. An estimator without plans
        returns `sampled_along(self, sh, kind, t1)`."""
        ...


def sampled_along(est: Estimator, sh: SysState, kind: str, t1: float, tol: float = 1e-6) -> Linear:
    """dV_along by the adaptive sampler (§8.5): for estimators that have no plans to replay."""
    return sample(lambda u: est.dV(at_time(sh, u), kind), sh.time, t1, tol)


def when_free(sh: SysState, domain: Domain) -> tuple[float, SysState]:
    """(rem, s_hat at t_free): a request made during an action joins when it ends (Def 6.2, During an action), and no
    plan can act before then, so Delta V_k(s_hat_u) = rem + Delta V_k(s_hat at t_free), where the robot is free."""
    r = rem(sh, domain.robot)
    return (r, run(sh, Wait(sh.time + r), domain.busy).after) if r > 0 else (0.0, sh)


def rem(sh: SysState, robot: str) -> float:
    """Eq 8.13: the rest of the robot's current action (0 if it is free)."""
    return free_at(sh.state, robot) - sh.time


def specific_floor(domain: Domain, r: SpecificRequest) -> float:
    """floor for one specific request (Eq 8.9), from the action model: its goal cannot hold before an action that
    adds each goal fluent has run up to that effect, so the floor is, over the goal's fluents, the largest of the
    smallest such delays (the least over the request's levels).

    This equals Eq 8.9's minimum over states whenever some state lets an achieving action start at once (true for
    every domain here: water in hand at the seat); otherwise it is below it, which keeps Eq 8.13 a valid bound.
    Preparation-only operators are not counted: the search never uses them."""
    delays: dict[str, float] = {}
    for a in domain.actions:
        for e in a.effects:
            for f in e.resulting_fluents:
                name = " ".join((f.name, *f.args))
                if not f.negated:
                    delays[name] = min(delays.get(name, float("inf")), e.time)
    return min(max(delays.get(f, float("inf")) for f in lv.goal) for lv in r.levels)


def service_floor(domain: Domain, kind: str) -> float:
    """floor_k (Eq 8.9) for a type: its specific requests' floors averaged by their probabilities."""
    return sum(r.prob * specific_floor(domain, r) for r in domain.request_type(kind).specific)


def clamped(est: Estimator, sh: SysState, kind: str) -> float:
    """The safety clamp of §8.5: max(estimate, lower bound), applied per type before averaging."""
    return max(est.dV(sh, kind), est.lower_bound(sh, kind))


def dV_bar(est: Estimator, sh: SysState, mix: Mapping[str, float]) -> float:
    """Eq 6.2 with the clamp: sum_k P_k max(dV_k, lower_bound_k)."""
    return sum(p * clamped(est, sh, k) for k, p in mix.items() if p > 0)


def without_items(sh: SysState, r: SpecificRequest, domain: Domain) -> SysState:
    """s_hat with the prepared items that would serve r removed (Def 6.2: price it as if the item were not there)."""
    present = frozenset(i for i in r.prepared if i in sh.fluents)
    return SysState(domain.apply(sh.state, frozenset(), present), sh.open) if present else sh


def with_request(sh: SysState, kind: str, index: int, domain: Domain) -> tuple[SysState, SysState]:
    """(s_hat, s_hat + tau) for Eq 6.1, both without the items that would serve the request (Def 6.2). The robot must
    be free (see `when_free`)."""
    base = without_items(sh, domain.request_type(kind).specific[index], domain)
    return base, request(base, kind, index, HYPOTHETICAL, domain).after
