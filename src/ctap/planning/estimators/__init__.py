"""Delta V estimators (§8.5) behind one seam (`base.Estimator`), selected by a spec: `"exact"`, or
`"learned(model=pkg.module:factory,weights=path)"`."""

from __future__ import annotations

from collections.abc import Callable

from ...core.config import parse_spec
from ...core.domain import Domain
from ..solver import Solver
from .base import Estimator, clamped, dV_bar
from .exact import ExactEstimator
from .learned import LearnedEstimator, make_learned

ESTIMATORS: dict[str, Callable[..., Estimator]] = {
    "exact": lambda domain, solver: ExactEstimator(domain, solver),
    "learned": make_learned,
}


def make_estimator(spec: str, domain: Domain, solver: Solver) -> Estimator:
    """The estimator a spec names, with its settings as keyword arguments."""
    name, args = parse_spec(spec)
    if name not in ESTIMATORS:
        raise KeyError(f"no estimator {name!r}; known: {', '.join(ESTIMATORS)}")
    return ESTIMATORS[name](domain, solver, **args)


__all__ = ["ESTIMATORS", "Estimator", "ExactEstimator", "LearnedEstimator", "clamped", "dV_bar", "make_estimator"]
