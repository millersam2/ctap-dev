"""Delta V estimators (§8.5) behind one seam (`base.Estimator`), selected by name."""

from __future__ import annotations

from collections.abc import Callable

from ...core.domain import Domain
from ..solver import Solver
from .base import Estimator, clamped, dV_bar
from .exact import ExactEstimator

ESTIMATORS: dict[str, Callable[[Domain, Solver], Estimator]] = {
    "exact": lambda domain, solver: ExactEstimator(domain, solver),
}

__all__ = ["ESTIMATORS", "Estimator", "ExactEstimator", "clamped", "dV_bar"]
