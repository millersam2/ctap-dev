"""Planners behind one seam (`base.Planner`), selected by name (`PLANNERS["ctap"](estimator="exact")`) or by a spec
(`make_planner("ctap(estimator=learned(model=pkg.module:factory))")`)."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace

from ...core.config import parse_spec, typed
from .base import Decision, Planner
from .search import OBJECTIVES, SearchPlanner, SearchPlannerConfig


def _search(objective: str) -> Callable[..., Planner]:
    def make(**overrides: object) -> Planner:
        return SearchPlanner(replace(SearchPlannerConfig(objective=objective), **overrides))

    return make


PLANNERS: dict[str, Callable[..., Planner]] = {name: _search(name) for name in OBJECTIVES}


def make_planner(spec: str) -> Planner:
    """The planner a spec names, e.g. "ctap" or "ctap(estimator=learned(model=m:f),tol=1e-4)"."""
    name, args = parse_spec(spec)
    if name not in PLANNERS:
        raise KeyError(f"no planner {name!r}; known: {', '.join(PLANNERS)}")
    return PLANNERS[name](**typed(SearchPlannerConfig, args))


__all__ = ["PLANNERS", "Decision", "Planner", "SearchPlanner", "SearchPlannerConfig", "make_planner"]
