"""Planners behind one seam (`base.Planner`), selected by name: `PLANNERS["ctap"](estimator="exact")`."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace

from .base import Decision, Planner
from .search import OBJECTIVES, SearchPlanner, SearchPlannerConfig


def _search(objective: str) -> Callable[..., Planner]:
    def make(**overrides: object) -> Planner:
        return SearchPlanner(replace(SearchPlannerConfig(objective=objective), **overrides))

    return make


PLANNERS: dict[str, Callable[..., Planner]] = {name: _search(name) for name in OBJECTIVES}

__all__ = ["PLANNERS", "Decision", "Planner", "SearchPlanner", "SearchPlannerConfig"]
