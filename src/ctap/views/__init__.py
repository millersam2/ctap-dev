"""Observation forms, by name (the `View` seam, views/base.py)."""

from __future__ import annotations

from collections.abc import Callable

from .base import View
from .scene_graph import SceneGraphView
from .symbolic import SymbolicView
from .text import TextView

VIEWS: dict[str, Callable[[], View]] = {
    "symbolic": SymbolicView,
    "scene_graph": SceneGraphView,
    "text": TextView,
}


def make_view(name: str) -> View:
    if name not in VIEWS:
        raise KeyError(f"unknown view {name!r}; known: {', '.join(VIEWS)}")
    return VIEWS[name]()
