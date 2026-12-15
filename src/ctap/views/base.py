"""The observation seam: a View renders the true system state in the form a planner consumes.

Planners declare a view by name ("symbolic", "scene_graph", "text"); the runner renders it with `View.render`.
"""

from __future__ import annotations

from typing import Protocol

from ..core.context import EpisodeContext
from ..core.state import SysState


class View(Protocol):
    name: str

    def render(self, s: SysState, ctx: EpisodeContext) -> object: ...
