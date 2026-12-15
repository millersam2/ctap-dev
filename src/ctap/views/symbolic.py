"""The symbolic view: the system state itself (Def 4.4), for search planners."""

from __future__ import annotations

from ..core.context import EpisodeContext
from ..core.state import SysState


class SymbolicView:
    name = "symbolic"

    def render(self, s: SysState, ctx: EpisodeContext) -> SysState:
        return s
