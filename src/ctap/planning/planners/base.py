"""The planner seam: the runner knows only `Planner.decide(observation) -> Decision`.

Search planners and LLM planners are peers behind it. A planner names the view it consumes; the runner renders that
view from the true system state.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Protocol

from ...core.context import EpisodeContext
from ...core.dynamics import Move


@dataclass(frozen=True)
class Decision:
    """The next move (None: nothing to do, the plan is empty), the rest of the plan for the runner to reuse when
    nothing arrives (Def 8.1 item 2), and what the planner reports (expansions, solves, budget failures, ...)."""

    move: Move | None
    plan: tuple[Move, ...] = ()
    info: Mapping[str, object] = field(default_factory=dict)


class Planner(Protocol):
    name: str
    view: str  # "symbolic" | "scene_graph" | "text"

    def reset(self, ctx: EpisodeContext) -> None: ...
    def decide(self, obs: object) -> Decision: ...
