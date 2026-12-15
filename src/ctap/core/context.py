"""What a planner is told once per episode (Planner.reset, View.render)."""

from __future__ import annotations

from dataclasses import dataclass

from .arrivals import ArrivalModel
from .domain import Domain


@dataclass(frozen=True, eq=False)
class EpisodeContext:
    """The domain, and the arrival model the planner believes (A-PPP: the rates are known, §9; a misspecified run
    passes a different model than the one requests are drawn from)."""

    domain: Domain
    believed: ArrivalModel

    @staticmethod
    def of(domain: Domain) -> EpisodeContext:
        return EpisodeContext(domain, domain.arrivals)
