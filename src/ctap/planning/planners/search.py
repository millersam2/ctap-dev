"""Search planners (§8): myopic, End-AP, CTAP-1 and CTAP, one search over system states with different objectives.

Each decision searches from the observed system state for a plan that finishes every open task (Def 8.1 item 2),
scored by the chosen objective, with the admissible heuristic of §8.4 (its waiting term only for objectives that
price requests during the plan).
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

from ...core.config import doc
from ...core.context import EpisodeContext
from ...core.domain import Domain
from ...core.state import SysState
from ..estimators import Estimator, make_estimator
from ..heuristic import AdmissibleHeuristic
from ..objectives.base import Bound, Objective
from ..objectives.ctap import CTAP
from ..objectives.end_ap import EndAP
from ..objectives.end_term import EndTerm
from ..objectives.interruption import Interruption
from ..objectives.myopic import Myopic
from ..search import SearchConfig, is_done, search
from ..solver import Solver, SolverConfig
from .base import Decision

OBJECTIVES = ("myopic", "end_ap", "ctap1", "ctap")


@dataclass(frozen=True, kw_only=True)
class SearchPlannerConfig:
    objective: str = doc("ctap", f"one of {OBJECTIVES}")
    estimator: str = doc("exact", "the Delta V estimator (planning/estimators)")
    search: SearchConfig = doc(SearchConfig(), "the decision's search")
    solver: SolverConfig = doc(SolverConfig(), "the nested V0* solves")
    tol: float = doc(1e-6, "tolerance of the adaptive interruption integral (§8.5)")


@dataclass(eq=False)
class SearchPlanner:
    cfg: SearchPlannerConfig = field(default_factory=SearchPlannerConfig)
    view: str = "symbolic"

    def __post_init__(self) -> None:
        assert self.cfg.objective in OBJECTIVES, self.cfg.objective
        self.name = self.cfg.objective
        self._ctx: EpisodeContext | None = None

    def reset(self, ctx: EpisodeContext) -> None:
        d, believed = ctx.domain, ctx.believed
        self._ctx = ctx
        self.solver = Solver(d, self.cfg.solver)
        self.estimator = self.make_estimator(d)
        self.end_term = EndTerm(d, self.estimator, self.solver, believed)
        self.interruption = Interruption(d, self.estimator, believed, self.cfg.tol)
        waiting = self.cfg.objective in ("ctap1", "ctap")
        self.h = AdmissibleHeuristic.of(d, believed, prices_waiting=waiting)

    def make_estimator(self, d: Domain) -> Estimator:
        """The estimator the objective uses (a subclass may wrap it, as dataset collection does)."""
        return make_estimator(self.cfg.estimator, d, self.solver)

    def objective(self, t: float) -> Objective:
        """The objective for a decision at time t."""
        match self.cfg.objective:
            case "myopic":
                return Myopic()
            case "end_ap":
                return EndAP(self.end_term, t)
            case name:
                return CTAP(self.interruption, self.end_term, first_order=name == "ctap1")

    def decide(self, obs: object) -> Decision:
        assert self._ctx is not None, "reset() first"
        assert isinstance(obs, SysState), "search planners read the symbolic view"
        d = self._ctx.domain
        if is_done(obs, d.robot):
            return Decision(None, (), {"empty": True})
        before = self.solver.stats.solves
        t0 = time.perf_counter()
        r = search(obs, Bound(self.objective(obs.time), self.h, d.robot), d, self.cfg.search)
        info = {
            "cost": r.cost,
            "success": r.success,
            "timed_out": r.timed_out,
            "expanded": r.expanded,
            "generated": r.generated,
            "solves": self.solver.stats.solves - before,
            "seconds": time.perf_counter() - t0,
        }
        return Decision(r.plan[0] if r.plan else None, r.plan, info)
