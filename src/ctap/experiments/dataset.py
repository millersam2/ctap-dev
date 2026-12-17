"""Datasets for a learned Delta V (§8.5(c), Eq 8.14): states from episodes, labelled by exact solves.

Each row is one (state, specific request):

    {"input": EstimatorInput as JSON (the state at t_free, the hypothetical request),
     "label": {"status", "rem", "floor", "v_base", "v_plus", "dV", "residual", "expanded", "error"},
     "meta":  {"domain", "set", "world", "planner", "source", "t", "busy"}}

with dV = rem + v_plus - v_base (Eq 6.1 for one specific request, Def 6.2) and residual = v_plus - v_base - floor,
the target of softplus(r_theta). A label is exact only if both solves are optimal (status "optimal"); a failed solve
is kept with status "failed" and no values, never dropped silently. v_base is V_0^* of the state the model sees, so
it is also a label for a learned h_theta (§8.4).

States come from one of two sources:
- "queries": the states a search planner's objective asks Delta V about (on-policy for that objective);
- "trajectory": states along the executed episode, sampled uniformly in time (any planner, including the fast ones
  on domains where exact CTAP is too slow).
"""

from __future__ import annotations

import json
import random
import time
from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..core.config import doc
from ..core.domain import Domain, fluent_name
from ..core.dynamics import Outcome, at_time
from ..core.state import SysState
from ..planning.estimators import Estimator
from ..planning.estimators.base import specific_floor, when_free, with_request
from ..planning.estimators.learned import encode, key_of, to_json
from ..planning.piecewise import Linear
from ..planning.planners import make_planner
from ..planning.planners.search import SearchPlanner
from ..planning.solver import SolveError, Solver
from ..sim.runner import Runner
from ..views.text import visible
from .run import build, releases_of

SOURCES = ("queries", "trajectory")


@dataclass(frozen=True, kw_only=True)
class DatasetConfig:
    planner: str = doc("ctap", "the planner whose episodes give the states (a spec, as in `ctap run`)")
    source: str = doc("queries", f"one of {SOURCES}")
    per_minute: float = doc(1.0, "trajectory: states sampled per minute of episode")
    max_per_world: int = doc(2000, "at most this many states per world (a random subset)")
    graph: bool = doc(True, "include each input's scene graph")


@dataclass(frozen=True)
class DatasetJob:
    domain: str
    overrides: dict[str, str]
    world: int
    cfg: DatasetConfig = field(default_factory=DatasetConfig)


# --- collecting states


@dataclass(eq=False)
class Recording:
    """An estimator that records every (state, type) it is asked about, then defers to `inner`."""

    inner: Estimator
    seen: list[tuple[SysState, str]] = field(default_factory=list)
    name: str = ""
    includes_knock_on: bool = True

    def __post_init__(self) -> None:
        self.name, self.includes_knock_on = self.inner.name, self.inner.includes_knock_on

    def dV(self, sh: SysState, kind: str) -> float:
        self.seen.append((sh, kind))
        return self.inner.dV(sh, kind)

    def lower_bound(self, sh: SysState, kind: str) -> float:
        return self.inner.lower_bound(sh, kind)

    def dV_along(self, sh: SysState, kind: str, t1: float) -> Linear:
        for u in (sh.time, (sh.time + t1) / 2, t1):  # a wait piece: its ends and middle
            self.seen.append((at_time(sh, u), kind))
        return self.inner.dV_along(sh, kind, t1)


class RecordingPlanner(SearchPlanner):
    """A search planner whose objective's Delta V queries are recorded."""

    recording: Recording

    def make_estimator(self, d: Domain) -> Estimator:
        self.recording = Recording(super().make_estimator(d))
        return self.recording


@dataclass(eq=False)
class Sampler:
    """The runner's `observe` hook for trajectory states: a Poisson number of uniform times on each executed piece,
    each with a random request type."""

    rng: random.Random
    per_minute: float
    kinds: list[str]
    seen: list[tuple[SysState, str]] = field(default_factory=list)

    def __call__(self, out: Outcome) -> None:
        for p in out.pieces:
            n = _poisson(self.rng, self.per_minute * (p.t1 - p.t0))
            for u in sorted(self.rng.uniform(p.t0, p.t1) for _ in range(n)):
                self.seen.append((at_time(p.state, u), self.rng.choice(self.kinds)))


def _poisson(rng: random.Random, mean: float) -> int:
    n, t = 0, rng.expovariate(1.0)
    while t < mean:
        n, t = n + 1, t + rng.expovariate(1.0)
    return n


def collect(job: DatasetJob) -> tuple[Domain, list[tuple[SysState, str]]]:
    """The (state, type) pairs of one world's episode, at most `max_per_world`."""
    cfg = job.cfg
    assert cfg.source in SOURCES, cfg.source
    d = build(job.domain, job.overrides)
    releases = releases_of(d, job.world)
    rng = random.Random(job.world)
    seen: list[tuple[SysState, str]] = []
    if cfg.source == "queries":
        base = make_planner(cfg.planner)
        assert isinstance(base, SearchPlanner), "queries need a search planner"
        planner = RecordingPlanner(base.cfg)
        Runner(d).run(planner, releases)
        seen = planner.recording.seen
    else:
        sampler = Sampler(rng, cfg.per_minute, [k.name for k in d.request_types])
        Runner(d).run(make_planner(cfg.planner), releases, sampler)
        seen = sampler.seen
    if len(seen) > cfg.max_per_world:
        seen = rng.sample(seen, cfg.max_per_world)
    return d, seen


# --- labelling


def label(sh: SysState, kind: str, d: Domain, solver: Solver, graph: bool) -> Iterator[tuple[str, dict[str, Any]]]:
    """One row per specific request of `kind` from sh: (input key, row without meta)."""
    r, free = when_free(sh, d)
    for i, spec in enumerate(d.request_type(kind).specific):
        x = encode(free, kind, i, d, graph)
        base, plus = with_request(free, kind, i, d)
        floor = specific_floor(d, spec)
        before = solver.stats.expanded
        lab: dict[str, Any] = {"status": "optimal", "rem": r, "floor": floor}
        try:
            v_base, v_plus = solver.value(base), solver.value(plus)
            dv = v_plus - v_base
            lab |= {"v_base": v_base, "v_plus": v_plus, "dV": r + dv, "residual": dv - floor}
        except SolveError as e:
            lab |= {"status": "failed", "error": str(e)}
        lab["expanded"] = solver.stats.expanded - before
        yield key_of(x), {"input": to_json(x), "label": lab}


def build_world(job: DatasetJob) -> list[dict[str, Any]]:
    """Collect one world's states and label them (deduplicated by input)."""
    t0 = time.perf_counter()
    d, seen = collect(job)
    solver = Solver(d)
    rows, keys = [], set()
    for sh, kind in seen:
        for key, row in label(sh, kind, d, solver, job.cfg.graph):
            if key in keys:
                continue
            keys.add(key)
            row["meta"] = {
                "domain": job.domain,
                "set": job.overrides,
                "world": job.world,
                "planner": job.cfg.planner,
                "source": job.cfg.source,
                "t": sh.time,
                "busy": row["label"]["rem"] > 0,
            }
            rows.append(row)
    if rows:
        rows[0]["meta"]["seconds"] = time.perf_counter() - t0  # the world's collection and labelling time
    return rows


def run(jobs: list[DatasetJob], out: Path, workers: int = 1) -> Iterator[tuple[int, int]]:
    """Build the jobs' rows (worlds in parallel with workers > 1), appending them to `out`; yields (world, rows)."""
    out.parent.mkdir(parents=True, exist_ok=True)
    if jobs:
        d = build(jobs[0].domain, jobs[0].overrides)
        (out.parent / f"vocab_{d.name}.json").write_text(json.dumps(vocabulary(d), indent=1))
    with out.open("a") as f:
        results = map(build_world, jobs) if workers <= 1 else ProcessPoolExecutor(workers).map(build_world, jobs)
        for job, rows in zip(jobs, results, strict=True):
            for row in rows:
                f.write(json.dumps(row) + "\n")
            f.flush()
            yield job.world, len(rows)


# --- the domain's vocabulary


def vocabulary(d: Domain) -> dict[str, Any]:
    """Every name an input can contain, for fixed-size encodings: fluents, their predicates and objects, actions,
    request types with their specific requests, and the task kinds."""
    fluents: set[str] = set(d.initial.fluent_names)
    for a in (*d.actions, *d.prep_actions):
        fluents |= {fluent_name(p) for p in a.preconditions}
        fluents |= {fluent_name(f) for e in a.effects for f in e.resulting_fluents}
    for k in d.request_types:
        for r in k.specific:
            for lv in r.levels:
                fluents |= lv.goal | lv.arrival
            fluents |= set(r.prepared)
    for rt in d.routines:
        fluents |= rt.goal
    shown = visible(frozenset(fluents))
    return {
        "domain": d.name,
        "fluents": shown,
        "predicates": sorted({f.split()[0] for f in shown}),
        "objects": sorted({x for f in shown for x in f.split()[1:]}),
        "actions": sorted(a.name for a in (*d.actions, *d.prep_actions)),
        "request_types": {k.name: [r.label for r in k.specific] for k in d.request_types},
        "task_kinds": ["routine", *(k.name for k in d.request_types)],
    }
