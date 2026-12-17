"""Paired runs (§9, Evaluation protocol): every planner on the same worlds, each world's requests drawn from its seed
before any planner runs (common random numbers, §8.6). One JSON line per (world, planner)."""

from __future__ import annotations

import dataclasses
import json
from collections.abc import Callable, Iterator, Mapping
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

from ..core.arrivals import arrivals_hash, sample_arrivals
from ..core.config import typed
from ..core.domain import Domain
from ..core.events import Release, schedule
from ..domains.examples import kitchen, kitchen_batch
from ..domains.pancakes import build as pancakes
from ..domains.pancakes.config import PancakesConfig
from ..planning.planners import Planner, make_planner
from ..sim.oracle import OraclePlanner
from ..sim.runner import Runner, RunnerConfig


@dataclass(frozen=True)
class DomainEntry:
    config: type
    build: Callable[..., Domain]
    defaults: dict[str, object] = field(default_factory=dict)  # settings that differ from the config's defaults
    oracle: bool = False  # the hindsight oracle is run only on the small prototype domains (decided 2026-12-17)


DOMAINS: dict[str, DomainEntry] = {
    "pancakes": DomainEntry(PancakesConfig, pancakes, oracle=True),
    "pancakes1": DomainEntry(PancakesConfig, pancakes, {"n_people": 1, "orders": ((0.0, 30.0),)}, oracle=True),
    "kitchen": DomainEntry(kitchen.KitchenConfig, kitchen.build, oracle=True),
    "kitchen_batch": DomainEntry(kitchen_batch.KitchenBatchConfig, kitchen_batch.build),
}
PLANNERS_BY_DEFAULT = ("myopic", "end_ap", "ctap1", "ctap")


def default_planners(domain: str) -> tuple[str, ...]:
    """Every planner, and the oracle where the domain runs it."""
    return (*PLANNERS_BY_DEFAULT, "oracle") if DOMAINS[domain].oracle else PLANNERS_BY_DEFAULT


def build(domain: str, overrides: Mapping[str, str]) -> Domain:
    """The named domain with `--set key=value` overrides, converted to each field's type."""
    e = DOMAINS[domain]
    return e.build(e.config(**(dict(e.defaults) | typed(e.config, dict(overrides)))))


@dataclass(frozen=True)
class Job:
    domain: str
    overrides: dict[str, str]
    world: int
    planners: tuple[str, ...]
    runner: RunnerConfig = field(default_factory=RunnerConfig)


def releases_of(d: Domain, world: int) -> tuple[Release, ...]:
    goal_probs = {k.name: k.probs for k in d.request_types}
    return schedule(d, sample_arrivals(d.arrivals, goal_probs, seed=world))


def planner(spec: str, releases: tuple[Release, ...]) -> Planner:
    """A planner by spec ("ctap", "ctap(estimator=learned(model=m:f))"), or the oracle for these releases."""
    return OraclePlanner(releases) if spec == "oracle" else make_planner(spec)


def run_world(job: Job) -> list[dict]:
    """Every planner on one world: the same releases for each (the arrival hash proves it)."""
    if "oracle" in job.planners and not DOMAINS[job.domain].oracle:
        raise ValueError(
            f"the oracle is run only on the prototype domains "
            f"({', '.join(n for n, e in DOMAINS.items() if e.oracle)}): its one search over the whole episode needs "
            f"too much computation on {job.domain!r}"
        )
    d = build(job.domain, job.overrides)
    releases = releases_of(d, job.world)
    arrivals = tuple(e.arrival for e in releases if e.arrival is not None)
    runner = Runner(d, job.runner)
    rows = []
    for spec in job.planners:
        ep = runner.run(planner(spec, releases), releases)
        ep.planner = spec  # the report's row: specs of one objective are different rows
        row = {"domain": job.domain, "set": job.overrides, "world": job.world, "arrivals": arrivals_hash(arrivals)}
        rows.append(row | dataclasses.asdict(ep))
    return rows


def run(jobs: list[Job], out: Path, workers: int = 1) -> Iterator[dict]:
    """Run the jobs (worlds in parallel with workers > 1), appending each row to `out` as it finishes."""
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("a") as f:
        results = map(run_world, jobs) if workers <= 1 else ProcessPoolExecutor(workers).map(run_world, jobs)
        for rows in results:
            for row in rows:
                f.write(json.dumps(row) + "\n")
                f.flush()
                yield row
