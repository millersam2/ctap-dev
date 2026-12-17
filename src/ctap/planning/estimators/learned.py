"""The learned estimator (§8.5(c), Eq 8.14) and the plumbing around a model.

    Delta V_theta(s_hat, tau_j) = rem(s_hat) + floor_j + softplus(r_theta(s_hat at t_free, tau_j))

This module supplies everything but r_theta: rem (exact, read from the pending `free` effect), floor_j (Eq 8.9),
the softplus (so the estimate never falls below the bound of Eq 8.13), the average over a type's specific requests,
`lower_bound` and `dV_along`. A model is any object with

    predict(inputs: Sequence[EstimatorInput]) -> Sequence[float]      # raw r_theta, one per input

loaded by import path (`load_model("pkg.module:factory", weights)`), so no ML library is a dependency of ctap. Its
input, `EstimatorInput`, is a plain record of the state at t_free (the robot free; the items that would serve the
request removed, Def 6.2) and the hypothetical request; `to_json` gives its JSON form, as written in datasets.
"""

from __future__ import annotations

import importlib
import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Protocol

from ...core.context import EpisodeContext
from ...core.domain import Domain, fluent_name
from ...core.state import SysState
from ...views.scene_graph import SceneGraphView
from ...views.text import visible
from ..piecewise import Linear
from ..solver import Solver
from .base import rem, sampled_along, service_floor, specific_floor, when_free, with_request

# --- the model's input


@dataclass(frozen=True)
class OpenTask:
    goal: tuple[str, ...]
    kind: str  # "routine" or a request type
    due_in: float  # due time less the clock (negative: already late)
    released_ago: float  # the clock less the release time


@dataclass(frozen=True)
class Pending:
    due_in: float  # when the effect fires, less the clock (> 0, or 0 for an effect due now)
    adds: tuple[str, ...]
    removes: tuple[str, ...]


@dataclass(frozen=True)
class EstimatorInput:
    """What r_theta sees for one (state, specific request): the state at t_free and the hypothetical request.

    Times are relative to the clock. The rates are not included (§8.5(c)): the model does not depend on how often
    requests come. `scene_graph` is the same state as the scene-graph view renders it, when asked for."""

    domain: str
    kind: str  # the request type
    specific: str  # its specific request ("water for p1")
    goal: tuple[str, ...]  # the hypothetical task's goal
    fluents: tuple[str, ...]  # visible fluents, sorted (no `not-` bookkeeping)
    pending: tuple[Pending, ...]  # effects still to fire (the robot's commitment has ended; timers remain)
    open_tasks: tuple[OpenTask, ...]
    scene_graph: dict[str, Any] | None = None


def encode(sh: SysState, kind: str, index: int, domain: Domain, graph: bool = False) -> EstimatorInput:
    """The model's input for specific request `index` of `kind` from sh, whose robot must be free (see `when_free`):
    the base state of Eq 6.1, with the items that would serve the request removed."""
    base, _ = with_request(sh, kind, index, domain)
    t = base.time
    r = domain.request_type(kind).specific[index]
    pending = []
    for u, e in sorted(base.state.upcoming_effects, key=lambda x: x[0]):
        fl = e.resulting_fluents
        adds = sorted(n for n in (fluent_name(f) for f in fl if not f.negated) if not n.startswith("not-"))
        removes = sorted(n for n in (fluent_name(f) for f in fl if f.negated) if not n.startswith("not-"))
        pending.append(Pending(round(u - t, 9), tuple(adds), tuple(removes)))
    tasks = tuple(
        sorted(
            (OpenTask(tuple(sorted(j.goal)), j.kind, round(j.due - t, 9), round(t - j.release, 9)) for j in base.open),
            key=lambda x: (x.due_in, x.goal),
        )
    )
    sg = None
    if graph:
        sg = _jsonable(asdict(SceneGraphView().render(base, EpisodeContext.of(domain))))
    return EstimatorInput(
        domain=domain.name,
        kind=kind,
        specific=r.label,
        goal=tuple(sorted(r.levels[0].goal)),
        fluents=tuple(visible(base.fluents)),
        pending=tuple(pending),
        open_tasks=tasks,
        scene_graph=sg,
    )


def to_json(x: EstimatorInput) -> dict[str, Any]:
    return _jsonable(asdict(x))


def from_json(d: Mapping[str, Any]) -> EstimatorInput:
    return EstimatorInput(
        domain=d["domain"],
        kind=d["kind"],
        specific=d["specific"],
        goal=tuple(d["goal"]),
        fluents=tuple(d["fluents"]),
        pending=tuple(Pending(p["due_in"], tuple(p["adds"]), tuple(p["removes"])) for p in d["pending"]),
        open_tasks=tuple(
            OpenTask(tuple(o["goal"]), o["kind"], o["due_in"], o["released_ago"]) for o in d["open_tasks"]
        ),
        scene_graph=d.get("scene_graph"),
    )


def key_of(x: EstimatorInput) -> str:
    """A canonical string for an input, without its scene graph (which is derived from the rest)."""
    d = to_json(x)
    d.pop("scene_graph", None)
    return json.dumps(d, sort_keys=True)


def _jsonable(x: Any) -> Any:
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, (set, frozenset)):
        return sorted(_jsonable(v) for v in x)
    return x


# --- the model seam


class ResidualModel(Protocol):
    """r_theta of Eq 8.14. `uses_graph` (optional attribute, default False) asks for `EstimatorInput.scene_graph`."""

    def predict(self, inputs: Sequence[EstimatorInput]) -> Sequence[float]:
        """Raw r_theta, one per input; the estimator applies the softplus."""
        ...


def load_model(spec: str, weights: str | None = None) -> ResidualModel:
    """`"pkg.module:factory"` -> factory(weights) (or factory() without weights)."""
    module, _, attr = spec.partition(":")
    if not attr:
        raise ValueError(f"model {spec!r} should be 'module:factory'")
    factory = getattr(importlib.import_module(module), attr)
    return factory(weights) if weights else factory()


def softplus(x: float) -> float:
    return x + math.log1p(math.exp(-x)) if x > 0 else math.log1p(math.exp(x))


def inverse_softplus(y: float) -> float:
    """The raw r_theta whose softplus is y >= 0 (a large negative number for y = 0)."""
    if y <= 0:
        return -50.0
    return y + math.log(-math.expm1(-y))


# --- the estimator


@dataclass(eq=False)
class LearnedEstimator:
    domain: Domain
    model: ResidualModel
    name: str = "learned"
    includes_knock_on: bool = True  # the labels are exact Delta V, knock-on delay included
    _floors: dict[tuple[str, int], float] = field(default_factory=dict)
    _cache: dict[str, float] = field(default_factory=dict)

    def dV(self, sh: SysState, kind: str) -> float:
        """Eq 8.14 averaged over the type's specific requests; rem exact (Def 6.2, During an action)."""
        total, free = when_free(sh, self.domain)
        specific = self.domain.request_type(kind).specific
        inputs = [encode(free, kind, i, self.domain, self._graph) for i in range(len(specific))]
        raw = self._predict(inputs)
        for i, (r, x) in enumerate(zip(specific, raw, strict=True)):
            total += r.prob * (self._floor(kind, i) + softplus(x))
        return total

    def lower_bound(self, sh: SysState, kind: str) -> float:
        return rem(sh, self.domain.robot) + service_floor(self.domain, kind)

    def dV_along(self, sh: SysState, kind: str, t1: float) -> Linear:
        return sampled_along(self, sh, kind, t1)

    @property
    def _graph(self) -> bool:
        return bool(getattr(self.model, "uses_graph", False))

    def _floor(self, kind: str, i: int) -> float:
        if (kind, i) not in self._floors:
            self._floors[kind, i] = specific_floor(self.domain, self.domain.request_type(kind).specific[i])
        return self._floors[kind, i]

    def _predict(self, inputs: list[EstimatorInput]) -> list[float]:
        keys = [key_of(x) for x in inputs]
        todo = [(k, x) for k, x in zip(keys, inputs, strict=True) if k not in self._cache]
        if todo:
            out = self.model.predict([x for _, x in todo])
            for (k, _), v in zip(todo, out, strict=True):
                self._cache[k] = float(v)
        return [self._cache[k] for k in keys]


def make_learned(domain: Domain, solver: Solver, model: str = "", weights: str | None = None) -> LearnedEstimator:
    """The registry's factory: `learned(model=pkg.module:factory,weights=path)`."""
    if not model:
        raise ValueError("the learned estimator needs model=module:factory")
    return LearnedEstimator(domain, load_model(model, weights))


# --- reference models (no ML library): for tests, baselines and checking the plumbing


@dataclass
class ConstantModel:
    """r_theta = value everywhere: Delta V = rem + floor + softplus(value), a baseline."""

    value: float = -50.0

    def predict(self, inputs: Sequence[EstimatorInput]) -> list[float]:
        return [self.value] * len(inputs)


def constant(weights: str | None = None) -> ConstantModel:
    """Factory: `learned(model=ctap.planning.estimators.learned:constant,weights=<value>)`."""
    return ConstantModel(float(weights) if weights else -50.0)


@dataclass
class TableModel:
    """Looks up each input's exact residual label in labelled datasets: Delta V_theta reproduces the exact estimator
    on every state in them (a check of the plumbing). An input not in the table raises KeyError."""

    table: dict[str, float]

    @classmethod
    def from_files(cls, paths: Sequence[str | Path]) -> TableModel:
        table = {}
        for p in paths:
            for line in Path(p).read_text().splitlines():
                row = json.loads(line)
                if row["label"]["status"] == "optimal":
                    table[key_of(from_json(row["input"]))] = inverse_softplus(max(0.0, row["label"]["residual"]))
        return cls(table)

    def predict(self, inputs: Sequence[EstimatorInput]) -> list[float]:
        return [self.table[key_of(x)] for x in inputs]


def table(weights: str | None = None) -> TableModel:
    """Factory: `learned(model=ctap.planning.estimators.learned:table,weights=a.jsonl;b.jsonl)`."""
    if not weights:
        raise ValueError("the table model needs weights=<labelled dataset files, separated by ';'>")
    return TableModel.from_files(weights.split(";"))
