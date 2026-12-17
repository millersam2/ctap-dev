"""Plumbing for a learned Delta V (§8.5(c), Eq 8.14, M7): specs, the model input, datasets, the estimator."""

import json

import pytest

from ctap.core.config import parse_spec
from ctap.core.dynamics import at_time
from ctap.experiments.dataset import DatasetConfig, DatasetJob, build_world, collect, label, vocabulary
from ctap.experiments.estimator_eval import evaluate
from ctap.experiments.run import Job, build, run_world
from ctap.planning.estimators import make_estimator
from ctap.planning.estimators.base import rem, service_floor
from ctap.planning.estimators.exact import ExactEstimator
from ctap.planning.estimators.learned import (
    ConstantModel,
    LearnedEstimator,
    TableModel,
    encode,
    from_json,
    key_of,
    softplus,
    to_json,
)
from ctap.planning.planners import SearchPlanner, make_planner
from ctap.planning.search import SearchConfig
from ctap.planning.solver import Solver, SolverConfig

CONSTANT = "learned(model=ctap.planning.estimators.learned:constant,weights=0.5)"


@pytest.fixture(scope="module")
def kitchen_queries():
    """The (state, type) pairs exact CTAP asks about in kitchen world 1."""
    return collect(DatasetJob("kitchen", {}, 1, DatasetConfig(max_per_world=60)))


def test_specs_nest():
    assert parse_spec("ctap") == ("ctap", {})
    assert parse_spec(f"ctap(estimator={CONSTANT},tol=1e-4)") == ("ctap", {"estimator": CONSTANT, "tol": "1e-4"})
    planner = make_planner(f"ctap(estimator={CONSTANT},tol=1e-4)")
    assert isinstance(planner, SearchPlanner)
    assert planner.cfg.tol == 1e-4 and planner.cfg.estimator == CONSTANT


def test_the_input_round_trips_through_json(kitchen_queries):
    d, seen = kitchen_queries
    for sh, kind in seen[:20]:
        x = encode(sh if rem(sh, d.robot) == 0 else at_time(sh, sh.time), kind, 0, d, graph=True)
        y = from_json(json.loads(json.dumps(to_json(x))))
        assert key_of(y) == key_of(x) and y.scene_graph == x.scene_graph


def test_eq_8_14_adds_rem_floor_and_the_softplus(kitchen_queries):
    d, seen = kitchen_queries
    est = LearnedEstimator(d, ConstantModel(0.5))
    for sh, kind in seen:
        assert est.dV(sh, kind) == pytest.approx(rem(sh, d.robot) + service_floor(d, kind) + softplus(0.5))
        assert est.dV(sh, kind) >= est.lower_bound(sh, kind)


def test_a_table_of_exact_labels_reproduces_the_exact_estimator(kitchen_queries, tmp_path):
    """The plumbing check: with r_theta looked up from the labels, Eq 8.14 is the exact Delta V on every state."""
    d, seen = kitchen_queries
    solver = Solver(d)
    rows = [row for sh, k in seen for _, row in label(sh, k, d, solver, graph=False)]
    path = tmp_path / "k.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    learned, exact = LearnedEstimator(d, TableModel.from_files([path])), ExactEstimator(d, solver)
    for sh, kind in seen:
        assert learned.dV(sh, kind) == pytest.approx(exact.dV(sh, kind), abs=1e-9)
    assert evaluate([path], TableModel.from_files([path]))["groups"]["all"]["max"] < 1e-9


def test_labels_are_eq_6_1_and_failed_solves_are_kept(kitchen_queries):
    d, seen = kitchen_queries
    sh, kind = seen[0]
    ((_, row),) = label(sh, kind, d, Solver(d), graph=False)
    lab = row["label"]
    assert lab["status"] == "optimal"
    assert lab["dV"] == pytest.approx(ExactEstimator(d, Solver(d)).dV(sh, kind))
    assert lab["residual"] == pytest.approx(lab["dV"] - lab["rem"] - lab["floor"])
    starved = Solver(d, SolverConfig(search=SearchConfig(budget=1)))
    failed = [r["label"] for s, k in seen for _, r in label(s, k, d, starved, graph=False)]
    assert any(x["status"] == "failed" and "dV" not in x for x in failed)


def test_trajectory_datasets_come_from_any_planner():
    rows = build_world(DatasetJob("kitchen", {}, 1, DatasetConfig(planner="myopic", source="trajectory")))
    assert rows and all(r["meta"]["planner"] == "myopic" for r in rows)
    vocab = vocabulary(build("kitchen", {}))
    assert all(set(r["input"]["fluents"]) <= set(vocab["fluents"]) for r in rows)


def test_a_learned_estimator_plans_in_closed_loop():
    rows = run_world(Job("kitchen", {}, 2, ("ctap", f"ctap(estimator={CONSTANT})")))
    assert [r["planner"] for r in rows] == ["ctap", f"ctap(estimator={CONSTANT})"]
    assert len({r["arrivals"] for r in rows}) == 1 and not any(r["capped"] for r in rows)


def test_the_estimator_registry_takes_settings():
    d = collect(DatasetJob("kitchen", {}, 0, DatasetConfig(max_per_world=1)))[0]
    assert isinstance(make_estimator(CONSTANT, d, Solver(d)), LearnedEstimator)
    with pytest.raises(ValueError, match="module:factory"):
        make_estimator("learned", d, Solver(d))
