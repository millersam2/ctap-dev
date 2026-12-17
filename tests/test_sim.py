"""The execution loop, the hindsight oracle, the preparation policy and paired runs (§8.6-8.7, §5.1, M6)."""

import json

import pytest

from ctap.core.arrivals import Arrival
from ctap.core.context import EpisodeContext
from ctap.core.dynamics import Wait
from ctap.core.events import join, schedule
from ctap.core.prep import expand
from ctap.core.state import SysState
from ctap.domains.examples.kitchen import KitchenConfig, build
from ctap.domains.pancakes import build as pancakes
from ctap.experiments.run import Job, run_world
from ctap.experiments.run import build as build_domain
from ctap.planning.planners import PLANNERS
from ctap.planning.prep import PrepConfig, PrepPolicy
from ctap.planning.solver import Solver
from ctap.sim.oracle import OraclePlanner
from ctap.sim.runner import Runner, RunnerConfig


def episode(planner, arrivals, cfg=None, **kitchen):
    d = build(KitchenConfig(**kitchen))
    releases = schedule(d, tuple(Arrival(t, "help", 0) for t in arrivals))
    p = OraclePlanner(releases) if planner == "oracle" else PLANNERS[planner]()
    return Runner(d, cfg or RunnerConfig(trace=True)).run(p, releases)


# --- the execution loop (Defs 8.1-8.2)


def test_a_request_during_an_action_joins_when_it_ends_and_is_late_from_its_arrival():
    ep = episode("myopic", [3.0])  # during the griddle [2, 10]
    opened = [e["t"] for e in ep.trace if 1 in e["open"]]
    assert opened[0] == 10.0
    (r,) = [x for x in ep.tasks if x["kind"] == "help"]
    assert r["release"] == 3.0 and r["late"] == pytest.approx(r["done"] - 3.0)


def test_the_plan_is_reused_while_nothing_arrives():
    ep = episode("myopic", [])
    searches = [e["t"] for e in ep.trace if e["searched"] and e["open"]]
    assert searches == [0.0] and ep.reuses == 2  # mix, then griddle and serve from the same plan


def test_an_arrival_ends_an_idle_wait():
    ep = episode("myopic", [50.0], end_min=60.0)  # the order is served by 11.5; the robot then idles
    assert 50.0 in [e["t"] for e in ep.trace]


def test_every_task_finishes_and_the_lateness_adds_up():
    for name in ("myopic", "end_ap", "ctap"):
        ep = episode(name, [3.0, 4.0, 20.0])
        assert len(ep.tasks) == 4 and not ep.capped
        assert ep.lateness == pytest.approx(sum(x["late"] for x in ep.tasks))
        assert ep.t_end >= 90.0 or ep.t_end == max(x["done"] for x in ep.tasks)


def test_the_cap_charges_the_cost_to_finish():
    ep = episode("myopic", [], RunnerConfig(overtime=0.0), end_min=1.0, due=5.0)  # H = 1: stops after mix
    assert ep.capped and ep.t_end == 2.0
    d = build(KitchenConfig(due=5.0))
    assert ep.cost_to_finish > 0  # the order can no longer be on time
    assert ep.lateness == pytest.approx(ep.cost_to_finish)  # not yet late at 2: only what it will accrue
    assert Solver(d).value(SysState(d.initial, ())) == 0.0


# --- the hindsight oracle (Eq 5.1)


def test_the_oracle_is_a_lower_bound_on_small_worlds():
    for world in range(4):
        rows = run_world(Job("kitchen", {"rate_per_h": "6"}, world, ("oracle", "myopic", "end_ap", "ctap")))
        oracle = rows[0]
        assert oracle["planner"] == "oracle" and oracle["budget_failures"] == 0 and oracle["illegal_moves"] == 0
        assert all(oracle["lateness"] <= r["lateness"] + 1e-9 for r in rows)


# --- the preparation policy (Def 8.4)


def open_order(due):
    """One-person pancakes with the order open, End-AP's plan for it, and the policy."""
    d = build_domain("pancakes1", {"orders": f"[[0, {due}]]"})
    sh = SysState(d.initial, ())
    for e in schedule(d, ()):
        sh = join(sh, e, d).after
    p = PLANNERS["end_ap"]()
    p.reset(EpisodeContext.of(d))
    return d, sh, p.decide(sh).plan, PrepPolicy(d, d.arrivals)


@pytest.mark.parametrize(("due", "delayed"), [(30.0, False), (12.0, True)])
def test_with_tasks_open_a_recipe_pays_for_the_delay_it_adds(due, delayed):
    """Eq 8.17: G_O = G - (L(m) + L(pi | s'_m) - L(pi | s)); with slack the delay costs nothing."""
    d, sh, plan, policy = open_order(due)
    choice = policy.choose(sh, plan)
    assert choice.names == ("glass at seat-p1",)  # one recipe; "wait at ..." is the plan's choice
    (recipe,) = [r for r in d.recipes if r.name == "glass at seat-p1"]
    expanded = expand(recipe, sh, d)
    assert expanded is not None
    acts, after = expanded
    actions = tuple(m for m in plan if not isinstance(m, Wait))
    delay = policy._lateness_during(sh, acts) + policy._replayed(after, actions) - policy._replayed(sh, actions)
    assert (delay > 0) == delayed
    assert choice.gains[0] == pytest.approx(policy.gain(sh, acts) - delay)


def test_a_chosen_recipe_runs_to_its_end():
    """Without releases the robot finishes each recipe before the planner is asked again: a glass recipe that was cut
    short would leave the glass in hand and be chosen again."""
    d = build_domain("pancakes1", {})
    releases = schedule(d, ())
    ep = Runner(d).run(PLANNERS["end_ap"](), releases)
    assert ep.prepared.count("glass at seat-p1") == 1


def test_the_preparation_cap_is_counted():
    d = pancakes()
    choice = PrepPolicy(d, d.arrivals, PrepConfig(n_prep=1)).choose(SysState(d.initial, ()))
    assert len(choice.names) == 1 and choice.capped


# --- paired runs


def test_every_planner_in_a_world_sees_the_same_requests():
    rows = run_world(Job("kitchen", {"rate_per_h": "6"}, 3, ("myopic", "ctap", "oracle")))
    assert len({r["arrivals"] for r in rows}) == 1


def test_domain_overrides_take_the_fields_type():
    d = build_domain("pancakes1", {"rate_scale": "2", "end_min": "60"})
    assert d.arrivals.end == 60.0 and len(d.routines) == 1


def test_a_request_during_an_action_is_priced_as_joining_when_it_ends():
    """Def 6.2, During an action: in world 1 the robot gives p1 water while p1 may ask again. Applied at u, the
    hypothetical request took level 2 and left a state no plan could finish (the V0* solve failed)."""
    (row,) = run_world(Job("pancakes1", {}, 1, ("ctap1",)))
    assert len(row["tasks"]) >= 2 and not row["capped"]


def test_the_multi_order_oven_bakes_orders_together():
    """kitchen_batch: one preheat serves every order, and the oven holds them all at once."""
    from ctap.core.dynamics import Wait, run

    d = build_domain("kitchen_batch", {})
    sh = SysState(d.initial, ())
    for name in ("start-oven r1", "mix r1 o1", "mix r1 o2"):
        a = d.action(name)
        assert a is not None and sh.state.satisfies_precondition(a)
        sh = run(sh, a, d.busy).after
    sh = run(sh, Wait(10.25), d.busy).after
    for name in ("load-oven r1 o1", "load-oven r1 o2"):
        a = d.action(name)
        assert a is not None and sh.state.satisfies_precondition(a)
        sh = run(sh, a, d.busy).after
    assert {"in-oven o1", "in-oven o2"} <= sh.fluents


def test_the_report_omits_an_oracle_whose_search_did_not_finish(tmp_path):
    from ctap.experiments.report import report

    base = {"domain": "kitchen", "set": {}, "arrivals": "h", "planning_seconds": 0.0, "decisions": 1, "prepared": []}
    rows = []
    for w in range(2):
        for p, late, failed in (("end_ap", 5.0, 0), ("ctap", 4.0, 0), ("oracle", 99.0, w)):
            rows.append(base | {"world": w, "planner": p, "lateness": late, "budget_failures": failed, "capped": False})
    path = tmp_path / "r.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    text = report([path])
    assert "oracle omitted" in text and "1 of 2 worlds" in text
    assert not any(line.strip().startswith("oracle ") for line in text.splitlines())


def test_the_oracle_runs_only_on_prototype_domains():
    from ctap.experiments.run import default_planners

    assert "oracle" in default_planners("kitchen") and "oracle" not in default_planners("kitchen_batch")
    with pytest.raises(ValueError, match="prototype"):
        run_world(Job("kitchen_batch", {}, 0, ("end_ap", "oracle")))
