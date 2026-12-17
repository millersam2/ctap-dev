"""The search adapter, V0* solves, the exact estimator, the objectives and the search planners (§8, M5)."""

import itertools
import math
import random

import pytest
from railroad.core import State

from ctap.core.context import EpisodeContext
from ctap.core.dynamics import Wait, at_time, free_at, run
from ctap.core.state import SysState, Task, fluents_of, robot_free
from ctap.domains.examples import e2, e3, kitchen
from ctap.domains.pancakes import build
from ctap.planning.estimators import ESTIMATORS, make_estimator
from ctap.planning.estimators.base import clamped, rem, service_floor
from ctap.planning.objectives.base import Bound
from ctap.planning.objectives.end_term import EndTerm
from ctap.planning.piecewise import Linear, at_least, integrate, lower
from ctap.planning.planners import PLANNERS, SearchPlanner, SearchPlannerConfig
from ctap.planning.search import search
from ctap.planning.solver import Solver

PANCAKES = build()


def routine(d, due=None):
    r = d.routines[0]
    return SysState(d.initial, (Task(0, r.goal, r.release, r.due if due is None else due, "routine"),))


def order(i=1, due=30.0):
    return Task(i, frozenset({f"served o{i}"}), 0.0, due, "routine")


# --- the adaptive integral (§8.5)


def test_integrate_is_exact_for_lines_and_finds_bends():
    assert integrate(lambda u: 2 * u + 1, 0, 3, 1e-9) == pytest.approx(12)
    # E4's oven wait: flat, then rising from 24, then falling from 25.625
    f = lambda u: 1.75 if u < 24 else (1.75 + u - 24 if u < 25.625 else 29 - u)
    assert integrate(f, 10.75, 25.75, 1e-6) == pytest.approx(27.765625, abs=1e-5)


def test_integrate_finds_a_bump_the_midpoint_misses():
    f = lambda u: max(0.0, 1 - abs(u - 1) * 4)  # a bump around 1 on [0, 4]: zero at 0, 2 and 4
    assert integrate(f, 0, 4, 1e-9) == pytest.approx(0.25, abs=1e-6)


def test_integrate_splits_at_one_kink_in_seventeen_evaluations():
    calls = []
    f = lambda u: calls.append(u) or max(1.75, u - 14.0)  # the pancake wait of §8.5: kinked at 15.75
    assert integrate(f, 0, 29.5, 1e-6) == pytest.approx(1.75 * 15.75 + (1.75 + 15.5) / 2 * 13.75)
    assert len(calls) == 17
    g = lambda u: min(max(1.75, u - 14.0), 4.5)  # two kinks: halved once, then one kink per half at most
    assert integrate(g, 0, 29.5, 1e-6) == pytest.approx(1.75 * 15.75 + (1.75 + 4.5) / 2 * 2.75 + 4.5 * 11)


def test_integrate_is_exact_on_convex_and_concave_piecewise_linear_functions():
    """A convex f equal to its chord at an inner point is the chord, so every accepted part is exact. (Only a bump
    that rises and falls between samples can be missed, by plain halving as well.)"""
    rng = random.Random(0)
    for _ in range(300):
        lines = [(rng.uniform(-2, 2), rng.uniform(-10, 10)) for _ in range(rng.randint(1, 4))]
        sign = rng.choice([1, -1])
        f = lambda u, lines=lines, sign=sign: sign * max(sign * (k * u + c) for k, c in lines)
        meets = [(c2 - c1) / (k1 - k2) for k1, c1 in lines for k2, c2 in lines if k1 != k2]
        xs = sorted({0.0, 30.0, *(x for x in meets if 0 < x < 30)})  # f is linear between these
        exact = sum((f(x) + f(y)) / 2 * (y - x) for x, y in itertools.pairwise(xs))
        assert integrate(f, 0, 30, 1e-6) == pytest.approx(exact, abs=1e-5)


def test_lower_envelope_is_exact_and_reports_where_the_best_changes():
    help_first = Linear(((0.0, 1.75), (24.0, 1.75), (30.0, 7.75)))  # E4's two plans along the oven wait (§8.5)
    serve_first = Linear(((0.0, 29.0), (30.0, -1.0)))
    env, switches = lower([help_first, serve_first])
    assert switches == pytest.approx([25.625])
    assert env.integral(10.75, 25.75) == pytest.approx(1.75 * 13.25 + (1.75 + 3.375) / 2 * 1.625 + 0.4140625)


def test_a_tie_over_a_stretch_is_not_a_switch():
    _, switches = lower([Linear(((0.0, 1.0), (10.0, 1.0))), Linear(((0.0, 1.0), (5.0, 1.0), (10.0, 3.0)))])
    assert switches == []


def test_the_clamp_on_a_wait_is_exact():
    assert at_least(Linear(((0.0, 0.0), (4.0, 4.0))), 1.0).integral(0, 4) == pytest.approx(1 + (1 + 4) / 2 * 3)


# --- V0* and the exact estimator (Def 6.1, Eq 6.1)


def test_dV_at_a_mid_action_state_includes_the_rest_of_the_action():
    d = e2.build()
    sh = routine(d)
    finish = d.action("finish r1")
    assert finish is not None
    mid = run(sh, finish, d.busy).pieces[0].state  # busy until 2, at t = 0
    est = ESTIMATORS["exact"](d, Solver(d))
    # finish ends at 2 (on time); water then waits 2 and takes 3: Delta V = 5
    assert rem(mid, d.robot) == pytest.approx(2.0)
    assert est.dV(mid, "water") == pytest.approx(5.0)


def _random_states(d, tasks, n, seed):
    rng = random.Random(seed)
    sh, out = SysState(d.initial, tasks), []
    while len(out) < n and sh.open:
        s = sh.state
        if robot_free(s, d.robot):
            legal = [a for a in d.actions if all(str(f)[1:-1] in fluents_of(s) for f in a.preconditions)]
            o = run(sh, rng.choice(legal), d.busy)
            out.extend(p.state for p in o.pieces)  # mid-action states too
            sh = o.after
        else:
            sh = run(sh, Wait(min(t for t, _ in s.upcoming_effects)), d.busy).after
    return out[:n]


def oven_wait(d):
    """The kitchen after start-oven, mix, the preheat and load-oven: the wait for the bake, [10.75, 25.75)."""
    sh = routine(d, due=26.0)
    for m in ("start-oven r1", "mix r1", Wait(10.25), "load-oven r1"):
        move = d.action(m) if isinstance(m, str) else m
        assert move is not None
        sh = run(sh, move, d.busy).after
    (piece,) = run(sh, Wait(25.75), d.busy).pieces
    return piece


def test_replay_waits_for_an_effect_the_plan_relied_on():
    d = kitchen.build()
    start_oven, *rest = (d.action(f"{a} r1") for a in ("start-oven", "mix", "load-oven", "serve"))
    assert start_oven is not None and all(a is not None for a in rest)
    sh = run(routine(d, due=26.0), start_oven, d.busy).after  # the oven is hot at 10.25
    actions = tuple(a for a in rest if a is not None)
    # mix ends at 2.25; load-oven must wait for the oven: done 10.75 + 15 (bake) + 1.5 = 27.25, 1.25 late
    assert Solver(d).replay_asap(sh, actions) == pytest.approx(1.25)


@pytest.mark.parametrize("where", ["kitchen oven wait", "pancakes, order losing its slack"])
def test_dV_along_a_wait_matches_point_solves(where):
    """Eisner–Severance with plan replay (§8.5) agrees with Eq 6.1 solved at each clock time."""
    if where.startswith("kitchen"):
        d, kind = kitchen.build(), "help"
        p = oven_wait(d)
    else:
        d, kind = PANCAKES, "water"
        (p,) = run(SysState(d.initial, (order(due=30.0),)), Wait(29.5), d.busy).pieces
    solver = Solver(d)
    est = ESTIMATORS["exact"](d, solver)
    along = est.dV_along(p.state, kind, p.t1)
    for i in range(41):
        u = p.t0 + (p.t1 - p.t0) * i / 40
        assert along(u) == pytest.approx(est.dV(at_time(p.state, u), kind), abs=1e-6)
    for u in (24.0, 25.625):  # the bends of the kitchen wait, off the grid above
        if where.startswith("kitchen"):
            assert along(u) == pytest.approx(est.dV(at_time(p.state, u), kind), abs=1e-6)


def test_eisner_severance_needs_five_solves_on_the_oven_wait():
    """§8.5: both ends and the switch at 25.625 with the request, both ends without it."""
    d = kitchen.build()
    p = oven_wait(d)
    solver = Solver(d)
    ESTIMATORS["exact"](d, solver).dV_along(p.state, "help", p.t1)
    assert solver.stats.solves == 5


def test_dV_less_rem_is_constant_while_the_robot_is_busy():
    """§8.5: before the robot is free no plan can act, so one evaluation per busy piece is exact; here with an order
    that becomes late during the plan."""
    solver = Solver(PANCAKES)
    est = ESTIMATORS["exact"](PANCAKES, solver)
    sh = SysState(PANCAKES.initial, (order(due=12.0),))
    busy = 0
    for move in solver.solve(sh).plan:
        out = run(sh, move, PANCAKES.busy)
        for p in out.pieces:
            s = p.state.state
            if free_at(s, PANCAKES.robot) < p.t1:
                continue
            busy += 1
            at = lambda u, p=p, s=s: SysState(State(u, s.fluents, s.upcoming_effects), p.state.open)
            rest = [clamped(est, at(u), "water") - rem(at(u), PANCAKES.robot) for u in (p.t0, (p.t0 + p.t1) / 2, p.t1)]
            assert rest == pytest.approx([rest[0]] * 3)
        sh = out.after
    assert busy >= 4


# one spec per registered estimator, with whatever settings it needs (a new estimator must add one)
ESTIMATOR_SPECS = {
    "exact": "exact",
    "learned": "learned(model=ctap.planning.estimators.learned:constant,weights=1.5)",
}


def test_every_estimator_has_a_contract_spec():
    assert set(ESTIMATOR_SPECS) == set(ESTIMATORS)


@pytest.mark.parametrize("name", sorted(ESTIMATORS))
def test_every_estimator_respects_its_lower_bound(name):
    d = PANCAKES
    est = make_estimator(ESTIMATOR_SPECS[name], d, Solver(d))
    for sh in _random_states(d, (order(1, 12.0),), 12, seed=1):
        for k in d.request_types:
            assert est.dV(sh, k.name) >= est.lower_bound(sh, k.name) - 1e-9


def test_floor_is_the_fastest_achieving_effect():
    assert service_floor(e2.build(), "water") == 3.0
    assert service_floor(PANCAKES, "water") == pytest.approx(PANCAKES.busy["give-water-1 r1 p1 seat-p1"])


# --- the end term (Eqs 8.2a, 8.2b, 8.4)


def test_end_term_with_nothing_used_up_is_lambda_times_c1():
    d = e2.build()
    solver = Solver(d)
    end = EndTerm(d, ESTIMATORS["exact"](d, solver), solver, d.arrivals)
    s_g = SysState(d.initial, ())
    lam = d.arrivals.Lam0(10.0, 90.0)
    assert end(s_g, 10.0) == pytest.approx(3.0 * lam)
    assert end(s_g, 90.0) == 0.0


def test_a_prepared_item_earns_exactly_one_credit():
    """With a glass at p1's seat the end term drops by sigma (1 - exp(-Lambda_i)) (Eq 8.2b); c1 and c2 ignore it."""
    d = PANCAKES
    solver = Solver(d)
    end = EndTerm(d, ESTIMATORS["exact"](d, solver), solver, d.arrivals)
    bare = SysState(d.initial, ())
    glass = SysState(d.apply(d.initial, frozenset({"glass-at seat-p1"})), ())
    kind = d.request_types[0]
    (i, r) = next((i, r) for i, r in enumerate(kind.specific) if "glass-at seat-p1" in r.prepared)
    lam_i = d.arrivals.Lam0(0.0, d.arrivals.end) * r.prob
    from ctap.core.dynamics import request

    sigma = solver.value(request(bare, kind.name, i, -1, d).after)
    assert end(bare, 0.0) - end(glass, 0.0) == pytest.approx(sigma * (1 - math.exp(-lam_i)))


# --- the search and the planners (§8.4, Def 8.1)


def test_a_state_with_nothing_open_needs_no_plan():
    d = e2.build()
    for name, make in PLANNERS.items():
        p = make()
        p.reset(EpisodeContext.of(d))
        assert p.decide(SysState(d.initial, ())).move is None, name


@pytest.mark.parametrize("name", sorted(PLANNERS))
def test_every_planner_returns_a_legal_first_move(name):
    small = (e2.build(), kitchen.build())
    for d in (*small, e3.build()) if name == "myopic" else small:  # E3 cannot serve a request
        p = PLANNERS[name]()
        p.reset(EpisodeContext.of(d))
        dec = p.decide(routine(d))
        assert dec.info["success"] and dec.move is not None and dec.plan[0] is dec.move
        assert not isinstance(dec.move, Wait) and d.initial.satisfies_precondition(dec.move)


@pytest.mark.parametrize("name", sorted(PLANNERS))
def test_h_never_exceeds_the_optimal_cost(name):
    """Admissibility against the search itself (§8.4): h at the root <= the optimal cost, on the small examples."""
    for d in (e2.build(), e3.build()) if name == "myopic" else (e2.build(),):
        p = SearchPlanner(SearchPlannerConfig(objective=name))
        p.reset(EpisodeContext.of(d))
        sh = routine(d)
        bound = Bound(p.objective(sh.time), p.h, d.robot)
        assert bound.heuristic(sh) <= search(sh, bound, d).cost + 1e-9


@pytest.mark.parametrize("name", ["myopic", "end_ap", "ctap"])
def test_plan_reuse_is_sound(name):
    """Following the plan, a fresh search from each state it reaches finds the rest of it at the same cost (Def 8.1
    item 2): costs depend only on the state a step starts from."""
    d = e2.build() if name == "ctap" else PANCAKES
    sh = routine(d) if name == "ctap" else SysState(d.initial, (order(1, 12.0),))
    p = SearchPlanner(SearchPlannerConfig(objective=name))
    p.reset(EpisodeContext.of(d))
    bound = Bound(p.objective(sh.time), p.h, d.robot)
    first = search(sh, bound, d)
    paid = 0.0
    for move in first.plan:
        out = run(sh, move, d.busy)
        paid += bound.step_cost(out)
        sh = out.after
        if name == "end_ap":  # the window of Eq 8.2 stays at the decision time
            continue
        rest = search(sh, bound, d)
        assert paid + rest.cost == pytest.approx(first.cost, abs=1e-9)


def test_every_objective_finishes_an_order_with_slack_first():
    """E2 with the order due at 30 and nothing else open: every objective finishes it at once (waiting only adds
    order with no lateness, so all objectives agree on `finish` first."""
    d = e2.build()
    for name in PLANNERS:
        p = PLANNERS[name]()
        p.reset(EpisodeContext.of(d))
        move = p.decide(routine(d, due=30.0)).move
        assert move is not None and move.name == "finish r1", name
