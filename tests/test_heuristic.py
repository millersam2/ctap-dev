"""The admissible heuristic (§8.4): the relaxed temporal planning graph, LM-cut, and h along pancake plans."""

import math
import random

import pytest

from ctap.core.arrivals import ArrivalModel, Piecewise
from ctap.core.dynamics import Wait, adv, free_at, run, start
from ctap.core.state import SysState, Task, fluents_of, robot_free
from ctap.domains.examples import e3
from ctap.domains.pancakes import build
from ctap.planning.heuristic import AdmissibleHeuristic
from ctap.planning.heuristic.lmcut import Op, lmcut


def op(pre, add, cost):
    return Op(frozenset(pre), frozenset(add), cost)


def test_lmcut_charges_every_landmark_once():
    ops = [op([], ["p"], 1), op(["p"], ["g1"], 2), op(["p"], ["g2"], 3)]
    assert lmcut([], ["g1", "g2"], ops) == pytest.approx(6)


def test_lmcut_charges_the_cheapest_of_a_disjunction():
    assert lmcut([], ["g"], [op([], ["g"], 2), op([], ["g"], 5)]) == pytest.approx(2)


def test_lmcut_counts_shared_work_once():
    # h^max = 1, h+ = 1.5: {a, c} and then {b, c} are the landmarks
    ops = [op([], ["g1"], 1), op([], ["g2"], 1), op([], ["g1", "g2"], 1.5)]
    assert lmcut([], ["g1", "g2"], ops) == pytest.approx(1.5)


def test_lmcut_of_a_reached_or_unreachable_goal():
    assert lmcut(["g"], ["g"], [op([], ["x"], 1)]) == 0.0
    assert math.isinf(lmcut([], ["g"], [op(["y"], ["g"], 1)]))


def test_the_graph_waits_for_a_busy_robot_and_pending_effects():
    # mid-way through start-oven: the robot is free at 1, the oven cooks at 26
    d = e3.build()
    a = d.action("start-oven r1")
    assert a is not None
    s = adv(start(d.initial, a), 0.5)
    sh = SysState(s, (Task(0, frozenset({"cooked"}), 0.0, 3.0, "routine"),))
    parts = AdmissibleHeuristic.of(d, d.arrivals).parts(sh)
    assert parts.lateness == pytest.approx(1 + 5 - 3)  # griddle from 1, done at 6, late from 3
    assert parts.waiting == 0.0  # waiting for the oven needs no action


def test_no_waiting_charged_after_the_window_or_when_not_priced():
    d = e3.build()
    sh = SysState(d.initial, (Task(0, frozenset({"cooked"}), 0.0, 3.0, "routine"),))
    late = ArrivalModel(Piecewise.constant(0.06), {"any": Piecewise.constant(1.0)}, end=0.0)
    assert AdmissibleHeuristic.of(d, late).parts(sh).waiting == 0.0
    assert AdmissibleHeuristic.of(d, d.arrivals, prices_waiting=False)(sh) == pytest.approx(2.0)


def test_lam0_min_is_over_the_rest_of_the_window():
    m = ArrivalModel(Piecewise((0.0, 4.0), (0.06, 0.12)), {"any": Piecewise.constant(1.0)}, end=10.0)
    assert m.lam0_min(0.0) == 0.06 and m.lam0_min(5.0) == 0.12 and m.lam0_min(10.0) == 0.0


def _random_plan(sh, domain, rng, max_steps=400):
    """A random plan to the goal: legal actions and waits to the next event, as (state, action or None) pairs."""
    busy = dict(domain.busy)
    steps = []
    for _ in range(max_steps):
        if not sh.open:
            return steps, sh
        s = sh.state
        if not robot_free(s, domain.robot):
            move = Wait(free_at(s, domain.robot))
        else:
            legal = [a for a in domain.actions if all(str(f)[1:-1] in fluents_of(s) for f in a.preconditions)]
            events = sorted(t for t, _ in s.upcoming_effects)
            move = Wait(events[0]) if events and rng.random() < 0.1 else rng.choice(legal)
        steps.append((sh, None if isinstance(move, Wait) else move))
        sh = run(sh, move, busy).after
    return None, sh


def test_h_never_exceeds_the_cost_of_a_random_pancake_plan():
    """Along random plans: h(s_k) <= the lateness still to come + 1/2 lambda_min b_a^2 for each action still to come,
    a lower bound on what CTAP charges the rest of that plan."""
    d = build()
    h = AdmissibleHeuristic.of(d, d.arrivals)
    orders = (
        Task(1, frozenset({"served o1"}), 0.0, 14.0, "routine"),
        Task(2, frozenset({"served o2"}), 0.0, 20.0, "routine"),
    )
    rng = random.Random(0)
    checked = 0
    for _ in range(30):
        steps, end = _random_plan(SysState(d.initial, orders), d, rng)
        if steps is None:
            continue
        done = {}
        # completion times: the first state in which each task is no longer open
        trace = [sh_k for sh_k, _ in steps] + [end]
        for j in orders:
            done[j.id] = next(x.time for x in trace if j.id not in {o.id for o in x.open})
        for k, (sh_k, _) in enumerate(steps):
            lateness = sum(max(0.0, done[j.id] - max(j.due, sh_k.time)) for j in sh_k.open)
            lam = d.arrivals.lam0_min(sh_k.time)
            waiting = sum(0.5 * lam * d.busy[a.name] ** 2 for _, a in steps[k:] if a is not None)
            assert h(sh_k) <= lateness + waiting + 1e-9
            checked += 1
    assert checked > 100
