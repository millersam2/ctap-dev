"""Eqs 4.1-4.4 and the system transition with no arrivals (Eq 8.1a)."""

import pytest
from railroad.core import transition

from ctap.core.dynamics import Wait, adv, free_at, request, run
from ctap.core.state import SysState, Task, fluents_of
from ctap.domains.pancakes import PancakesConfig, build

D = build()
BUSY = dict(D.busy)


def act(name):
    a = D.action(name)
    assert a is not None, name
    return a


def order(i=1, due=30.0):
    return Task(i, frozenset({f"served o{i}"}), 0.0, due, "routine")


def test_run_agrees_with_railroad_transition():
    s = D.initial
    for name in ["mix r1 o1", "start-oven r1", "griddle r1 o1"]:
        out = run(SysState(s, ()), act(name), BUSY)
        ((ref, p),) = transition(s, act(name))
        assert p == 1.0 and out.after.time == ref.time
        assert fluents_of(out.after.state) == fluents_of(ref)
        s = out.after.state


def test_a_wait_is_adv_and_keeps_the_robot_free():
    s = run(SysState(D.initial, ()), act("start-oven r1"), BUSY).after.state  # oven hot at 10.25
    out = run(SysState(s, ()), Wait(12.0), BUSY)
    assert out.after.time == 12.0 and "oven-hot" in fluents_of(out.after.state)
    assert fluents_of(out.after.state) == fluents_of(adv(s, 12.0))
    assert [(p.t0, p.t1) for p in out.pieces] == [(0.25, 10.25), (10.25, 12.0)]
    assert all("free r1" in p.state.fluents for p in out.pieces)


def test_mid_action_states_carry_the_rest_of_the_commitment():
    out = run(SysState(D.initial, ()), act("mix r1 o1"), BUSY)
    (piece,) = out.pieces
    assert (piece.t0, piece.t1) == (0.0, 2.0) and "free r1" not in piece.state.fluents
    assert free_at(piece.state.state, "r1") == 2.0


def test_a_task_leaves_O_when_its_goal_first_holds():
    """Serving completes o1 at the end of `serve`; the plan below reaches it at 0 + 2 + 8 + 0.5 + 0.5 + 0.5 = 11.5."""
    sh = SysState(D.initial, (order(),))
    for name in ["mix r1 o1", "griddle r1 o1", "plate r1 o1", "move r1 counter table", "serve r1 o1"]:
        out = run(sh, act(name), BUSY)
        sh = out.after
    assert out.completed == {1: 11.5} and sh.open == ()


def test_time_homogeneity_shifts_results():
    """Def 4.5: the same action from a state shifted in time gives results shifted by the same amount."""
    s0 = D.initial
    s5 = adv(s0, 5.0)
    a, b = run(SysState(s0, ()), act("start-oven r1"), BUSY), run(SysState(s5, ()), act("start-oven r1"), BUSY)
    assert b.after.time - a.after.time == pytest.approx(5.0)
    assert [t - 5.0 for t, _ in b.after.state.upcoming_effects] == [t for t, _ in a.after.state.upcoming_effects]


def test_oven_appliance_runs_after_the_robot_is_free():
    c = PancakesConfig()
    s = run(SysState(D.initial, ()), act("start-oven r1"), BUSY).after.state
    s = run(SysState(s, ()), act("mix r1 o1"), BUSY).after.state
    s = run(SysState(s, ()), Wait(c.t_start_oven + c.t_preheat), BUSY).after.state
    out = run(SysState(s, (order(),)), act("load-oven r1 o1"), BUSY)
    assert out.after.time == pytest.approx(10.75)
    assert free_at(out.after.state, "r1") == out.after.time  # the robot is free while it bakes
    assert "cooked o1" in fluents_of(adv(out.after.state, 10.75 + c.t_bake))


def ask(sh, task_id=2, person=1):
    """A water request from p<person>, made now (Def 6.2)."""
    return request(sh, "water", person - 1, task_id, D)


def test_a_request_takes_the_lowest_free_level_and_keeps_the_bookkeeping():
    """Def 4.5 item 4: the first request adds `thirsty-1 p1` (and drops `not-thirsty-1 p1`), the second `thirsty-2`."""
    assert "not-thirsty-1 p1" in fluents_of(D.initial)
    r = ask(SysState(D.initial, (order(),)))
    sh = r.after
    assert r.task.goal == {"not-thirsty-1 p1"} and not r.overflow and not r.served_on_arrival
    assert "thirsty-1 p1" in sh.fluents and "not-thirsty-1 p1" not in sh.fluents
    assert [j.id for j in sh.open] == [2, 1]  # sorted by due time
    r = ask(sh, 3)
    assert r.task.goal == {"not-thirsty-2 p1"} and {"thirsty-1 p1", "thirsty-2 p1"} <= r.after.fluents


def test_beyond_the_cap_a_request_merges_and_is_flagged():
    sh = SysState(D.initial, ())
    for i in range(3):
        r = ask(sh, 10 + i)
        assert not r.overflow
        sh = r.after
    r = ask(sh, 13)
    assert r.overflow and r.task.goal == {"not-thirsty-3 p1"}


def test_water_cannot_be_given_before_anyone_asks():
    """Even with a glass in hand (filled by preparation): give-water needs the request."""
    assert not D.initial.satisfies_precondition(act("fill-water r1 p1"))  # the search fetches water only when asked
    s = D.initial
    for name in ["fill-glass r1", "move r1 counter seat-p1"]:
        s = run(SysState(s, ()), act(name), BUSY).after.state
    give = act("give-water-1 r1 p1 seat-p1")
    assert not s.satisfies_precondition(give)
    sh = ask(SysState(s, ())).after
    assert sh.state.satisfies_precondition(give)
    out = run(sh, give, BUSY)
    assert out.completed == {2: 1.75} and "not-thirsty-1 p1" in out.after.fluents  # 0.5 + 1.0 + 0.25


def test_two_requests_need_two_glasses():
    """The highest open level is served first; the other request stays open until a second glass."""
    sh = ask(ask(SysState(D.initial, ()), 2).after, 3).after
    for name in ["fill-water r1 p1", "move r1 counter seat-p1"]:
        sh = run(sh, act(name), BUSY).after
    assert not sh.state.satisfies_precondition(act("give-water-1 r1 p1 seat-p1"))
    out = run(sh, act("give-water-2 r1 p1 seat-p1"), BUSY)
    assert out.completed == {3: 1.75} and [j.id for j in out.after.open] == [2]


def test_a_glass_set_out_at_the_seat_serves_the_next_request_at_once():
    """Def 4.5 item 4: the person uses the prepared glass; the request never joins O and the glass is gone."""
    s = D.initial
    for name in ["fill-glass r1", "move r1 counter seat-p1", "set-glass r1 seat-p1 p1"]:
        s = run(SysState(s, ()), act(name), BUSY).after.state
    assert "empty r1" in fluents_of(s) and "glass-at seat-p1" in fluents_of(s)
    r = ask(SysState(s, (order(),)))
    assert r.served_on_arrival and [j.id for j in r.after.open] == [1]
    assert "glass-at seat-p1" not in r.after.fluents and "thirsty-1 p1" not in r.after.fluents
    r2 = ask(r.after, 3)  # the next request finds no glass: it takes level 1
    assert not r2.served_on_arrival and r2.task.goal == {"not-thirsty-1 p1"}


def test_a_carried_glass_is_never_a_trap():
    """Holding water blocks plating; `pour-out` at the counter frees the hands."""
    s = D.initial
    for name in ["mix r1 o1", "griddle r1 o1", "fill-glass r1"]:
        s = run(SysState(s, ()), act(name), BUSY).after.state
    assert not s.satisfies_precondition(act("plate r1 o1"))
    s = run(SysState(s, ()), act("pour-out r1"), BUSY).after.state
    assert s.satisfies_precondition(act("plate r1 o1"))


def test_preparation_is_outside_the_search():
    """Def 8.3: the search never fills a glass nobody asked for; glasses go down only at seats (§9 assumption 8)."""
    search = {a.name.split()[0] for a in D.actions}
    prep = {a.name for a in D.prep_actions}
    assert not search & {"fill-glass", "set-glass"} and "fill-glass r1" in prep and "set-glass r1 seat-p1 p1" in prep
    assert not any(n.startswith(("set-glass r1 counter", "set-glass r1 table")) for n in prep)


def test_cooking_needs_empty_hands():
    """The robot holds one thing at a time: with a glass in hand it can't mix, griddle, start or load the oven."""
    s = run(SysState(D.initial, ()), act("fill-glass r1"), BUSY).after.state
    for name in ["mix r1 o1", "start-oven r1"]:
        assert not s.satisfies_precondition(act(name))
