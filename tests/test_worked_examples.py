"""Worked examples (docs/worked_examples.md), pinned after the user signed off. Never change a number here to make a
test pass: find out which side is wrong."""

import pytest

from ctap.experiments.explain import explain_e1, explain_e2, explain_e3


def test_e1_one_actions_step_cost():  # signed off 2026-12-12
    rows = dict(explain_e1())
    assert rows["c(s, a): open tasks"] == pytest.approx(4.0)
    assert rows["waits, constant rate"] == pytest.approx(1.47)
    assert rows["waits, piecewise rate"] == pytest.approx(1.74)
    assert rows["expected step cost, constant rate"] == pytest.approx(5.47)
    assert rows["expected step cost, piecewise rate"] == pytest.approx(5.74)


def test_e3_the_admissible_heuristic():  # signed off 2026-12-12
    rows = dict(explain_e3())
    assert rows["C_1"] == pytest.approx(5.0)
    assert rows["unavoidable lateness"] == pytest.approx(2.0)
    assert rows["LM-cut"] == pytest.approx(0.03)
    assert rows["h"] == pytest.approx(2.03)


def test_e2_the_marginal_cost_of_one_request():  # signed off 2026-12-12
    rows = dict(explain_e2())
    assert rows["V0*(s)"] == pytest.approx(0.0)
    assert rows["V0*(s + tau_k)"] == pytest.approx(4.0)
    assert rows["dV_k(s)"] == pytest.approx(4.0)
    assert rows["first move with the request"] == "serve-water r1"
    assert rows["floor_k"] == pytest.approx(3.0)
    assert rows["lower bound"] == pytest.approx(3.0)
