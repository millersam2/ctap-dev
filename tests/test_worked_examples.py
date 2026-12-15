"""Worked examples (docs/worked_examples.md), pinned after the user signed off. Never change a number here to make a
test pass: find out which side is wrong."""

import pytest

from ctap.domains.examples import e1


def test_e1_one_actions_step_cost():  # signed off 2026-12-12
    rows = dict(e1.explain())
    assert rows["c(s, a): open tasks"] == pytest.approx(4.0)
    assert rows["waits, constant rate"] == pytest.approx(1.47)
    assert rows["waits, piecewise rate"] == pytest.approx(1.74)
    assert rows["expected step cost, constant rate"] == pytest.approx(5.47)
    assert rows["expected step cost, piecewise rate"] == pytest.approx(5.74)
