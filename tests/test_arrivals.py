"""Def 3.3 with piecewise-constant rates (Def 4.5 item 5): Eq 3.2 and the sampler."""

import pytest

from ctap.core.arrivals import ArrivalModel, Piecewise, arrivals_hash, sample_arrivals

STEP = Piecewise((0.0, 4.0), (0.06, 0.12))


def model(rate=STEP, end=10.0):
    return ArrivalModel(rate, {"a": Piecewise((0.0, 5.0), (1.0, 0.25)), "b": Piecewise((0.0, 5.0), (0.0, 0.75))}, end)


def test_piecewise_values_and_pieces():
    assert STEP.at(0) == STEP.at(3.9) == 0.06 and STEP.at(4) == STEP.at(100) == 0.12
    assert list(STEP.pieces(2, 7)) == [(2, 4, 0.06), (4, 7, 0.12)]


def test_Lam0_is_the_integral_of_the_rate_and_stops_at_E():
    m = model()
    assert m.Lam0(0, 4) == pytest.approx(0.24)
    assert m.Lam0(2, 7) == pytest.approx(2 * 0.06 + 3 * 0.12)
    assert m.Lam0(8, 20) == pytest.approx(2 * 0.12)  # nothing arrives after E = 10
    assert m.lam0(10) == 0.0 and m.lam0_min() == 0.06


def test_mix_must_sum_to_one():
    with pytest.raises(AssertionError):
        ArrivalModel(STEP, {"a": Piecewise.constant(0.5)}, 10.0)


def test_sampling_is_seeded_and_follows_the_mix():
    m = model()
    assert sample_arrivals(m, {"a": (1.0,), "b": (0.5, 0.5)}, 7) == sample_arrivals(
        m, {"a": (1.0,), "b": (0.5, 0.5)}, 7
    )
    assert arrivals_hash(sample_arrivals(m, {"a": (1.0,), "b": (1.0,)}, 1)) != arrivals_hash(
        sample_arrivals(m, {"a": (1.0,), "b": (1.0,)}, 2)
    )
    for a in sample_arrivals(ArrivalModel(Piecewise.constant(5.0), model().mix, 10.0), {"a": (1.0,), "b": (1.0,)}, 3):
        assert a.time < 10.0 and (a.time >= 5.0 or a.kind == "a")  # type b only after 5


def test_mean_count_matches_Lam0():
    m = ArrivalModel(STEP, {"a": Piecewise.constant(1.0)}, 10.0)
    counts = [len(sample_arrivals(m, {"a": (1.0,)}, seed)) for seed in range(4000)]
    mean = sum(counts) / len(counts)
    assert mean == pytest.approx(m.Lam0(0, 10), abs=0.05)  # 0.96; SE about 0.016
