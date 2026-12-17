"""The arrival model (Def 3.3) with piecewise-constant rate and mix (Def 4.5 item 5), and seeded sampling.

Every integral of the rate is a sum over pieces, so Lambda_0, lambda_0_min and the waits of Eq 5.7 are exact.
"""

from __future__ import annotations

import hashlib
import math
import random
from collections.abc import Iterator
from dataclasses import dataclass


@dataclass(frozen=True)
class Piecewise:
    """value[i] on [starts[i], starts[i + 1]); the last value holds to +inf. starts[0] must be 0."""

    starts: tuple[float, ...]
    values: tuple[float, ...]

    def __post_init__(self) -> None:
        assert self.starts and self.starts[0] == 0.0, "a piecewise function starts at 0"
        assert len(self.starts) == len(self.values)
        assert all(a < b for a, b in zip(self.starts, self.starts[1:], strict=False)), "starts must increase"

    @staticmethod
    def constant(value: float) -> Piecewise:
        return Piecewise((0.0,), (value,))

    def at(self, t: float) -> float:
        i = max(i for i, a in enumerate(self.starts) if a <= max(t, 0.0))
        return self.values[i]

    def pieces(self, a: float, b: float) -> Iterator[tuple[float, float, float]]:
        """(lo, hi, value) for each piece overlapping [a, b], clipped to it."""
        ends = (*self.starts[1:], math.inf)
        for lo, hi, v in zip(self.starts, ends, self.values, strict=True):
            lo, hi = max(lo, a), min(hi, b)
            if lo < hi:
                yield lo, hi, v


@dataclass(frozen=True)
class ArrivalModel:
    """Def 3.3: one Poisson stream with total rate lambda_0 (per minute) on [0, end), and a type mix P_k.

    `mix` maps each request type to its P_k(t); the P_k sum to 1 at every t.
    """

    rate: Piecewise
    mix: dict[str, Piecewise]
    end: float  # E: nothing arrives at or after it

    def __post_init__(self) -> None:
        cuts = sorted({0.0, *self.rate.starts, *(a for p in self.mix.values() for a in p.starts)})
        for t in cuts:
            assert abs(sum(p.at(t) for p in self.mix.values()) - 1.0) < 1e-9, f"P_k must sum to 1 (t={t})"

    def lam0(self, t: float) -> float:
        return self.rate.at(t) if 0.0 <= t < self.end else 0.0

    def pieces(self, a: float, b: float) -> Iterator[tuple[float, float, float]]:
        """(lo, hi, lambda_0) over [a, b], with lambda_0 = 0 after `end` dropped."""
        yield from self.rate.pieces(max(a, 0.0), min(b, self.end))

    def Lam0(self, a: float, b: float) -> float:
        """Eq 3.2: the expected number of requests in [a, b]."""
        return sum((hi - lo) * v for lo, hi, v in self.pieces(a, b))

    def lam0_min(self, t: float = 0.0) -> float:
        """lambda_0^min: the smallest rate over [t, end), 0 if t >= end (the heuristic's LM-cut costs use it, §8.4)."""
        return min((v for _, _, v in self.pieces(t, self.end)), default=0.0)

    def segments(self, a: float, b: float) -> Iterator[tuple[float, float, float, dict[str, float]]]:
        """(lo, hi, lambda_0, P) over [a, b] with lambda_0 > 0, split wherever the rate or the mix changes, so both are
        constant on each segment (time after `end` is dropped)."""
        cuts = sorted({*self.rate.starts, *(s for p in self.mix.values() for s in p.starts)})
        for lo, hi, lam in self.pieces(a, b):
            edges = [lo, *(c for c in cuts if lo < c < hi), hi]
            for x, y in zip(edges, edges[1:], strict=False):
                if lam > 0:
                    yield x, y, lam, self.P(x)

    def P(self, t: float) -> dict[str, float]:
        """The type mix at t: {type: P_k(t)}."""
        return {k: p.at(t) for k, p in self.mix.items()}


@dataclass(frozen=True)
class Arrival:
    time: float
    kind: str  # the request type
    goal_index: int  # which of the type's goals (Def 4.5 item 4)


def sample_arrivals(model: ArrivalModel, goal_probs: dict[str, tuple[float, ...]], seed: int) -> tuple[Arrival, ...]:
    """One episode's requests, drawn from Random(seed) before any planner runs (common random numbers, §8.6).

    The stream first (exponential gaps within each constant piece), then each arrival's type from P(t), then its goal
    from the type's goal distribution, so every planner in a world faces the same requests at the same times.
    """
    rng = random.Random(seed)
    times: list[float] = []
    for lo, hi, lam in model.pieces(0.0, model.end):
        t = lo
        while lam > 0:
            t += rng.expovariate(lam)
            if t >= hi:
                break
            times.append(t)
    out = []
    for t in times:
        kinds, weights = zip(*model.P(t).items(), strict=True)
        kind = rng.choices(kinds, weights)[0]
        probs = goal_probs[kind]
        out.append(Arrival(t, kind, rng.choices(range(len(probs)), probs)[0]))
    return tuple(out)


def arrivals_hash(arrivals: tuple[Arrival, ...]) -> str:
    """A short fingerprint of an arrival list: equal across the planners of a paired run."""
    s = ";".join(f"{a.time:.6f}:{a.kind}:{a.goal_index}" for a in arrivals)
    return hashlib.sha1(s.encode()).hexdigest()[:12]
