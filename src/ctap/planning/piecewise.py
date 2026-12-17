"""Piecewise-linear functions of the clock, and the adaptive sampler (§8.5, Evaluating along a step).

Delta V along a wait is piecewise linear in u. The exact estimator builds it from plans' costs, which are convex and
sampled exactly (§8.5, Eisner–Severance with plan replay); an estimator without plans samples Delta V itself.
"""

from __future__ import annotations

import bisect
import itertools
from collections.abc import Callable, Iterable
from dataclasses import dataclass

MAX_DEPTH = 30

Point = tuple[float, float]


@dataclass(frozen=True)
class Linear:
    """A continuous piecewise-linear function on [points[0].x, points[-1].x], through its breakpoints."""

    points: tuple[Point, ...]

    @staticmethod
    def constant(c: float, a: float, b: float) -> Linear:
        return Linear(((a, c), (b, c)) if b > a else ((a, c),))

    @property
    def xs(self) -> list[float]:
        return [x for x, _ in self.points]

    def __call__(self, x: float) -> float:
        xs = self.xs
        i = min(max(bisect.bisect_right(xs, x), 1), len(xs) - 1) if len(xs) > 1 else 0
        if i == 0:
            return self.points[0][1]
        (x0, y0), (x1, y1) = self.points[i - 1], self.points[i]
        return y0 + (y1 - y0) * (x - x0) / (x1 - x0)

    def integral(self, lo: float, hi: float) -> float:
        """The exact integral over [lo, hi] (within the domain)."""
        if hi <= lo:
            return 0.0
        xs = [lo, *(x for x in self.xs if lo < x < hi), hi]
        return sum((x1 - x0) * (self(x0) + self(x1)) / 2 for x0, x1 in itertools.pairwise(xs))

    def combine(self, other: Linear, op: Callable[[float, float], float]) -> Linear:
        """x -> op(self(x), other(x)) for a linear op (sum, difference, scaling): exact on the merged breakpoints."""
        xs = sorted(set(self.xs) | set(other.xs))
        return Linear(tuple((x, op(self(x), other(x))) for x in xs))


def lower(fs: Iterable[Linear]) -> tuple[Linear, list[float]]:
    """The pointwise least of the functions (all on the same interval), exactly, and the points where the least one
    changes (crossings)."""
    fs = list(fs)
    xs = sorted({x for f in fs for x in f.xs})
    cross: set[float] = set()
    for x0, x1 in itertools.pairwise(xs):
        for f, g in itertools.combinations(fs, 2):
            d0, d1 = f(x0) - g(x0), f(x1) - g(x1)
            if d0 * d1 < 0:
                cross.add(x0 + d0 / (d0 - d1) * (x1 - x0))
    grid = sorted(set(xs) | cross)
    env = Linear(tuple((x, min(f(x) for f in fs)) for x in grid))
    tol = 1e-9 * (1 + max(abs(y) for _, y in env.points))
    mids = [(x0 + x1) / 2 for x0, x1 in itertools.pairwise(grid)]
    best = [{i for i, f in enumerate(fs) if f(m) <= env(m) + tol} for m in mids]
    # a switch: no function is least on both sides (ties over a stretch are not switches)
    switches = [grid[k + 1] for k in range(len(best) - 1) if not best[k] & best[k + 1]]
    return env, switches


def at_least(f: Linear, c: float) -> Linear:
    """max(f, c), exactly (the safety clamp of §8.5 on a wait, where the lower bound is a constant)."""
    xs = set(f.xs)
    for (x0, y0), (x1, y1) in itertools.pairwise(f.points):
        if (y0 - c) * (y1 - c) < 0:
            xs.add(x0 + (c - y0) / (y1 - y0) * (x1 - x0))
    return Linear(tuple((x, max(f(x), c)) for x in sorted(xs)))


def sample(f: Callable[[float], float], a: float, b: float, tol: float) -> Linear:
    """f on [a, b] as a piecewise-linear function, by the adaptive rule of §8.5: exact for a convex or concave
    piecewise-linear f, and otherwise up to a bump that rises and falls between samples."""
    if b <= a:
        return Linear(((a, f(a)),))
    pts = _adapt(f, a, b, f(a), f((a + b) / 2), f(b), tol, 0)
    return Linear(tuple(pts))


def integrate(f: Callable[[float], float], a: float, b: float, tol: float) -> float:
    """The integral of f over [a, b] by `sample`."""
    return 0.0 if b <= a else sample(f, a, b, tol).integral(a, b)


def _join(*parts: list[Point]) -> list[Point]:
    out = list(parts[0])
    for p in parts[1:]:
        out += p[1:]  # each part starts where the previous one ended
    return out


def _adapt(
    f: Callable[[float], float], a: float, b: float, fa: float, fm: float, fb: float, tol: float, d: int
) -> list[Point]:
    m = (a + b) / 2
    x1, x3 = (a + m) / 2, (m + b) / 2
    q1, q3 = f(x1), f(x3)
    line = lambda x: fa + (fb - fa) * (x - a) / (b - a)
    if d >= MAX_DEPTH or all(abs(v - line(x)) <= tol for x, v in ((m, fm), (x1, q1), (x3, q3))):
        return [(a, fa), (b, fb)]
    x = _kink(a, x1, x3, b, fa, q1, q3, fb, tol)
    if x is None or x == m:  # halve
        return _join(_adapt(f, a, m, fa, q1, fm, tol, d + 1), _adapt(f, m, b, fm, q3, fb, tol, d + 1))
    # Halve as usual, but cut the half holding the kink into quarters (as the next level would) and the quarter holding
    # it at the kink. The kinked parts are then lines at the first test; every other part is treated as plain halving
    # would treat it.
    cuts = [(a, fa), (x1, q1), (m, fm)] if x < m else [(m, fm), (x3, q3), (b, fb)]
    if all(x != c for c, _ in cuts):
        cuts = sorted([*cuts, (x, f(x))])
    near = _join(
        *(
            _adapt(f, lo, hi, flo, f((lo + hi) / 2), fhi, tol, d + 2)
            for (lo, flo), (hi, fhi) in itertools.pairwise(cuts)
        )
    )
    if x < m:
        return _join(near, _adapt(f, m, b, fm, q3, fb, tol, d + 1))
    return _join(_adapt(f, a, m, fa, q1, fm, tol, d + 1), near)


def _kink(
    a: float, x1: float, x3: float, b: float, fa: float, q1: float, q3: float, fb: float, tol: float
) -> float | None:
    """Where the line through (a, x1) meets the line through (x3, b), if between the quarter points: the kink when f
    has one."""
    left, right = (q1 - fa) / (x1 - a), (fb - q3) / (b - x3)
    if abs(left - right) <= tol:
        return None
    x = (q3 - right * x3 - fa + left * a) / (left - right)
    return x if x1 <= x <= x3 else None
