"""The worked examples of docs/worked_examples.md as small scenarios: each module has `explain()`, the rows of the
example's table as the code computes them."""

from __future__ import annotations

from collections.abc import Callable

from . import e1

EXAMPLES: dict[str, Callable[[], list[tuple[str, float]]]] = {"e1": e1.explain}
