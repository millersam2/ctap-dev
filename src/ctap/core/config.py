"""Configs are frozen dataclasses whose fields carry a one-line description (no module-level settings)."""

from __future__ import annotations

from dataclasses import field
from typing import Any


def doc(default: Any, text: str) -> Any:
    """A dataclass field with a description, shown by the CLI."""
    return field(default=default, metadata={"doc": text})


def parse_spec(spec: str) -> tuple[str, dict[str, str]]:
    """'ctap(estimator=learned(model=m:f),tol=1e-4)' -> ('ctap', {'estimator': 'learned(model=m:f)', 'tol': '1e-4'}).

    A component named with settings, as the CLI writes it; values may themselves be specs (nested parentheses)."""
    spec = spec.strip()
    name, paren, rest = spec.partition("(")
    if not paren:
        return name, {}
    if not rest.endswith(")"):
        raise ValueError(f"unbalanced parentheses in {spec!r}")
    args: dict[str, str] = {}
    depth, item = 0, ""
    for ch in rest[:-1] + ",":
        if ch == "," and depth == 0:
            if item.strip():
                key, eq, value = item.partition("=")
                if not eq:
                    raise ValueError(f"{item!r} in {spec!r} is not key=value")
                args[key.strip()] = value.strip()
            item = ""
            continue
        depth += (ch == "(") - (ch == ")")
        item += ch
    return name.strip(), args


def typed(cls: type, overrides: dict[str, str]) -> dict[str, Any]:
    """String settings converted to the types of `cls`'s fields (int, float, bool and str; anything else is JSON)."""
    import json
    import typing

    types = typing.get_type_hints(cls)
    out: dict[str, Any] = {}
    for k, v in overrides.items():
        if k not in types:
            raise KeyError(f"{cls.__name__} has no setting {k!r}; known: {', '.join(types)}")
        t = types[k]
        if t is bool:
            out[k] = v.lower() in ("1", "true", "yes")
        elif t in (int, float, str):
            out[k] = t(v)
        elif t == (str | None):
            out[k] = None if v in ("", "none", "None") else v
        else:
            out[k] = json.loads(v)
    return out
