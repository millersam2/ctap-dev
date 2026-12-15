"""Configs are frozen dataclasses whose fields carry a one-line description (no module-level settings)."""

from __future__ import annotations

from dataclasses import field
from typing import Any


def doc(default: Any, text: str) -> Any:
    """A dataclass field with a description, shown by the CLI."""
    return field(default=default, metadata={"doc": text})
