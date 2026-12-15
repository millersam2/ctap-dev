"""Type checking runs with the tests: a type error fails `uv run pytest` like a broken test.

ty checks only what it can type, so every function in src/ must be annotated (ruff's ANN rules); both run here.
"""

import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _run(tool: str, *args: str) -> subprocess.CompletedProcess:
    try:
        __import__(tool)
    except ImportError:
        pytest.skip(f"{tool} is not installed (`uv sync` installs the dev tools)")
    return subprocess.run([sys.executable, "-m", tool, *args], cwd=ROOT, capture_output=True, text=True)


def test_ty_passes():
    r = _run("ty", "check", "--output-format", "concise")
    assert r.returncode == 0, f"`uv run ty check` fails:\n{r.stdout}{r.stderr}"


def test_src_is_annotated():
    r = _run("ruff", "check", "--select", "ANN", "--ignore", "ANN401", "--output-format", "concise", "src")
    assert r.returncode == 0, f"unannotated functions in src/ (ty can't check them):\n{r.stdout}{r.stderr}"
