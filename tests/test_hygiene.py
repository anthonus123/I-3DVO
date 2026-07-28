"""Repo-wide checks that no unit test would catch.

Both of these exist because something slipped past a green suite:

* `inertial_to_body` survived a deletion of the `Ry`/`Rz` it called, and stayed
  broken through 191 passing tests -- nothing calls it, so nothing raised, and
  an AST comparison does not resolve names.
* `tests/fingerprint.py` is deliberately not named `test_*` (it is a two-run
  differential with no fixed expected values), so pytest never exercises it.
  It is the only guard over the hyperbolic and V-shaped paths, and a signature
  drift would surface at the exact moment someone needed it.
"""

import ast
import shutil
import subprocess
import sys

import pytest

from i3dvo import ELLIPSE, HYPERBOLA, PLANE

from . import fingerprint


def tracked_python():
    out = subprocess.run(["git", "ls-files", "*.py"],
                         capture_output=True, text=True, check=True)
    return out.stdout.split()


def test_no_undefined_names():
    """pyflakes over every tracked module: no undefined or unused names."""
    if shutil.which("git") is None:
        pytest.skip("git not available")

    files = tracked_python()
    assert files, "no tracked Python files found"

    result = subprocess.run([sys.executable, "-m", "pyflakes", *files],
                            capture_output=True, text=True)
    if "No module named pyflakes" in result.stderr:
        pytest.skip("pyflakes not installed (pip install -e '.[dev]')")

    assert not result.stdout.strip(), f"pyflakes:\n{result.stdout}"


def test_no_try_except_anywhere():
    """The user's global rule: explicit result checks, never try/except."""
    offenders = []
    for path in tracked_python():
        tree = ast.parse(open(path).read())
        if any(isinstance(n, (ast.Try, ast.ExceptHandler)) for n in ast.walk(tree)):
            offenders.append(path)
    assert not offenders, f"try/except found in {offenders}"


def test_fingerprint_sweep_covers_every_branch():
    """The refactor guard must keep guarding, not rot until it is needed.

    Run the tool's real default sweep and pin the per-branch counts. The whole
    point of the fingerprint is the hyperbolic and V-shaped paths, which no
    golden run reaches -- if the sweep drifts away from them it would still
    compare "identical" while covering nothing.
    """
    import collections

    import numpy as np

    from i3dvo import Params, escape_velocity

    np.seterr(all="ignore")
    params = Params(d_sens=50.0)

    # Count the branches the SOLVER actually takes, not the ones `classify_conic`
    # would label. Classification ignores `v_own`, so counting it would stay
    # green even if the sweep stopped engaging the law entirely.
    counts = collections.Counter(
        escape_velocity(x_own, v_own, x_int, v_int, params).conic
        for x_own, v_own, x_int, v_int in fingerprint.encounters())

    assert set(counts) >= {ELLIPSE, HYPERBOLA, PLANE}, f"branches: {dict(counts)}"
    # Generous floors -- ~1900 / ~140 / ~20 today. A drift that stops the law
    # engaging, or that stops reaching short-sensing geometry, collapses these.
    assert counts[ELLIPSE] >= 500, dict(counts)
    assert counts[HYPERBOLA] >= 40, dict(counts)
    assert counts[PLANE] >= 5, dict(counts)


def test_fingerprint_monte_carlo_api_has_not_drifted():
    """The tool calls `run_cell` with a `COLUMNS` entry; keep that contract."""
    from i3dvo import Params
    from sim.monte_carlo import COLUMNS, run_cell

    cell = run_cell(10.0, COLUMNS[0], 2, Params(), 20260728)
    assert cell.n_mc == 2 and cell.column == COLUMNS[0][0]


def test_fingerprint_records_are_comparable():
    """`record()` must stay JSON-round-trippable, or `--compare` is meaningless."""
    import json

    import numpy as np

    from i3dvo import Params, escape_velocity

    np.seterr(all="ignore")
    x_own, v_own = np.array([0.0, 0.0, -5.0]), np.array([2.0, 0.0, 0.0])
    sol = escape_velocity(x_own, v_own, np.array([3.0, 0.2, -5.1]),
                          np.array([-1.0, 0.0, 0.0]), Params(d_sens=50.0))

    row = fingerprint.record(sol)
    assert json.loads(json.dumps(row)) == row
