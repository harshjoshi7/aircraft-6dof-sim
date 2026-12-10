"""Runs the browser-model check (tests/js/check_model.mjs) when Node.js is available: the
JavaScript flight model used by the interactive simulator must reproduce the Python results."""
import shutil
import subprocess
import pathlib
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_browser_model_matches_python():
    r = subprocess.run(["node", "tests/js/check_model.mjs"], cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]
