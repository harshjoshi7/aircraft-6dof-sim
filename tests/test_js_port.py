"""Runs the browser-model check (tests/js/check_model.mjs) when Node.js is available: the
JavaScript flight model used by the interactive simulator must reproduce the Python results."""
import shutil
import subprocess
import pathlib
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_browser_model_matches_python(tmp_path):
    tracked = ROOT / "results/js_port_check.md"
    before = tracked.stat().st_mtime_ns
    report = tmp_path / "js_port_check.md"
    r = subprocess.run(["node", "tests/js/check_model.mjs", str(report)], cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]
    assert report.exists() and tracked.stat().st_mtime_ns == before   # a test run leaves the tracked report alone


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_autopilot_ui_logic():
    """Autoland completion uses ground speed and steady three-wheel contact; blank or out-of-range
    autopilot target entries are rejected instead of becoming 0 ft / 55 kt."""
    r = subprocess.run(["node", "tests/js/check_aplogic.mjs"], cwd=ROOT, capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js not installed")
def test_parking_brake_holds():
    """After an autoland stop the parking brake holds the aircraft (tyre static friction) in 10 and
    20 kt tailwinds and at full throttle, where the smoothed rolling friction let it creep away."""
    r = subprocess.run(["node", "tests/js/check_parkbrake.mjs"], cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]
