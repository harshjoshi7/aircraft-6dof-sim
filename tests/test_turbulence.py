"""Unit checks of sixdof/turbulence.py and the Monte Carlo landing criteria (the Dryden
statistics themselves are validation cases in sixdof/validation.py)."""
import math

import pytest

from sixdof.turbulence import Mulberry32, dryden_scales, shear_factor, gust_1cos, H20, FT
from sixdof.montecarlo import classify, SINK_LIMIT, wilson


def test_mulberry32_matches_browser_generator():
    # first values of web/js/aplogic.js seededRandom(42), printed by Node.js
    r = Mulberry32(42)
    assert [round(r.random(), 12) for _ in range(4)] == [0.60110375192, 0.448290558998, 0.85246579349, 0.669734041439]


def test_dryden_scales_at_100_ft():
    sc = dryden_scales(100 * FT, 10.0)
    k = 0.177 + 0.0823
    assert sc["Lw"] == pytest.approx(100 * FT)
    assert sc["Lu"] == pytest.approx(100 / k ** 1.2 * FT)
    assert sc["sw"] == pytest.approx(1.0)
    assert sc["su"] == pytest.approx(1.0 / k ** 0.4)


def test_shear_profile_and_gust_shape():
    assert shear_factor(H20) == pytest.approx(1.0)
    assert shear_factor(2 * H20) > 1.0 > shear_factor(H20 / 2)
    assert gust_1cos(-1.0, 50.0, 4.0) == 0.0 and gust_1cos(101.0, 50.0, 4.0) == 0.0
    assert gust_1cos(50.0, 50.0, 4.0) == pytest.approx(4.0)


def test_landing_criteria():
    ok = dict(past_aim_m=100.0, offset_m=1.0, sink_ms=1.0, bank_deg=2.0, crab_deg=1.0)
    assert classify(ok) == dict(spec=True, limits=True)
    assert classify(dict(ok, sink_ms=2.0)) == dict(spec=False, limits=True)
    assert classify(dict(ok, sink_ms=SINK_LIMIT + 0.01)) == dict(spec=False, limits=False)
    assert classify(dict(ok, past_aim_m=-400.0)) == dict(spec=False, limits=False)
    assert SINK_LIMIT == pytest.approx(4.4 * (2750 / 184) ** 0.25 * 0.3048)
    lo, hi = wilson(30, 30)
    assert hi == 1.0 and 0.88 < lo < 0.89
