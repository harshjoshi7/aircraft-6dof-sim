import pytest
from sixdof.validation import all_cases

CASES = all_cases()


@pytest.mark.parametrize("case", CASES, ids=[c["name"] for c in CASES])
def test_case(case):
    assert case["passed"], (f"{case['name']}: computed {case['computed']:.6g}, reference "
                            f"{case['reference']:.6g}, error {case['err']:.2e} > {case['tol']}")
