"""Campaign job matrix and regression floors."""

from dtp_test.campaign import REGRESSION_SET, check_regression, jobs


def test_full_matrix_and_regression_set():
    assert len(jobs(10, 10, ["v1", "v2", "v3"], 3)) == 900
    reg = jobs(10, 10, ["v1", "v2", "v3"], 1, "regression")
    assert len(reg) == 3 * len(REGRESSION_SET)
    assert {(m, s) for m, s, _, _ in reg} == set(REGRESSION_SET)


def _summary(v2_succ, v3_succ, v3_coll, runs=8, errors=0):
    def s(succ, coll):
        return {"runs": runs, "success_pct": 100.0 * succ / runs, "collision_pct": 100.0 * coll / runs,
                "infra_errors": errors}
    return {"v1": s(2, 6), "v2": s(v2_succ, 8 - v2_succ), "v3": s(v3_succ, v3_coll)}


def test_regression_floors():
    assert check_regression(_summary(5, 8, 0)) == []
    assert check_regression(_summary(4, 7, 1)) == []
    probs = check_regression(_summary(3, 6, 2))
    assert len(probs) == 3
    assert any("v3" in p and "collision" in p for p in probs)
    assert check_regression(_summary(5, 8, 0, errors=1))  # infrastructure errors fail the check
    # three runs per scenario scale the floors
    assert check_regression(_summary(12, 21, 3, runs=24)) == []
    assert check_regression(_summary(12, 20, 3, runs=24))
