"""Phase 4 simulated in-field flights: randomised conditions and distribution report."""

from dtp_test.campaign import jobs
from dtp_test.field import factors, field_report, generate_field_scenario
from dtp_test.hil import PRESETS, load_profile, with_faults


def test_field_scenarios_are_reproducible_and_in_range():
    a, pa = generate_field_scenario(1, 7)
    b, pb = generate_field_scenario(1, 7)
    assert a.to_dict() == b.to_dict() and pa.to_dict() == pb.to_dict()
    for i in range(60):
        spec, prof = generate_field_scenario(i % 2, i)
        f = factors({"spec": spec.to_dict(), "hil": prof.to_dict()})
        assert 0 <= f["wind_mps"] <= 10 and 1.0 - 1e-9 <= f["gps_error_m"] <= 8.0 + 1e-9
        assert 10 <= spec.cruise_alt_m <= 12
        assert f["gps_dropout_s"] == 0 or 5 <= f["gps_dropout_s"] <= 15
        assert (spec.obstacles == []) == (i % 2 == 0)
        assert spec.name == f"f{i % 2}s{i:03d}"


def test_some_flights_lose_gps():
    n = sum(bool(generate_field_scenario(0, i)[1].px4_faults) for i in range(100))
    assert 15 <= n <= 45


def test_faults_merge_into_a_hil_preset():
    _, fp = generate_field_scenario(0, next(i for i in range(50) if generate_field_scenario(0, i)[1].px4_faults))
    p = with_faults(load_profile("jetson_bench"), fp.px4_faults)
    assert p.compute == PRESETS["jetson_bench"].compute and len(p.px4_faults) == 2
    assert with_faults(load_profile(""), fp.px4_faults).name == "field"
    assert load_profile(p) is p


def test_field_report_bins_success_and_error():
    rs = []
    for i in range(20):
        spec, prof = generate_field_scenario(i % 2, i)
        ok = i % 4 != 0
        rs.append({"scenario": spec.name, "version": "v3", "spec": spec.to_dict(), "hil": prof.to_dict(),
                   "score": {"outcome": "success" if ok else "poor_landing", "landed": True,
                             "landing_error_m": 0.05 if ok else 1.2}})
    rep = field_report(rs)
    assert rep["overall"]["runs"] == 20 and rep["overall"]["success_pct"] == 75.0
    assert rep["overall"]["landing_error_m"]["max"] == 1.2
    assert sum(c["runs"] for c in rep["by_site"].values()) == 20
    assert sum(c["runs"] for c in rep["by_wind_mps"].values()) == 20
    assert sum(c["runs"] for c in rep["by_gps_error_m"].values()) == 20


def test_field_jobs_cover_sites_by_flights():
    js = jobs(2, 5, ["v3"], 1, "field")
    assert len(js) == 10 and {m for m, *_ in js} == {0, 1}


def test_field_worlds_have_valid_light_colours(tmp_path):
    import re

    from dtp_test.worldgen import write_world
    for i in range(40):
        spec, _ = generate_field_scenario(i % 2, i)
        sdf = open(write_world(spec, str(tmp_path / spec.name), include_vehicle=False)).read()
        for tag in ("diffuse", "specular", "ambient"):
            for m in re.findall(rf"<{tag}>([^<]+)</{tag}>", sdf):
                assert all(0.0 <= float(v) <= 1.0 for v in m.split()), (spec.name, tag, m)
