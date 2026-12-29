"""Simulated-HIL building blocks: link impairment, camera faults, profiles, compute caps."""

import json
import socket
import threading
import time

import pytest

from dtp_test import compute_cap
from dtp_test.hil import PRESETS, HilProfile, load_profile
from dtp_test.link_emulator import Impairment, LinkEmulator, LinkProfile
from dtp_test.sensor_faults import FaultModel, windows


def test_impairment_delay_jitter_order_and_loss():
    imp = Impairment(LinkProfile(delay_ms=20, jitter_ms=10, loss=0.1), seed=1, clock=lambda: 0.0)
    dues = [imp.schedule(0, now=i * 0.001) for i in range(2000)]
    kept = [d for d in dues if d is not None]
    assert 0.07 < 1 - len(kept) / len(dues) < 0.13
    assert all(b >= a for a, b in zip(kept, kept[1:]))  # never reordered
    st = imp.stats.to_dict()
    assert 15 <= st["mean_delay_ms"] <= 30 and st["delay_max_ms"] <= 30.5


def test_impairment_outage_window():
    imp = Impairment(LinkProfile(outages=[(1.0, 0.5)]), clock=lambda: 0.0)
    assert imp.schedule(0, now=0.9) is not None
    assert imp.schedule(0, now=1.2) is None
    assert imp.schedule(1, now=1.6) is not None
    assert imp.stats.dropped_outage == 1


def test_link_emulator_forwards_both_ways_with_delay():
    agent = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    agent.bind(("127.0.0.1", 0))
    aport = agent.getsockname()[1]
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    lport = probe.getsockname()[1]
    probe.close()
    emu = LinkEmulator(lport, aport, LinkProfile(delay_ms=30))
    th = threading.Thread(target=emu.run, daemon=True)
    th.start()
    try:
        client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        client.settimeout(2)
        agent.settimeout(2)
        t0 = time.monotonic()
        client.sendto(b"ping", ("127.0.0.1", lport))
        data, addr = agent.recvfrom(100)
        assert data == b"ping" and time.monotonic() - t0 >= 0.025
        agent.sendto(b"pong", addr)
        assert client.recvfrom(100)[0] == b"pong"
        assert time.monotonic() - t0 >= 0.055  # one-way delay applied in each direction
    finally:
        emu.running = False
        th.join(1)


def test_fault_model_windows_and_drops():
    fm = FaultModel(drop=0.2, freeze=windows([5.0, 1.0]), blackout=windows([10.0, 2.0]), seed=3)
    assert fm.action(5.5) == "freeze" and fm.action(11.0) == "black"
    acts = [fm.action(20 + i * 0.01) for i in range(1000)]
    assert 0.15 < acts.count("drop") / len(acts) < 0.25
    assert set(acts) <= {"pass", "drop"}


def test_profiles_round_trip_and_lookup(tmp_path):
    for name, prof in PRESETS.items():
        assert HilProfile.from_dict(json.loads(json.dumps(prof.to_dict()))) == prof, name
    assert load_profile("") == PRESETS["sil"] and not PRESETS["sil"].link_active
    assert PRESETS["jetson_bench"].link_active and PRESETS["jetson_bench"].camera.active
    p = tmp_path / "custom.json"
    p.write_text(json.dumps({"name": "x", "compute": "orin_nx", "link": {"delay_ms": 9},
                             "px4_faults": [{"at_s": 3, "unit": "mag", "kind": "stuck"}]}))
    prof = load_profile(str(p))
    assert prof.compute == "orin_nx" and prof.link.delay_ms == 9 and prof.px4_faults[0].unit == "mag"
    with pytest.raises(ValueError):
        load_profile("no_such_profile")


def test_compute_cap_wrap():
    assert compute_cap.wrap(["echo"], "none") == (["echo"], "none")
    cmd, how = compute_cap.wrap(["echo", "hi"], "orin_nano", name="dtp_unit_test")
    assert cmd[-2:] == ["echo", "hi"] and how
