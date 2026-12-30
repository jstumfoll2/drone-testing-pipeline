# Simulated hardware-in-the-loop (Phase 2)

The paper's second stage, hardware-in-the-loop (HIL), runs the landing software on the
real companion computer (a Jetson) wired to the flight controller, while the world is
still simulated. Its companion paper reports MLS-V3 dropping from 84% success in SIL to
72% in HIL. With no hardware here, this stage reproduces the things that make HIL
differ from SIL. Each is a switch in a HIL profile, and the result JSON records the
profile and what it measured.

| Effect on a real bench | How it is emulated | Module |
|---|---|---|
| Slower companion CPU, less memory | Detector and landing nodes run in a cgroup with a CPU quota and memory limit sized like a Jetson | `dtp_test.compute_cap` |
| Serial or Ethernet link between the flight controller and the companion | UDP proxy on the uXRCE-DDS session (PX4 → 8888 → agent on 8890) with one-way delay, jitter, loss and outages. Packet order is kept | `dtp_test.link_emulator` |
| Real camera pipeline | Image relay adds capture latency, random drops, and scheduled freezes or blackouts | `dtp_test.sensor_faults` |
| Autopilot faults | PX4's own failure injection (`SYS_FAILURE_EN=1`, `failure gps off`, ...) at set flight times | `run_scenario` |
| Timing | The landing node reports detection age (capture to use) and control-loop period | `landing_node` result `latency` |

`tc netem` and containers would be closer to the real thing, but they need root and
`NET_ADMIN`. The user-space versions run the same way on a laptop and in CI.

## Profiles (`dtp_test.hil.PRESETS`)

| Profile | Compute | Link (one way) | Camera | PX4 faults |
|---|---|---|---|---|
| `sil` | none | none | none | none |
| `jetson_bench` | `orin_nano` | 4 ± 2 ms, 0.2% loss | +45 ms, 2% drops | none |
| `jetson_degraded` | `orin_nano` | 25 ± 15 ms, 2% loss, a 1.5 s outage at 40 s | +90 ms, 10% drops, a 2 s freeze at 32 s | none |
| `jetson_gps_loss` | `orin_nano` | as bench | as bench | GPS off at 30 s, back at 45 s |

In gz SITL, PX4's `failure gps off` command is not acknowledged and changes nothing, so GPS faults are applied through `SIM_GPS_USED` instead (0 = no fix, 10 = normal). Other units still use `failure`.

A JSON file with the same fields works as a custom profile:

```json
{"name": "my_bench", "compute": "orin_nx",
 "link": {"delay_ms": 10, "jitter_ms": 4, "loss": 0.01, "outages": [[50, 2]]},
 "camera": {"latency_ms": 60, "drop": 0.05, "freeze": [[30, 1]], "blackout": []},
 "px4_faults": [{"at_s": 35, "unit": "mag", "kind": "stuck"}]}
```

Compute budgets are given in desktop-core equivalents. `orin_nano` is 1.5 cores and 3 GB,
`orin_nx` 2.5 cores and 6 GB, `xavier_nx` and `rpi5` 1 core and 3 GB. The reasoning:
the stack is Python on the CPU, and a Cortex-A78AE core does about half the work of a
current desktop core on that kind of code. The OS, camera driver and DDS also take a
share. These are rough figures meant to expose timing problems, not to predict
frame rates on a Jetson. The cap uses cgroups directly when running as root, `sudo
systemd-run --scope` on CI runners, and otherwise falls back to `taskset` (no memory
limit). The result's `compute_cap` field says which was used.

## Running

    ros2 run dtp_test run_scenario --map 4 --scenario 1 --version v3 --hil jetson_bench
    ros2 run dtp_test campaign run --versions v3 --hil jetson_bench --out results/hil
    ros2 run dtp_test campaign aggregate results/hil

Keep HIL results in their own `--out` folder: run names do not include the profile.
The `landing-campaign` workflow takes a `hil_profile` input.

## Latency budget

Per run, the p95 of each measure must stay within budget (`campaign.LATENCY_BUDGET_MS`).
`campaign aggregate` reports `latency_p95_ms` and `latency_budget_ok`.

| Measure | Budget (p95) | Why |
|---|---|---|
| Detection age (camera capture to the landing node) | 200 ms | Centring during descent moves at 0.5 m/s or less, so 200 ms of lag is under 10 cm of error, within the 0.35 m centring tolerance |
| Control period (landing node tick) | 150 ms | The loop runs at 10 Hz. PX4 leaves offboard mode after `COM_OF_LOSS_T` = 2 s without setpoints, so 150 ms leaves a wide margin |
| Flight-controller link, one way | 20 ms | Covered by the bench profile's 4 ± 2 ms. The degraded profile goes past it on purpose |

First measurement: V1 on m04s01 with `jetson_bench` landed 2 cm from the target.
Detection age was 113 ms mean and 128 ms p95, which includes the 45 ms of injected
camera latency. Control period was 100 ms mean and 208 ms max. The link forwarded
23,578 packets at 4.5 ms mean delay, with 33 lost.

## Real bench

`ros2 launch dtp_bringup hil.launch.py` starts the companion side: the agent on the
flight-controller serial port (or UDP), the detector on a real camera topic, the landing
system and an optional recording. The CI `colcon-arm64` job builds and tests the
workspace on arm64, the companion computer's architecture.
