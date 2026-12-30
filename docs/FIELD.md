# Simulated in-field testing (Phase 4)

The paper's last stage flies outdoors and reports how landing error and success
spread over real conditions. Here each flight's conditions are drawn at random
(`dtp_test/field.py`), flown in simulation, and the campaign reports
distributions binned by each factor.

| Factor | Range |
|---|---|
| Site | 0 = open field (no obstacles), 1 = cluttered (the SIL campaign's layouts) |
| Wind | mean 0-10 m/s from any direction, gusts 0-4 m/s |
| Light | sun elevation 8-80 deg, intensity 0.5-1.2, ambient 0.15-0.5 |
| Camera noise | 0-0.03 |
| GPS error of the landing-site estimate | 1-8 m |
| GPS dropout | 30% of flights: no fix for 5-15 s, starting 15-40 s into the flight |
| Cruise altitude | 10-12 m (the paper's cap) |

Each flight is reproducible from its site and index.

```bash
ros2 run dtp_test run_scenario --field 5 --site 1 --version v3
ros2 run dtp_test campaign run --set field --maps 2 --spm 150 --versions v3 --out results/field
ros2 run dtp_test campaign aggregate results/field   # adds per-version "field" distributions
```

In CI: landing-campaign workflow with `scenario_set: field`, `maps: 2`,
`scenarios_per_map: <flights per site>`, `runs: 1`.

`campaign aggregate` writes, per version, success rate and landing error
(50th and 90th percentile, max) overall and by site, wind band (0-3, 3-6,
6-10 m/s), GPS error band (1-3, 3-5, 5-8 m) and GPS dropout (none or dropout).
A `--hil` preset can be combined with `--set field`; the field flight's GPS
dropout is added to the preset's faults.

GPS loss uses `SIM_GPS_USED` (see docs/HIL.md), because PX4's `failure gps`
command is not acknowledged in gz SITL.
