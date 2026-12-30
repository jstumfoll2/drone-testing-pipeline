# Simulated indoor testing (Phase 3)

In the paper, the vehicle flies indoors before it goes to the field. The indoor stage
uses a lab or warehouse with motion capture instead of GPS, a geofence, a safety
pilot with a kill switch, and a checklist before every flight. This stage reproduces
that in simulation.

## Environment

`dtp_test.indoor.generate_indoor_scenario(layout, test)` builds a 26 × 18 m warehouse:

- Walls, which count as obstacles in scoring.
- Rows of 3–4 m racks with 3 m aisles.
- A few columns.
- Dim ambient light from ceiling lamps.
- A 0.5 m marker in an aisle 9–16 m from take-off, sometimes with a look-alike pad one
  aisle over.
- Cruise and search height of 2.5 m.
- A site position surveyed to about 0.15 m, since there is no GPS.

| Piece | What it does | Module |
|---|---|---|
| No GPS | `EKF2_GPS_CTRL=0`. EKF2 fuses external vision (`EKF2_EV_CTRL=11`: position, height, yaw) with no magnetometer (steel racks) | `run_scenario.INDOOR_PX4_PARAMS` |
| Motion capture | Ground-truth pose from Gazebo plus 5 mm and 0.3° noise, at 50 Hz, published to `/fmu/in/vehicle_visual_odometry` (NED/FRD). On hardware a Vicon/OptiTrack bridge or a VIO camera feeds the same topic | `dtp_test.mocap_bridge` |
| Geofence | Separate from the landing system. It predicts where the vehicle would stop (0.6 s reaction, 1.5 m/s² braking). If that point is outside the fence it tells the landing system to stand down, switches PX4 to Hold, then lands | `dtp_test.safety_monitor` |
| Kill switch | `/dtp/safety/kill` force-disarms PX4 (motors stop, even in the air) and logs the latency | `dtp_test.safety_monitor` |
| Pre-flight checklist | The landing system starts only on GO. Checks: PX4 link, local position, disarmed and landed, battery, camera rate and calibration, detector running, mocap rate, safety monitor heartbeat. The same script works on hardware | `dtp_test.preflight` |
| Precision descent | Indoors the landing system holds centre to 4 cm and descends under its own control to 0.5 m, with a 1 m search spiral (the 9 m outdoor spiral hit racks) | `run_scenario` landing parameters |

PX4 reports `pre_flight_checks_pass` for its current mode (Hold), and Hold needs a
global position, so indoors that flag never passes. Indoors the checklist and the
landing system wait for a valid local position instead. PX4 still runs its own
arming checks for offboard mode when the vehicle arms.

## Test cases (`dtp_test.indoor.INDOOR_TESTS`)

| Test | What happens | Pass |
|---|---|---|
| `landing` | Normal landing | Within the 5 cm gate |
| `marker_loss_short` | Camera dark for 3 s during descent | Still within 5 cm |
| `marker_loss_long` | Camera dark for 12 s from the start of the search | Lands within 5 cm after the marker reappears, or aborts safely |
| `geofence` | The site is 3 m beyond the fence | Stops within 0.3 m of the fence, no collision |
| `kill_switch` | Kill switch thrown 2 s after reaching 2 m | Motors off within 0.5 s |

    ros2 run dtp_test run_scenario --indoor 0 --test geofence --version v1
    ros2 run dtp_test campaign run --set indoor --maps 4 --versions v1,v2,v3 --out results/indoor
    ros2 run dtp_test campaign aggregate results/indoor   # adds per-test pass counts

## First results (layout 0, V1, local)

| Test | Result |
|---|---|
| landing | PASS, 3.2 cm |
| marker_loss_short | PASS, 3.7 cm |
| marker_loss_long | PASS, 1.2 cm after reappearance |
| geofence | PASS, 0.0 m past the fence |
| kill_switch | PASS, 24 ms from kill to disarm |

Issues found and fixed along the way:

- With the first braking model (0.4 s, 3 m/s²) the geofence overshot by 1 m.
- The outdoor search spiral flew into a rack after a long marker loss.
- PX4 counted the host's CPU load as the vehicle's and refused to arm. `COM_CPU_MAX=-1`
  is now set in simulation.
