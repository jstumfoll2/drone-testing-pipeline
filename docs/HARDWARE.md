# Hardware readiness

Everything below has a simulated stand-in that the CI campaigns already fly, so
moving to a real vehicle swaps the backend, not the autonomy stack. Nothing here
has flown on real hardware yet.

| Simulated piece | Real piece | File |
|---|---|---|
| PX4 SITL parameters set by `run_scenario` | PX4 parameters on the SD card | `drone_ws/src/dtp_bringup/config/px4/x500_dtp.txt` (outdoor), `x500_dtp_indoor.txt` (motion capture) |
| Gazebo down camera, fixed intrinsics | Camera driver plus a measured calibration | `tools/calibrate_camera.py` |
| `run_scenario` starting the stack | Companion-computer launch with safety layer and go/no-go gate | `ros2 launch dtp_bringup real.launch.py` |
| `run_scenario --hil` (compute cap, link, faults) | Companion computer wired to the flight controller | `ros2 launch dtp_bringup hil.launch.py`, docs/HIL.md |
| `mocap_bridge` from Gazebo poses | Mocap system bridge publishing `/fmu/in/vehicle_visual_odometry` | docs/INDOOR.md |

## Bring-up order

1. **Flight controller.** Flash PX4 v1.17, calibrate sensors and RC in
   QGroundControl, then copy `x500_dtp.txt` (or the indoor file) to the SD card
   as `/etc/config.txt` and reboot. The files keep every failsafe on; the
   simulation-only overrides (`NAV_DLL_ACT 0`, `NAV_RCL_ACT 0`, `COM_RCL_EXCEPT 4`)
   are left out on purpose, and a unit test enforces that.
2. **Companion link.** Wire TELEM2 to the companion's UART at 921600 baud. Check
   with `ros2 launch dtp_bringup hil.launch.py device:=/dev/ttyTHS1` and
   `ros2 topic echo /fmu/out/vehicle_status_v1 --once` (topic names follow your
   px4_msgs version).
3. **Camera.** Print the board (`python3 tools/calibrate_camera.py board`), take
   20 to 40 photos, run `calibrate`, and point the camera driver at the YAML.
   Aim for a reprojection error under 0.5 px.
4. **Bench test, props off.** `real.launch.py landing_version:=v1` with the
   vehicle on the bench. The preflight checklist must say GO; hold a printed
   marker under the camera and check `/dtp/marker/pose`.
5. **Indoor stage under a net** (docs/INDOOR.md), then outdoor, each with the
   test card below.

## Flight test card

Copy one per flight into the flight log. A blank field means do not fly.

| Field | Entry |
|---|---|
| Date, site, pilot in command, observer | |
| Airspace and authorisation (for example FAA Part 107, LAANC reference) | |
| Vehicle, firmware, parameter file and its git commit | |
| Battery id and voltage at take-off | |
| Weather: wind (m/s), gusts, visibility | |
| Test: stage (bench, indoor, outdoor), landing version, scenario | |
| Geofence `fence_ned` and kill-switch check done | |
| Preflight checklist result (attach `last_preflight.json`) | |
| Pass rule (for example within 5 cm indoors, 0.5 m outdoors) | |
| Result: outcome, landing error, recording path | |
| Anomalies and actions | |
