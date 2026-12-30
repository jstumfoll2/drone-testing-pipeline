"""Real-flight bring-up on the companion computer (hardware-readiness).

Same companion stack as hil.launch.py (agent on the flight-controller link,
marker detector, optional recording), plus the safety layer the simulated
indoor stage proved out (docs/INDOOR.md):
  1. safety_monitor: geofence with a braking model, abort -> hold -> land,
     kill switch on /dtp/safety/kill (force disarm)
  2. preflight: go/no-go checklist (PX4 checks, local position, camera rate,
     battery, safety heartbeat, optionally mocap). The landing system starts
     ONLY if it exits GO; a NO-GO stops here and prints the failed items.

Load the matching PX4 parameters first: config/px4/x500_dtp.txt outdoors,
config/px4/x500_dtp_indoor.txt under motion capture. See docs/HARDWARE.md.

  ros2 launch dtp_bringup real.launch.py device:=/dev/ttyTHS1 \
      image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info \
      landing_version:=v1 target_enu:="[20.0, 5.0, 0.0]" fence_ned:="[-5.0, 40.0, -20.0, 20.0, 15.0]"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HIL_ARGS = ["link", "device", "baud", "agent_port", "start_agent", "image_topic", "camera_info_topic",
            "detector", "marker_length_m", "target_id", "dictionary", "record", "record_dir"]
ARGS = {
    "link": ("serial", "serial | udp"),
    "device": ("/dev/ttyTHS1", "serial device of the flight-controller link"),
    "baud": ("921600", "serial baud rate"),
    "agent_port": ("8888", "UDP port when link:=udp"),
    "start_agent": ("true", "false if the agent runs as a system service"),
    "image_topic": ("/camera/image_raw", "down camera image from the camera driver"),
    "camera_info_topic": ("/camera/camera_info", "down camera calibration (tools/calibrate_camera.py)"),
    "depth_topic": ("/dtp/cam_fwd/depth", "forward depth image (V2/V3)"),
    "depth_info_topic": ("/dtp/cam_fwd/camera_info", "forward depth calibration (V2/V3)"),
    "detector": ("aruco", "aruco | learned"),
    "marker_length_m": ("0.5", "printed marker side, black square, metres"),
    "target_id": ("-1", "ArUco id of the landing pad (-1 = any)"),
    "dictionary": ("DICT_4X4_50", "ArUco dictionary"),
    "landing_version": ("none", "v1 | v2 | v3 | pld | none (detector and safety only)"),
    "target_enu": ("[0.0, 0.0, 0.0]", "landing site estimate, local ENU, metres"),
    "cruise_alt_m": ("10.0", "transit altitude above take-off"),
    "fence_ned": ("[0.0, 0.0, 0.0, 0.0, 0.0]",
                  "geofence box [n_min, n_max, e_min, e_max, max_up] in metres; all zero = off"),
    "require_mocap": ("false", "true indoors: preflight needs vehicle_visual_odometry"),
    "preflight": ("true", "false skips the go/no-go gate (bench tests with props off only)"),
    "record": ("true", "MCAP flight recording (default on for real flights)"),
    "record_dir": ("~/dtp_flights", "where recordings go"),
}


def _floats(s):
    return [float(x) for x in s.strip("[] ").split(",") if x.strip()]


def _setup(context, *args, **kwargs):
    c = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    hil = os.path.join(get_package_share_directory("dtp_bringup"), "launch", "hil.launch.py")
    acts = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(hil),
        launch_arguments={**{k: c[k] for k in HIL_ARGS}, "landing_version": "none"}.items())]
    fence = _floats(c["fence_ned"])
    acts.append(Node(package="dtp_test", executable="safety_monitor", name="safety_monitor", output="screen",
                     parameters=[{"fence_ned": fence}]))
    v = c["landing_version"].lower()
    if v not in ("v1", "v2", "v3", "pld"):
        return acts
    landing = Node(
        package="dtp_landing", executable="landing", name="landing", output="screen",
        parameters=[{"version": v, "target_enu": _floats(c["target_enu"]),
                     "cruise_alt_m": float(c["cruise_alt_m"]),
                     "wait_for_px4_checks": c["require_mocap"].lower() != "true"}],
        remappings=[("/dtp/cam_fwd/depth", c["depth_topic"]), ("/dtp/cam_fwd/camera_info", c["depth_info_topic"])])
    if c["preflight"].lower() != "true":
        return acts + [LogInfo(msg="[dtp] preflight gate SKIPPED"), landing]
    os.makedirs(os.path.expanduser(c["record_dir"]), exist_ok=True)
    gate = ExecuteProcess(
        cmd=["ros2", "run", "dtp_test", "preflight", "--ros-args", "-p", "require_safety:=true",
             "-p", f"require_mocap:={c['require_mocap']}", "-p", f"image_topic:={c['image_topic']}",
             "-p", f"camera_info_topic:={c['camera_info_topic']}",
             "-p", f"require_px4_checks:={'false' if c['require_mocap'].lower() == 'true' else 'true'}",
             "-p", "json_out:=" + os.path.join(os.path.expanduser(c["record_dir"]), "last_preflight.json")],
        name="preflight", output="screen")

    def on_gate(event, _ctx):
        if event.returncode == 0:
            return [LogInfo(msg="[dtp] preflight GO: starting the landing system"), landing]
        return [LogInfo(msg="[dtp] preflight NO-GO: landing system NOT started; fix the items above")]

    return acts + [gate, RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=on_gate))]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in ARGS.items()]
        + [OpaqueFunction(function=_setup)])
