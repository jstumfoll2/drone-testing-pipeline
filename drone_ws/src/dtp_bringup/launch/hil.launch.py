"""Companion-computer side of a hardware-in-the-loop bench (Phase 2 with hardware).

Runs on the companion computer (e.g. a Jetson Orin) wired to the flight
controller; the world stays simulated on the PC. Starts:
  1. Micro XRCE-DDS Agent on the flight-controller link: serial (default,
     e.g. a Pixhawk TELEM2 at 921600 baud) or UDP (PX4 SITL on the PC, or a
     Pixhawk 6X Ethernet port)
  2. The marker detector on the camera topic (a real camera driver, or the
     simulated camera bridged over the network)
  3. The landing system (v1|v2|v3|pld) and, optionally, a flight recording

Examples:
  # Pixhawk on TELEM2, camera driver publishing /camera/image_raw
  ros2 launch dtp_bringup hil.launch.py link:=serial device:=/dev/ttyTHS1 \
      image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info landing_version:=v1 \
      target_enu:="[20.0, 5.0, 0.0]" marker_length_m:=0.5 target_id:=0
  # PX4 SITL + Gazebo on the PC (ROS_DOMAIN_ID shared over the LAN)
  ros2 launch dtp_bringup hil.launch.py link:=udp landing_version:=v3 use_sim_time:=true

Without hardware, `run_scenario --hil <profile>` emulates this split (compute
budget, link impairment, camera faults); see docs/HIL.md.
"""

import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    "link": ("serial", "serial | udp: how the flight controller reaches the agent"),
    "device": ("/dev/ttyTHS1", "serial device of the flight-controller link"),
    "baud": ("921600", "serial baud rate (PX4 UXRCE_DDS_CFG + SER_TEL2_BAUD)"),
    "agent_port": ("8888", "UDP port when link:=udp"),
    "start_agent": ("true", "false if the agent already runs as a system service"),
    "image_topic": ("/dtp/cam_down/image_raw", "down camera image"),
    "camera_info_topic": ("/dtp/cam_down/camera_info", "down camera calibration"),
    "depth_topic": ("/dtp/cam_fwd/depth", "forward depth image (V2/V3)"),
    "depth_info_topic": ("/dtp/cam_fwd/camera_info", "forward depth calibration (V2/V3)"),
    "detector": ("aruco", "aruco | learned"),
    "marker_length_m": ("0.5", "printed marker side, black square, metres"),
    "target_id": ("-1", "ArUco id of the landing pad (-1 = any)"),
    "dictionary": ("DICT_4X4_50", "ArUco dictionary"),
    "landing_version": ("none", "v1 | v2 | v3 | pld | none (detector only)"),
    "target_enu": ("[0.0, 0.0, 0.0]", "landing site estimate in the local ENU frame, metres"),
    "cruise_alt_m": ("10.0", "transit altitude above take-off"),
    "use_sim_time": ("false", "true when the PC runs the simulator and publishes /clock"),
    "record": ("false", "true records the flight to an MCAP bag"),
    "record_dir": ("~/dtp_flights", "where recordings go"),
}


def _setup(context, *args, **kwargs):
    c = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    sim_time = c["use_sim_time"].lower() == "true"
    env = {"PYTHONNOUSERSITE": "1"}
    acts = []
    if c["start_agent"].lower() == "true":
        cmd = (["MicroXRCEAgent", "serial", "--dev", c["device"], "-b", c["baud"]] if c["link"] == "serial"
               else ["MicroXRCEAgent", "udp4", "-p", c["agent_port"]])
        acts.append(ExecuteProcess(cmd=cmd, name="microxrce_agent", output="screen"))
    tid = int(c["target_id"])
    acts.append(Node(
        package="dtp_perception", executable="marker_detector", name="marker_detector", output="screen",
        additional_env=env,
        parameters=[{"marker_length_m": float(c["marker_length_m"]), "target_id": tid,
                     "dictionary": c["dictionary"], "detector": c["detector"],
                     "enhance": c["landing_version"] in ("v2", "v3"), "use_sim_time": sim_time}],
        remappings=[("image", c["image_topic"]), ("camera_info", c["camera_info_topic"]),
                    ("marker_pose", "/dtp/marker/pose"), ("marker_detections", "/dtp/marker/detections")]))
    v = c["landing_version"].lower()
    if v in ("v1", "v2", "v3", "pld"):
        target = [float(x) for x in c["target_enu"].strip("[] ").split(",")]
        acts.append(Node(
            package="dtp_landing", executable="landing", name="landing", output="screen", additional_env=env,
            parameters=[{"version": v, "target_enu": target, "cruise_alt_m": float(c["cruise_alt_m"]),
                         "use_sim_time": sim_time}],
            remappings=[("/dtp/cam_fwd/depth", c["depth_topic"]),
                        ("/dtp/cam_fwd/camera_info", c["depth_info_topic"])]))
        if v == "pld" and c["link"] == "serial":
            acts.append(LogInfo(msg="[dtp] pld sends MAVLink LANDING_TARGET to UDP 14580; on a serial "
                                    "bench route it with mavlink-router or set mavlink_target_port"))
    if c["record"].lower() == "true":
        from dtp_test.run_scenario import RECORD_PX4_REGEX, RECORD_TOPICS

        out = os.path.join(os.path.expanduser(c["record_dir"]), time.strftime("hil_%Y%m%d_%H%M%S"))
        acts.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-s", "mcap", "-o", out, "--regex", RECORD_PX4_REGEX,
                 "--topics", *RECORD_TOPICS] + (["--use-sim-time"] if sim_time else []),
            name="flight_recorder", output="screen"))
    return acts


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in ARGS.items()]
        + [OpaqueFunction(function=_setup)])
