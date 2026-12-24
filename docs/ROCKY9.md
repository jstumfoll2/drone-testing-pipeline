# Running the pipeline on Rocky Linux 9

The stack (ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.17) only ships for Ubuntu
24.04, so on Rocky 9 (or RHEL/Alma 9) it runs inside the dev container
image. The host needs only a container engine. Rootless Podman, which Rocky
ships, is the default; Docker CE also works.

## One-time host setup

```bash
git clone https://github.com/jstumfoll2/drone-testing-pipeline.git
cd drone-testing-pipeline
scripts/rocky9/host_setup.sh            # add --nvidia if the machine has a working NVIDIA driver
```

This installs Podman, `xhost` and git, gives your user subuid/subgid ranges,
adds it to the `video` and `render` groups when there is an integrated GPU,
and turns on systemd lingering so the container keeps running after you log
out. Log out and back in once if it says it changed your groups.

## Build and check

```bash
scripts/dtp_container.sh doctor         # what was detected: engine, SELinux, GPU, display
scripts/dtp_container.sh all            # image, workspace build, tests, headless smoke test
```

`all` is the same as running these one by one:

| Command | What it does | Time on a small PC |
|---|---|---|
| `build` | Builds the image, including PX4 SITL | 15-90 min, once |
| `up` | Starts the long-lived `dtp` container | seconds |
| `bootstrap` | `colcon build` of the workspace (output lands in `drone_ws/` on the host) | 5-15 min |
| `test` | Pure-Python unit tests and `colcon test` | 1 min |
| `smoke [timeout]` | Gate 0: PX4 + Gazebo headless, take off over the marker, detect it (default timeout 400 s; start-up alone takes about 3 min on 3 cores) | 4-7 min |

Logs from the smoke test are in `results/smoke/` on the host.

## Day to day

```bash
scripts/dtp_container.sh sim            # Gazebo GUI on your desktop (needs a graphical login)
scripts/dtp_container.sh shell          # a shell with ROS 2 and the workspace sourced
scripts/dtp_container.sh exec 'ros2 topic list'
scripts/dtp_container.sh down           # remove the container; the image and build stay
```

Edit code on the host as usual; the repo is bind-mounted into the container,
so re-run `bootstrap` (or `colcon build` in `shell`) after changes.

## What the script takes care of on Rocky

- **Podman short names.** The Dockerfile names its base image with the full
  `docker.io/` path, so Podman doesn't stop to ask which registry to use.
- **File ownership.** Rootless Podman maps your user onto the image's
  `ubuntu` user (`--userns keep-id:uid=1000,gid=1000`), so build output in
  the repo stays yours. With rootful Docker, `build` gives the image user
  your uid instead.
- **SELinux.** The repo is mounted with `:z` so the container may write to
  it. When a display is shared, the container runs with
  `--security-opt label=disable`, because SELinux otherwise blocks the X11
  socket.
- **firewalld.** ROS 2 discovery is kept on this host
  (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) and Gazebo's transport on
  loopback (`GZ_IP=127.0.0.1`), so the default `public` zone doesn't
  interfere. Without `GZ_IP`, gz-transport sends its discovery multicast
  (UDP 10317/10318) over the LAN interface, firewalld drops it, and some
  Gazebo topics never connect: on rtbox the drone flew but the camera's
  `camera_info` never arrived, so no marker was detected. Set
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, unset `GZ_IP` and open the ports
  if you later want a second machine (a Jetson, a ground station) on the graph.
- **Graphics.** With an NVIDIA GPU and the container toolkit it uses CDI
  (`--device nvidia.com/gpu=all`). With integrated Intel/AMD graphics it
  passes `/dev/dri`. With neither, it renders with Mesa's llvmpipe on the
  CPU, like CI does. Force a mode with `DTP_GPU=nvidia|dri|none`.
- **Wayland.** Rocky 9's GNOME session runs Wayland; Gazebo draws through
  XWayland, and `sim` allows your user on it with `xhost +SI:localuser:$USER`.

## Troubleshooting

- `Error: short-name ... did not resolve`: you have an old copy of the
  Dockerfile; pull the latest.
- `permission denied` writing `drone_ws/build`: the container was created
  before a change of engine or user. Run `down`, then `up`.
- Gazebo window doesn't open over SSH: `sim` needs the desktop session's
  display. Use `smoke` over SSH, or log in at the machine.
- Gazebo crashes with GL/EGL errors on integrated graphics: run
  `scripts/dtp_container.sh down && DTP_GPU=none scripts/dtp_container.sh up`
  to fall back to software rendering, and report the error.
- Docker Hub rate limits during `build`: log in (`podman login docker.io`)
  or point `DTP_BASE_IMAGE` at a mirror of `osrf/ros:jazzy-desktop`.
