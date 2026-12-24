#!/usr/bin/env bash
# Run the pipeline in the dev container image on any Linux host, with Podman
# (the default on Rocky/RHEL 9) or Docker. Nothing but the engine is needed on
# the host; ROS 2, Gazebo and PX4 all live in the image.
#
# Usage: scripts/dtp_container.sh <command> [args]
#   build        Build the image (PX4 SITL is compiled in; 20-60 min the first time)
#   up           Create and start the long-lived dev container (idempotent)
#   bootstrap    Build the colcon workspace inside the container
#   test         Unit tests plus colcon test inside the container
#   smoke [s]    Headless Gate 0 smoke test (default timeout 400 s)
#   sim [args]   Gazebo GUI + PX4 + nodes; extra args go to sim.launch.py
#   shell        Interactive shell in the container
#   exec CMD...  Run a command in the container
#   all          build, up, bootstrap, test and smoke in one go
#   down         Stop and remove the container (the image and the build stay)
#   doctor       Print what this script detected about the host
#
# Environment:
#   DTP_ENGINE     podman | docker (default: podman if installed, else docker)
#   DTP_IMAGE      image tag (default: dtp-dev)
#   DTP_CONTAINER  container name (default: dtp)
#   DTP_GPU        auto | nvidia | dri | none (default: auto)
#   DTP_DISPLAY    auto | 1 | 0: share the host X11/XWayland display (default: auto)
#   DTP_BASE_IMAGE override the Dockerfile's base image (e.g. a registry mirror)
#   DTP_RUN_ARGS   extra arguments for `run` when the container is created
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_IN=/workspaces/drone-testing-pipeline
IMAGE="${DTP_IMAGE:-dtp-dev}"
NAME="${DTP_CONTAINER:-dtp}"
GPU_MODE="${DTP_GPU:-auto}"
DISPLAY_MODE="${DTP_DISPLAY:-auto}"

die() { echo "error: $*" >&2; exit 1; }
log() { echo "[dtp] $*" >&2; }

if [[ -n "${DTP_ENGINE:-}" ]]; then
  ENGINE="$DTP_ENGINE"
elif command -v podman >/dev/null; then
  ENGINE=podman
elif command -v docker >/dev/null; then
  ENGINE=docker
else
  die "neither podman nor docker is installed (on Rocky 9: scripts/rocky9/host_setup.sh)"
fi
command -v "$ENGINE" >/dev/null || die "$ENGINE is not installed"

# podman-docker installs a `docker` wrapper around Podman; treat it as Podman.
is_podman() {
  [[ "$ENGINE" == podman ]] || "$ENGINE" --version 2>/dev/null | grep -qi podman
}
is_rootless() {
  if is_podman; then
    [[ "$("$ENGINE" info --format '{{.Host.Security.Rootless}}' 2>/dev/null)" == "true" ]]
  else
    "$ENGINE" info --format '{{.SecurityOptions}}' 2>/dev/null | grep -q rootless
  fi
}
selinux_enforcing() {
  command -v getenforce >/dev/null && [[ "$(getenforce 2>/dev/null)" == "Enforcing" ]]
}

detect_gpu() {
  local mode="$GPU_MODE"
  if [[ "$mode" == auto ]]; then
    mode=none
    if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
      if is_podman; then
        if ls /etc/cdi/nvidia.yaml /var/run/cdi/nvidia.yaml >/dev/null 2>&1; then
          mode=nvidia
        else
          log "NVIDIA GPU found but no CDI spec; run: sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml"
        fi
      elif "$ENGINE" info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then
        mode=nvidia
      else
        log "NVIDIA GPU found but Docker has no nvidia runtime; see docs/ROCKY9.md"
      fi
    fi
    if [[ "$mode" == none && -d /dev/dri ]]; then
      mode=dri
    fi
  fi
  echo "$mode"
}

use_display() {
  case "$DISPLAY_MODE" in
    1) return 0 ;;
    0) return 1 ;;
    *) [[ -n "${DISPLAY:-}" && -d /tmp/.X11-unix ]] ;;
  esac
}

container_exists() { "$ENGINE" container inspect "$NAME" >/dev/null 2>&1; }
container_running() {
  [[ "$("$ENGINE" container inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" == "true" ]]
}

cmd_build() {
  local args=(-t "$IMAGE" -f "$REPO_ROOT/.devcontainer/Dockerfile")
  [[ -n "${DTP_BASE_IMAGE:-}" ]] && args+=(--build-arg "BASE_IMAGE=$DTP_BASE_IMAGE")
  # Rootful Docker writes into the bind mount as the image user, so give that
  # user the host uid. Rootless Podman maps the host user to uid 1000 instead.
  if ! is_podman && ! is_rootless && [[ "$(id -u)" != 0 ]]; then
    args+=(--build-arg "USER_UID=$(id -u)" --build-arg "USER_GID=$(id -g)")
  fi
  # Podman defaults to the OCI format, which drops SHELL/HEALTHCHECK warnings
  # but is otherwise the same; docker format keeps parity with Docker builds.
  is_podman && args+=(--format docker)
  log "building $IMAGE with $ENGINE (PX4 SITL is compiled in; this takes a while)"
  "$ENGINE" build "${args[@]}" "$@" "$REPO_ROOT"
}

cmd_up() {
  if container_exists; then
    container_running || "$ENGINE" start "$NAME" >/dev/null
    log "container $NAME is running"
    return
  fi
  "$ENGINE" image inspect "$IMAGE" >/dev/null 2>&1 || die "image $IMAGE not found; run: $0 build"

  local mount_opt=""
  # :z relabels the repo so SELinux lets the container write to it.
  selinux_enforcing && mount_opt=":z"

  local args=(
    -d --name "$NAME" --hostname dtp
    --network host --ipc host
    -v "$REPO_ROOT:$WS_IN$mount_opt"
    -w "$WS_IN"
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
    -e PX4_DIR=/opt/PX4-Autopilot
    # Keep ROS 2 discovery on this host, so firewalld on the host interface
    # does not get in the way and other machines' ROS graphs stay out.
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    # Same for Gazebo: gz-transport otherwise picks the LAN interface for its
    # discovery multicast (UDP 10317/10318), which firewalld drops on Rocky.
    # Then some gz topics connect and others (camera_info) never do.
    -e GZ_IP=127.0.0.1
  )
  if is_podman && is_rootless; then
    # Map the host user to the image's `ubuntu` user (uid 1000), so files in
    # the repo stay owned by the host user.
    args+=(--userns "keep-id:uid=1000,gid=1000")
  fi

  local gpu; gpu="$(detect_gpu)"
  case "$gpu" in
    nvidia)
      if is_podman; then args+=(--device nvidia.com/gpu=all); else args+=(--gpus all); fi
      args+=(-e NVIDIA_DRIVER_CAPABILITIES=all) ;;
    dri)
      args+=(--device /dev/dri)
      is_podman && args+=(--group-add keep-groups) ;;
    none) ;;
    *) die "unknown DTP_GPU=$gpu" ;;
  esac
  # No GPU device at all: render with Mesa llvmpipe on the CPU, as CI does.
  if [[ "$gpu" == none ]]; then args+=(-e DTP_SOFTWARE_GL=1); fi

  if use_display; then
    args+=(-e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -n "${XAUTHORITY:-}" && -f "$XAUTHORITY" ]]; then
      args+=(-v "$XAUTHORITY:/tmp/.Xauthority:ro" -e XAUTHORITY=/tmp/.Xauthority)
    fi
    # SELinux keeps container_t away from the X server's socket. Dropping the
    # label for this container is the usual fix for GUI containers.
    selinux_enforcing && args+=(--security-opt label=disable)
  fi

  if [[ -n "${DTP_RUN_ARGS:-}" ]]; then
    local extra; read -r -a extra <<<"$DTP_RUN_ARGS"; args+=("${extra[@]}")
  fi

  log "creating $NAME (engine=$ENGINE gpu=$gpu display=$(use_display && echo yes || echo no))"
  "$ENGINE" run "${args[@]}" "$IMAGE" sleep infinity >/dev/null
}

ensure_up() { container_running || cmd_up; }

in_container() {
  local tty=()
  [[ -t 0 && -t 1 ]] && tty=(-it)
  "$ENGINE" exec "${tty[@]}" "$NAME" bash -lc "$*"
}

# Expanded inside the container, hence single quotes.
# shellcheck disable=SC2016
gl_env='if [ "${DTP_SOFTWARE_GL:-0}" = 1 ]; then export LIBGL_ALWAYS_SOFTWARE=1; fi'

cmd_bootstrap() { ensure_up; in_container "bash scripts/bootstrap_ws.sh $*"; }

cmd_test() {
  ensure_up
  # PYTHONNOUSERSITE: PX4's setup pip-installs NumPy 2 into ~/.local, which
  # breaks the system OpenCV (built against NumPy 1). colcon test needs it too.
  in_container "set -e
    export PYTHONNOUSERSITE=1
    (cd drone_ws/src/dtp_perception && python3 -m pytest -q test)
    (cd drone_ws/src/dtp_test && python3 -m pytest -q test)
    source /opt/ros/jazzy/setup.bash
    cd drone_ws
    colcon test --packages-select dtp_perception dtp_test dtp_bringup --event-handlers console_direct+
    colcon test-result --verbose"
}

cmd_smoke() {
  ensure_up
  in_container "$gl_env; bash scripts/smoke_test.sh ${1:-400}"
}

cmd_sim() {
  use_display || die "no display: run from a desktop session (DISPLAY must be set)"
  if command -v xhost >/dev/null; then
    xhost "+SI:localuser:$(id -un)" >/dev/null 2>&1 || true
    # Rootful Docker connects as the image's user, not the host user.
    is_podman || xhost +local: >/dev/null 2>&1 || true
  fi
  ensure_up
  in_container "$gl_env; source drone_ws/install/setup.bash && ros2 launch dtp_bringup sim.launch.py $*"
}

cmd_doctor() {
  echo "engine:      $ENGINE ($("$ENGINE" --version 2>/dev/null | head -1))"
  echo "rootless:    $(is_rootless && echo yes || echo no)"
  echo "selinux:     $(command -v getenforce >/dev/null && getenforce || echo n/a)"
  echo "gpu:         $(detect_gpu)"
  echo "display:     $(use_display && echo "yes ($DISPLAY)" || echo no)"
  echo "image:       $("$ENGINE" image inspect "$IMAGE" >/dev/null 2>&1 && echo "$IMAGE present" || echo "$IMAGE missing")"
  echo "container:   $(container_running && echo running || (container_exists && echo stopped || echo none))"
  if [[ -f /etc/os-release ]]; then
    # shellcheck disable=SC1091
    echo "host:        $(. /etc/os-release; echo "$PRETTY_NAME")"
  fi
}

cmd="${1:-}"; shift || true
case "$cmd" in
  build)     cmd_build "$@" ;;
  up)        cmd_up ;;
  bootstrap) cmd_bootstrap "$@" ;;
  test)      cmd_test ;;
  smoke)     cmd_smoke "$@" ;;
  sim)       cmd_sim "$@" ;;
  shell)     ensure_up; "$ENGINE" exec -it "$NAME" bash -l ;;
  exec)      ensure_up; in_container "$@" ;;
  all)       cmd_build; cmd_up; cmd_bootstrap; cmd_test; cmd_smoke "${1:-400}" ;;
  down)      container_exists && "$ENGINE" rm -f "$NAME" >/dev/null; log "removed $NAME" ;;
  doctor)    cmd_doctor ;;
  ""|-h|--help|help) sed -n '2,27p' "$0" | sed 's/^# \{0,1\}//' ;;
  *) die "unknown command: $cmd (try --help)" ;;
esac
