#!/usr/bin/env bash
# Prepare a Rocky Linux 9 (or other RHEL 9 family) host to run the pipeline
# in its container. Run as your normal user; it calls sudo where it must.
# Safe to re-run.
#
# Usage: scripts/rocky9/host_setup.sh [--docker] [--nvidia]
#   (default)  rootless Podman, the engine RHEL 9 ships
#   --docker   install Docker CE from download.docker.com instead
#   --nvidia   install the NVIDIA Container Toolkit (needs the NVIDIA driver already working)
set -euo pipefail

WANT_DOCKER=0
WANT_NVIDIA=0
for arg in "$@"; do
  case "$arg" in
    --docker) WANT_DOCKER=1 ;;
    --nvidia) WANT_NVIDIA=1 ;;
    -h|--help) sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 2 ;;
  esac
done

log() { echo "[host_setup] $*"; }
warn() { echo "[host_setup] WARNING: $*" >&2; }

[[ $EUID -ne 0 ]] || { echo "Run this as your normal user, not root." >&2; exit 1; }

# shellcheck disable=SC1091
. /etc/os-release
if [[ " ${ID} ${ID_LIKE:-} " != *" rhel "* || "${VERSION_ID%%.*}" != 9 ]]; then
  warn "this script targets RHEL 9 family hosts; found $PRETTY_NAME. Continuing anyway."
fi
ME="$(id -un)"

log "installing base tools"
# xhost lets the container draw Gazebo's window on your desktop.
sudo dnf install -y git xorg-x11-server-utils dnf-plugins-core

if [[ $WANT_DOCKER == 1 ]]; then
  log "installing Docker CE"
  # podman-docker and buildah conflict with docker-ce's CLI/containerd.
  sudo dnf remove -y podman-docker runc 2>/dev/null || true
  sudo dnf config-manager --add-repo https://download.docker.com/linux/rhel/docker-ce.repo
  sudo dnf install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin
  sudo systemctl enable --now docker
  sudo usermod -aG docker "$ME"
  log "added $ME to the docker group; log out and back in for it to apply"
else
  log "installing Podman"
  sudo dnf install -y podman
  # Rootless Podman needs subordinate uid/gid ranges for the user.
  if ! grep -q "^$ME:" /etc/subuid || ! grep -q "^$ME:" /etc/subgid; then
    log "adding subuid/subgid ranges for $ME"
    sudo usermod --add-subuids 100000-165535 --add-subgids 100000-165535 "$ME"
    podman system migrate || true
  fi
  # Keep the long-lived dev container (and a tmux session) alive after logout.
  sudo loginctl enable-linger "$ME"
fi

# Integrated graphics: the container reaches /dev/dri through the user's groups.
if [[ -d /dev/dri ]]; then
  for g in video render; do
    if getent group "$g" >/dev/null && ! id -nG "$ME" | tr ' ' '\n' | grep -qx "$g"; then
      sudo usermod -aG "$g" "$ME"
      log "added $ME to group $g (log out and back in for it to apply)"
    fi
  done
else
  log "no /dev/dri: Gazebo will render on the CPU (slower, but the smoke test still runs)"
fi

if [[ $WANT_NVIDIA == 1 ]]; then
  command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null \
    || { echo "The NVIDIA driver is not working (nvidia-smi failed). Install it first." >&2; exit 1; }
  log "installing the NVIDIA Container Toolkit"
  curl -fsSL https://nvidia.github.io/libnvidia-container/stable/rpm/nvidia-container-toolkit.repo \
    | sudo tee /etc/yum.repos.d/nvidia-container-toolkit.repo >/dev/null
  sudo dnf install -y nvidia-container-toolkit
  if [[ $WANT_DOCKER == 1 ]]; then
    sudo nvidia-ctk runtime configure --runtime=docker
    sudo systemctl restart docker
  else
    sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml
  fi
fi

# The image is large (ROS 2 desktop + Gazebo + PX4 build, ~12 GB).
store="$HOME/.local/share/containers"
[[ $WANT_DOCKER == 1 ]] && store=/var/lib/docker
mkdir -p "$store" 2>/dev/null || true
avail_gb=$(df -Pk "$store" 2>/dev/null | awk 'NR==2 {print int($4/1048576)}')
if [[ -n "${avail_gb:-}" && "$avail_gb" -lt 30 ]]; then
  warn "only ${avail_gb} GB free under $store; the image and build need about 30 GB"
fi

if command -v getenforce >/dev/null; then
  log "SELinux is $(getenforce); scripts/dtp_container.sh handles the labels"
fi

log "done. Next:"
echo "  scripts/dtp_container.sh doctor"
echo "  scripts/dtp_container.sh all      # build image, build workspace, tests, smoke test"
