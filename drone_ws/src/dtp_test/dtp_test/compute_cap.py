"""Run the companion-computer software under a Jetson-sized CPU and memory budget.

Simulated HIL keeps the simulator on the big machine but squeezes the
perception and landing nodes into roughly the compute of the companion
computer that would fly them. Budgets are in x86-core equivalents: our stack is
Python on the CPU, and an Orin's Cortex-A78AE core does roughly half the work
of a current desktop core on that kind of code, so a 6-core Orin Nano is about
1.5 desktop cores once the OS, camera driver and DDS take their share. These
are coarse, documented approximations (see docs/HIL.md), meant to expose
timing problems, not to predict Jetson frame rates.

Mechanisms, tried in order:
  1. cgroup v2 or v1 directly, when running as root (a dev container).
  2. ``sudo -n systemd-run --scope`` with CPUQuota/MemoryMax (CI runners).
  3. ``taskset`` pinning to whole cores (no memory cap), with a warning.

  python3 -m dtp_test.compute_cap --profile orin_nano -- ros2 run dtp_landing landing ...
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import subprocess
import sys
from typing import List, Optional, Tuple

# name: (x86-core equivalents, memory MB)
PROFILES = {
    "none": (0.0, 0),
    "orin_nano": (1.5, 3072),
    "orin_nx": (2.5, 6144),
    "xavier_nx": (1.0, 3072),
    "rpi5": (1.0, 3072),
}


def cgroup_root() -> Tuple[Optional[str], str]:
    """(writable cgroup base for cpu, version) or (None, reason)."""
    if os.path.exists("/sys/fs/cgroup/cgroup.controllers"):
        base = "/sys/fs/cgroup"
        return (base, "v2") if os.access(base, os.W_OK) else (None, "v2 not writable")
    if os.path.isdir("/sys/fs/cgroup/cpu"):
        return ("/sys/fs/cgroup", "v1") if os.access("/sys/fs/cgroup/cpu", os.W_OK) else (None, "v1 not writable")
    return None, "no cgroup fs"


def make_cgroup(name: str, cpus: float, mem_mb: int) -> Optional[List[str]]:
    """Create the cgroup(s); return the cgroup.procs files to join, or None if not possible."""
    base, ver = cgroup_root()
    if base is None:
        return None
    period = 100000
    quota = int(cpus * period)
    if ver == "v2":
        try:
            with open(os.path.join(base, "cgroup.subtree_control"), "w") as f:
                f.write("+cpu +memory")
        except OSError:
            pass
        d = os.path.join(base, name)
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "cpu.max"), "w") as f:
            f.write(f"{quota} {period}")
        if mem_mb:
            with open(os.path.join(d, "memory.max"), "w") as f:
                f.write(str(mem_mb * 1024 * 1024))
        return [os.path.join(d, "cgroup.procs")]
    procs = []
    d = os.path.join(base, "cpu", name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "cpu.cfs_period_us"), "w") as f:
        f.write(str(period))
    with open(os.path.join(d, "cpu.cfs_quota_us"), "w") as f:
        f.write(str(quota))
    procs.append(os.path.join(d, "cgroup.procs"))
    if mem_mb and os.access(os.path.join(base, "memory"), os.W_OK):
        m = os.path.join(base, "memory", name)
        os.makedirs(m, exist_ok=True)
        with open(os.path.join(m, "memory.limit_in_bytes"), "w") as f:
            f.write(str(mem_mb * 1024 * 1024))
        procs.append(os.path.join(m, "cgroup.procs"))
    return procs


def wrap(cmd: List[str], profile: str, name: str = "dtp_companion") -> Tuple[List[str], str]:
    """Return (command to run, description of the mechanism used)."""
    cpus, mem = PROFILES[profile]
    if cpus <= 0:
        return cmd, "none"
    procs = make_cgroup(name, cpus, mem)
    if procs is not None:
        return [sys.executable, "-m", "dtp_test.compute_cap", "--join", ",".join(procs), "--", *cmd], \
            f"cgroup cpu={cpus} mem={mem}MB"
    if shutil.which("systemd-run") and subprocess.run(["sudo", "-n", "true"], capture_output=True).returncode == 0:
        env = [f"{k}={v}" for k, v in os.environ.items() if "\n" not in v]
        return (["sudo", "-n", "systemd-run", "--scope", "--quiet", f"--uid={os.getuid()}", f"--gid={os.getgid()}",
                 "-p", f"CPUQuota={int(cpus * 100)}%", "-p", f"MemoryMax={mem}M", "--", "env", *env, *cmd],
                f"systemd scope cpu={cpus} mem={mem}MB")
    n = max(1, math.ceil(cpus))
    return ["taskset", "-c", f"0-{n - 1}", *cmd], f"taskset {n} cores (no memory cap: no cgroup access)"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", choices=sorted(PROFILES), default="orin_nano")
    ap.add_argument("--join", help="internal: cgroup.procs files to join before exec")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args(argv)
    cmd = a.cmd[1:] if a.cmd and a.cmd[0] == "--" else a.cmd
    if not cmd:
        ap.error("no command")
    if a.join:
        for p in a.join.split(","):
            with open(p, "w") as f:
                f.write(str(os.getpid()))
        os.execvp(cmd[0], cmd)
    full, how = wrap(cmd, a.profile)
    print(f"[compute_cap] {a.profile}: {how}", file=sys.stderr, flush=True)
    os.execvp(full[0], full)
    return 0


if __name__ == "__main__":
    sys.exit(main())
