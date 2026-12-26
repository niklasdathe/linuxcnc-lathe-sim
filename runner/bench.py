#!/usr/bin/env python3
"""The real lathe's configuration without its board: python3 runner/bench.py [--linuxcnc-dir DIR] [INI]

Original code (proprietary, see LICENSE). LinuxCNC's `hm2_spix` wants the SPI port of a Raspberry Pi. `hal/spidev_bench.c`, built
here with the system's C compiler and preloaded, gives it one that leads to `hal/mesa_7c81_sim.py`. A LinuxCNC whose `rtapi_app`
is installed setuid takes no preloaded library from a normal user: start this as root there.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SOURCE = os.path.join(REPO, "hal", "spidev_bench.c")
INI = os.path.join(REPO, "configs", "intui_lathe_7c81", "intui_lathe_7c81_bench_axis.ini")


def preload() -> str:
    """Path of the built library; built once for each version of its source."""
    with open(SOURCE, "rb") as fh:
        key = hashlib.sha1(fh.read()).hexdigest()[:12]
    lib = os.path.join(tempfile.gettempdir(), f"spidev_bench_{os.getuid()}_{key}.so")
    if not os.path.exists(lib):
        compiler = shutil.which("cc") or shutil.which("gcc")
        if not compiler:
            raise SystemExit("bench: a C compiler is needed for hal/spidev_bench.c (Debian: apt install gcc)")
        part = f"{lib}.{os.getpid()}"
        subprocess.run([compiler, "-shared", "-fPIC", "-O2", "-o", part, SOURCE, "-ldl"], check=True)
        os.replace(part, lib)
    return lib


def with_board(env: dict[str, str], ini: str) -> dict[str, str]:
    """The same environment, and the simulated SPI port if this (flat) ini runs on the bench."""
    with open(ini, encoding="utf-8") as fh:
        if "[BENCH]" not in fh.read():
            return env
    return env | {"LD_PRELOAD": " ".join(filter(None, (preload(), env.get("LD_PRELOAD"))))}


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("ini", nargs="?", default=INI)
    p.add_argument("--linuxcnc-dir", default=os.environ.get("LINUXCNC_DIR"), help="a run-in-place LinuxCNC; else the installed one")
    a = p.parse_args()
    env = os.environ | {"LD_PRELOAD": preload()}
    if os.geteuid() == 0:
        env.setdefault("RTAPI_UID", "65534")
    start = "exec linuxcnc \"$0\""
    if a.linuxcnc_dir:
        start = f'source "{a.linuxcnc_dir}/scripts/rip-environment" && {start}'
    return subprocess.run(["bash", "-c", start, os.path.abspath(a.ini)], env=env, check=False).returncode


if __name__ == "__main__":
    sys.exit(main())
