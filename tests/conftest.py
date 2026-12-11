"""Shared fixtures for the LinuxCNC lathe-sim verification suite.

Every live test needs a built LinuxCNC `uspace` tree: set LINUXCNC_DIR (and
LD_LIBRARY_PATH=$LINUXCNC_DIR/lib, as the repo CI does). Without it the live tests
skip with an explicit reason; the static tests still run.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "runner"))

from lcnc_session import run_session  # noqa: E402

with open(os.path.join(REPO, "machines.json"), "r", encoding="utf-8") as _fh:
    MACHINES = json.load(_fh)["machines"]

MACHINE_IDS = list(MACHINES)
LIVE_REASON = "LINUXCNC_DIR is not set (point it at a built LinuxCNC uspace tree to run live simulation tests)"


@pytest.fixture(scope="session")
def lcnc() -> str:
    d = os.environ.get("LINUXCNC_DIR")
    if not d:
        pytest.skip(LIVE_REASON)
    d = os.path.abspath(d)
    if not os.path.exists(os.path.join(d, "scripts", "linuxcnc")):
        pytest.fail(f"LINUXCNC_DIR={d} does not contain a built LinuxCNC tree")
    return d


@pytest.fixture(scope="session")
def ini_info(lcnc):
    """machine id -> dict of values read through LinuxCNC's own `inivar` (runner/read_ini.py)."""
    cache: dict[str, dict] = {}

    def get(mid: str) -> dict:
        if mid not in cache:
            out = subprocess.run(
                [sys.executable, os.path.join(REPO, "runner", "read_ini.py"), "--linuxcnc-dir", lcnc,
                 "--ini", os.path.join(REPO, MACHINES[mid]["ini"])],
                capture_output=True, text=True, check=True,
            ).stdout
            cache[mid] = json.loads(out)
        return cache[mid]

    return get


@pytest.fixture(scope="session")
def sim(lcnc):
    """Callable: sim(machine_id, ngc_text, **kw) -> measured session dict (headless ini of that machine)."""

    def run(mid: str, ngc: str, **kw):
        return run_session(lcnc, os.path.join(REPO, MACHINES[mid]["ini"]), ngc, **kw)

    return run


def pytest_generate_tests(metafunc):
    if "machine" in metafunc.fixturenames:
        metafunc.parametrize("machine", MACHINE_IDS)
