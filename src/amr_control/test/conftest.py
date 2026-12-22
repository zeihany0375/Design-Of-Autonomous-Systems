"""Shared test fixtures: parameters and gains from the package config folder."""

import sys
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(PACKAGE_ROOT / "tools"))
DATA = Path(__file__).resolve().parent / "data"
CONFIG = PACKAGE_ROOT / "config"


@pytest.fixture(scope="session")
def P():
    from amr_control.params import load_params

    return load_params(CONFIG / "robot_params.yaml")


@pytest.fixture(scope="session")
def schedule(P):
    from amr_control.gains import gain_schedule

    return gain_schedule(P)
