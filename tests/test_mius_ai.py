"""The project AI (mius_ai.py) steers by what pursuit.py says, without a simulator."""
from types import SimpleNamespace

import numpy as np
import pytest

import harfang_stub

harfang_stub.install()
import mius_ai  # noqa: E402
import pursuit  # noqa: E402


class Autopilot:
    def __init__(self):
        self.heading = self.speed = self.altitude = None

    def set_autopilot_heading(self, value):
        self.heading = value

    def set_autopilot_speed(self, value):
        self.speed = value

    def set_autopilot_altitude(self, value):
        self.altitude = value


def place(x, y, z):
    position = SimpleNamespace(x=x, y=y, z=z)
    return SimpleNamespace(GetTransform=lambda: SimpleNamespace(GetPos=lambda: position))


class Tracker:
    def predicted(self, t):
        return np.array([1000.0, 3000, 6000]), 50.0

    def own_position(self, name, truth):
        return np.add(truth, (0, 100, 1000))


@pytest.fixture
def device(monkeypatch):
    monkeypatch.setattr(mius_ai.telemetry, "tracker", Tracker())
    found = mius_ai.MiusIAControlDevice.__new__(mius_ai.MiusIAControlDevice)
    found.telemetry = SimpleNamespace(time=10.0, guidance=None)
    found.IA_flag_go_to_target = False
    return found


def fly(device):
    aircraft = SimpleNamespace(name="ally_2", parent_node=place(0, 2000, 0))
    target = SimpleNamespace(get_parent_node=lambda: place(0, 2000, 5000))
    td = SimpleNamespace(targets=[target], target_id=1, target_altitude=2000)
    autopilot = Autopilot()
    device.follow_target(aircraft, td, autopilot, 2000)
    return autopilot


def test_steers_by_the_truth_by_default(device):
    autopilot = fly(device)
    assert device.telemetry.guidance == "truth"
    assert autopilot.heading == pytest.approx(0) and autopilot.altitude == 2000
    assert device.IA_flag_go_to_target


def test_follow_steers_by_the_estimate_and_its_gps_position(device, monkeypatch):
    monkeypatch.setattr(pursuit, "follow_estimate", True)
    autopilot = fly(device)
    assert device.telemetry.guidance == "estimate"
    # Aim (1000, 6000) seen from the believed own position (0, 1000)
    assert autopilot.heading == pytest.approx(np.degrees(np.arctan2(1000, 5000)))
    # 900 m to climb from the believed altitude of 2100, a tenth of it at a time
    assert autopilot.altitude == pytest.approx(2090)
