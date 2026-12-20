"""The project AI (mius_ai.py) steers by what pursuit.py says, without a simulator."""
from types import SimpleNamespace

import numpy as np
import pytest

import harfang_stub

harfang_stub.install()
import mius_ai  # noqa: E402
import pursuit  # noqa: E402
import tracking  # noqa: E402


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
    def predicted(self, t, max_age):
        return tracking.Prediction(np.array([1000.0, 3000, 6000]), np.array([0.0, 0, 200]), 50.0, True)

    def own_position(self, name, truth):
        return np.add(truth, (0, 100, 1000))


@pytest.fixture
def device(monkeypatch):
    monkeypatch.setattr(mius_ai.telemetry, "tracker", Tracker())
    found = mius_ai.MiusIAControlDevice.__new__(mius_ai.MiusIAControlDevice)
    found.telemetry = SimpleNamespace(time=10.0, guidance=None)
    found.IA_flag_go_to_target = False
    found.guidance = pursuit.Guidance()
    monkeypatch.setattr(pursuit, "data_link", pursuit.DataLink())
    return found


def fly(device):
    aircraft = SimpleNamespace(name="ally_2", parent_node=place(0, 2000, 0), flight_link=None)
    target = SimpleNamespace(get_parent_node=lambda: place(0, 2000, 5000),
                             get_move_vector=lambda: SimpleNamespace(x=0, y=0, z=200))
    td = SimpleNamespace(targets=[target], target_id=1, target_altitude=2000)
    autopilot = Autopilot()
    device.follow_target(aircraft, td, autopilot, 2000)
    return autopilot


def test_steers_by_the_truth_by_default(device):
    autopilot = fly(device)
    assert device.telemetry.guidance == "truth"
    assert autopilot.heading == pytest.approx(0) and autopilot.altitude == 2080
    assert 200 < autopilot.speed < 500
    assert device.IA_flag_go_to_target
    assert pursuit.data_link.others("ally_1", 10.0) == [(0, 2000, 0)]


def test_follow_steers_by_the_estimate_and_its_gps_position(device, monkeypatch):
    monkeypatch.setattr(pursuit, "follow_estimate", True)
    autopilot = fly(device)
    assert device.telemetry.guidance == "estimate"
    # Its place is 2900 m behind the estimate, seen from the believed own position (0, 1000)
    distance = np.hypot(1000, 2100)
    closing = min(pursuit.GAP_GAIN * distance, np.sqrt(2 * pursuit.BRAKING * distance))
    east, north = closing * np.array([1000, 2100]) / distance
    assert autopilot.heading == pytest.approx(np.degrees(np.arctan2(east, 200 + north)))
    assert autopilot.speed == pytest.approx(np.hypot(east, 200 + north))
    # 1700 m to climb from the believed altitude of 2100, a tenth of it at a time
    assert autopilot.altitude == pytest.approx(2170)


def test_the_flight_model_gets_the_whole_height_difference(device, monkeypatch):
    monkeypatch.setattr(pursuit, "follow_estimate", True)
    monkeypatch.setattr(mius_ai.flight_link, "max_speed", lambda aircraft: 300.0)
    autopilot = fly(device)
    assert autopilot.altitude == pytest.approx(3700) and autopilot.speed == pytest.approx(300)
