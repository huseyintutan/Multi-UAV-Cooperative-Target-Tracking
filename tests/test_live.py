import numpy as np
import pytest
from test_tracking import flight

import pursuit
import tracking


def feed(tracker, packets):
    """Allies before the target at every step, as in the simulator."""
    estimates = []
    for packet in sorted(packets, key=lambda p: (p["sim_time"], p["side"])):
        packet = dict(packet)
        tracker.annotate(packet)
        if "estimate" in packet:
            estimates.append(packet["estimate"])
    return estimates


@pytest.mark.parametrize("use_range, method", [(True, "fused"), (False, "central")])
def test_live_estimate(use_range, method):
    tracker = tracking.LiveTracker(use_range=use_range)
    estimates = feed(tracker, flight())
    assert len(estimates) > 200 and estimates[-1]["method"] == method
    assert np.median([e["error"] for e in estimates[50:]]) < 20
    position, sigma = tracker.predicted(30.5)
    assert position == pytest.approx([4575, 2000, 4575], abs=30) and sigma < 100
    assert tracker.predicted(60) is None


def test_measurement_is_added_to_the_packet():
    tracker = tracking.LiveTracker()
    feed(tracker, flight(2))
    packet = dict(next(p for p in flight(3) if p["id"] == "ally_1" and p["sim_time"] == 3))
    tracker.annotate(packet)
    assert set(packet["measurement"]) == {"azimuth", "elevation", "range"}


def test_range_disappears_when_the_target_is_out_of_range():
    tracker = tracking.LiveTracker()
    shown = []
    for i in range(400):  # the target flies away from 5 to 15 km, the rangefinder reaches 8 km
        t, distance = i * 0.05, 5000 + i * 25
        ally = {"id": "ally_1", "side": "ally", "sim_time": t, "position": [0, 2000, 0], "heading": 0, "pitch": 0}
        tracker.annotate(ally)
        tracker.annotate({"id": "ennemy_1", "side": "target", "sim_time": t, "position": [0, 2000, distance]})
        shown.append((distance, ally.get("measurement", {})))
    assert all("range" in m for distance, m in shown if 5100 < distance < 7900)
    late = [m for distance, m in shown if distance > 9000]
    assert all("azimuth" in m and "range" not in m for m in late)


def test_restart_forgets_the_old_flight():
    tracker = tracking.LiveTracker()
    feed(tracker, flight(10))
    again = feed(tracker, flight(10))
    assert again[-1]["error"] < 20


def test_menu_aircraft_without_a_target_do_not_pile_up():
    tracker = tracking.LiveTracker()
    feed(tracker, [p for p in flight(20) if p["side"] == "ally"])
    assert len(tracker.waiting) < 50 and tracker.estimate is None
    assert feed(tracker, flight(10))[-1]["error"] < 20


@pytest.mark.parametrize("name, aim", [("ally_1", 1500), ("ally_2", 1000), ("ally_3", 500)])
def test_pursuit_aims_beside_the_target(name, aim):
    heading, speed = pursuit.command(name, (0, 0, 0), (1000, 0, 5000))
    assert heading == pytest.approx(np.degrees(np.arctan2(aim, 5000))) and speed == 500
    assert pursuit.command(name, (1000, 0, 4000), (1000, 0, 5000))[1] == 250
    assert pursuit.command("ally_4", (0, 0, 0), (1, 0, 1)) is None


class Found:
    def __init__(self, sigma):
        self.sigma = sigma

    def predicted(self, t):
        return np.array([1.0, 2, 3]), self.sigma


def test_estimate_is_steered_by_only_when_asked_and_usable(monkeypatch):
    truth = (9, 9, 9)
    assert pursuit.target_position(truth, Found(10), 0) == (truth, "truth")
    monkeypatch.setattr(pursuit, "follow_estimate", True)
    assert pursuit.target_position(truth, Found(10), 0) == ((1, 2, 3), "estimate")
    assert pursuit.target_position(truth, Found(5000), 0) == (truth, "truth")
    assert pursuit.target_position(truth, None, 0) == (truth, "truth")


class Believed:
    def own_position(self, name, truth):
        return None if name == "ally_9" else np.add(truth, 2.0)


def test_own_position_is_measured_only_when_following(monkeypatch):
    truth = (100.0, 1000.0, 200.0)
    assert pursuit.own_position("ally_1", truth, Believed()) == (truth, "truth")
    monkeypatch.setattr(pursuit, "follow_estimate", True)
    assert pursuit.own_position("ally_1", truth, Believed()) == ((102, 1002, 202), "measured")
    assert pursuit.own_position("ally_9", truth, Believed()) == (truth, "truth")
    assert pursuit.own_position("ally_1", truth, None) == (truth, "truth")


def test_live_tracker_gives_the_gps_position():
    tracker = tracking.LiveTracker()
    assert tracker.own_position("ally_1", (0, 0, 0)) is None
    feed(tracker, flight(2))
    error = np.linalg.norm(tracker.own_position("ally_1", (0, 0, 0)))
    assert 0 < error < 30
    assert tracker.own_position("ennemy_1", (0, 0, 0)) is None
