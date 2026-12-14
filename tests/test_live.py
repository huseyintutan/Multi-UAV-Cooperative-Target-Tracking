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
    found = tracker.predicted(30.5)
    assert found.position == pytest.approx([4575, 2000, 4575], abs=30) and found.sigma < 100 and found.fresh
    assert found.velocity == pytest.approx([150, 0, 150], abs=15)
    assert tracker.predicted(45) is None and not tracker.predicted(45, max_age=20).fresh
    assert tracker.predicted(60, max_age=20) is None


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


class Found:
    def __init__(self, sigma, fresh=True):
        self.prediction = tracking.Prediction(np.array([1.0, 2, 3]), np.array([4.0, 5, 6]), sigma, fresh)

    def predicted(self, t, max_age):
        return self.prediction


def test_estimate_is_steered_by_only_when_asked_and_usable(monkeypatch):
    place, velocity = (9, 9, 9), (7, 7, 7)
    truth = (place, velocity, "truth")
    assert pursuit.target_state(place, velocity, Found(10), 0) == truth
    monkeypatch.setattr(pursuit, "follow_estimate", True)
    assert pursuit.target_state(place, velocity, Found(10), 0) == ((1, 2, 3), (4, 5, 6), "estimate")
    assert pursuit.target_state(place, velocity, Found(10, fresh=False), 0)[2] == "memory"
    assert pursuit.target_state(place, velocity, Found(5000), 0) == truth
    assert pursuit.target_state(place, velocity, None, 0) == truth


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
