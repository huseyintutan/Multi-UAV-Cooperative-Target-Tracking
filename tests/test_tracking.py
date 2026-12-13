import numpy as np
import pytest

import ekf_module
import evaluate
import fusion
import sensors


def flight(seconds=30):
    """Three aircraft behind a target that flies straight north-east."""
    packets = []
    velocity = np.array([150.0, 0, 150.0])
    offsets = {"ally_1": (-800, -100, -1500), "ally_2": (900, 0, -1400), "ally_3": (0, 500, -2000)}
    for i in range(seconds * 10 + 1):
        t = i / 10
        target = np.array([0, 2000, 0]) + velocity * t
        for name, position in [("ennemy_1", target)] + [(n, target + o) for n, o in offsets.items()]:
            packets.append({"id": name, "side": "target" if name == "ennemy_1" else "ally", "sim_time": t,
                            "position": position.tolist(), "heading": 45, "pitch": 0})
    return packets


@pytest.mark.parametrize("model, jacobian", [(ekf_module.angle_model, ekf_module.angle_jacobian),
                                             (ekf_module.range_model, ekf_module.range_jacobian)])
def test_jacobian(model, jacobian):
    x, own = np.array([2000.0, 900, -1500, 10, 20, 30]), np.array([100.0, 200, 300])
    numeric = np.column_stack([(model(x + d, own) - model(x - d, own)) / 0.02 for d in np.eye(6) * 0.01])
    assert jacobian(x, own) == pytest.approx(numeric, rel=1e-6, abs=1e-9)


def bearing(own, target):
    azimuth, elevation = sensors.angles(np.subtract(target, own))
    return {"azimuth": azimuth, "elevation": elevation, "own": np.array(own, float),
            "own_sigma": 3, "sigma_angle": 0.002}


def test_triangulate():
    target = [500, 1500, 4000]
    position, *_ = ekf_module.triangulate([bearing([0, 1000, 0], target), bearing([2000, 1000, 0], target)])
    assert position == pytest.approx(target)
    assert ekf_module.triangulate([bearing([0, 1000, 0], target), bearing([1, 1000, 0], target)]) is None


def test_update_across_north():
    """Azimuth 359.9 and 0.1 degrees are close, not 359.8 apart."""
    tracker = ekf_module.TargetTracker(0, np.array([-2.0, 0, 1000]), np.eye(3) * 100)
    tracker.update({"t": 0, "own": np.zeros(3), "own_sigma": 1, "sigma_angle": 0.001,
                    "azimuth": np.radians(0.1), "elevation": 0})
    assert -2 < tracker.state[0][0] < 3 and tracker.state[0][2] == pytest.approx(1000, abs=1)


def test_covariance_intersection():
    x = np.zeros(6)
    a, b = np.diag([1.0, 100, 100, 1, 1, 1]), np.diag([100.0, 1, 100, 1, 1, 1])
    _, covariance = fusion.covariance_intersection([(x, a), (x, b)])
    assert np.trace(covariance[:3, :3]) < min(np.trace(a[:3, :3]), np.trace(b[:3, :3]))
    same, same_covariance = fusion.covariance_intersection([(x + 1, a), (x + 1, a)])
    assert same == pytest.approx(x + 1) and same_covariance == pytest.approx(a)


@pytest.mark.parametrize("use_range", [True, False])
def test_three_aircraft_track_the_target(use_range):
    run, common = evaluate.one_run(flight(), sensors.load_config(), 0, use_range)
    assert len(common) > 100
    assert np.median(run["central"][:, 0]) < 20
    if use_range:
        assert np.median(run["fused"][:, 0]) < np.median(run["single"][..., 0]) < 30


def test_evaluate_writes_results(tmp_path):
    evaluate.write(evaluate.evaluate(flight(10), sensors.load_config(), 2), tmp_path)
    assert {p.name for p in tmp_path.iterdir()} == {"errors.csv", "errors.png"}


def test_filter_that_knows_the_gps_bias_is_not_too_sure():
    """With a constant GPS bias a filter that takes every sample as independent is overconfident."""
    config = sensors.load_config()
    config["own"].update(position_sigma_m=0.5, position_bias_sigma_m=10.0, bias_time_constant_s=0)
    nees = lambda **o: np.median(np.concatenate([evaluate.one_run(flight(), config, s, True, **o)[0]["central"][:, 2]
                                                 for s in range(4)]))
    assert nees(consider_bias=True) < 6 < nees(consider_bias=False)


def test_turn_motion_matches_small_steps():
    x = np.array([0, 1000, 0, 100.0, 5, 200.0, 0.1])
    y = x.copy()
    for _ in range(2000):
        y = ekf_module.turn_motion(y, 0.0005)
    assert ekf_module.turn_motion(x, 1.0) == pytest.approx(y)
    straight = ekf_module.turn_motion(np.array([0, 0, 0, 10.0, 1, 20, 0]), 2.0)
    assert straight == pytest.approx([20, 2, 40, 10, 1, 20, 0])


def turning(seconds=40, rate=np.radians(12)):
    """The target turns right at 12 deg/s from t = 10 s for 7.5 s, the aircraft are 5-7 km away."""
    packets, position, heading = [], np.array([0, 2000.0, 0]), 0.0
    offsets = {"ally_1": (-3000, -100, -5000), "ally_2": (3000, 0, -5000), "ally_3": (0, 500, -7000)}
    for i in range(seconds * 10 + 1):
        t = i / 10
        for name, p in [("ennemy_1", position)] + [(n, position + o) for n, o in offsets.items()]:
            packets.append({"id": name, "side": "target" if name == "ennemy_1" else "ally", "sim_time": t,
                            "position": p.tolist(), "heading": 0, "pitch": 0})
        position = position + 0.1 * 220 * np.array([np.sin(heading), 0, np.cos(heading)])
        heading += 0.1 * rate if 10 <= t < 17.5 else 0
    return packets


def test_imm_follows_a_turn_better():
    """The aircraft keep their place while the target turns, so only the motion model differs."""
    error = lambda model: np.sqrt(np.mean(np.concatenate(
        [evaluate.one_run(turning(), sensors.load_config(), s, True, model=model)[0]["central"][:, 0]
         for s in range(3)]) ** 2))
    assert error("imm") < 0.9 * error("cv")


def test_imm_mode_follows_the_turn():
    tracker = fusion.Fusion(["ally_1", "ally_2", "ally_3"])
    probability = {}
    for m in sensors.simulate(turning(), sensors.load_config()):
        tracker.add(m)
        if tracker.central is not None:
            probability[round(m["t"])] = tracker.central.mode_probabilities["ct"]
    assert probability[16] > 0.6 > probability[8]


def blind(measurements, name, start, end):
    return [m for m in measurements if not (m["id"] == name and start < m["t"] < end)]


def test_filter_without_measurements_is_dropped_and_starts_again():
    """An EKF that is updated after a long gap diverges, so it has to start from new measurements."""
    packets = flight(40)
    tracker = fusion.Fusion(["ally_1", "ally_2", "ally_3"])
    known = {}
    for m in blind(sensors.simulate(packets, sensors.load_config()), "ally_1", 5, 30):
        tracker.add(m)
        known[round(m["t"], 1)] = set(tracker.local)
    assert "ally_1" in known[14] and "ally_1" not in known[16] and "ally_1" in known[32]
    assert "ally_3" in known[16]  # ally_2 never sees the target in this flight
    position = tracker.local["ally_1"].state[0][:3]
    assert position == pytest.approx([6000, 2000, 6000], abs=60)


def test_nothing_is_estimated_when_every_aircraft_lost_the_target():
    tracker = fusion.Fusion(["ally_1", "ally_2", "ally_3"])
    for m in sensors.simulate(flight(5), sensors.load_config()):
        tracker.add(m)
    assert tracker.best(6) is not None
    assert tracker.best(5 + fusion.LOST_AFTER + 1) is None


def test_diverged_filter_is_recognised():
    measurement = {"own": np.zeros(3), "own_sigma": 1, "sigma_angle": 0.001, "elevation": 0}
    tracker = ekf_module.TargetTracker(0, np.array([0.0, 0, 1000]), np.eye(3))
    tracker.update({**measurement, "t": 0, "azimuth": 1.0})
    assert tracker.healthy  # one bad measurement is not enough
    tracker = ekf_module.TargetTracker(0, np.array([0.0, 0, 1000]), np.eye(3))
    tracker.surprises = ekf_module.MAX_SURPRISES
    assert not tracker.healthy
    tracker.update({**measurement, "t": 0, "azimuth": 0.0})
    assert tracker.healthy  # a fitting measurement clears the count
    tracker.x[:, 3] = 1e4
    assert not tracker.healthy
