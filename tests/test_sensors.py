import numpy as np
import pytest

import sensors


def flight(ally=(0, 1000, 0), target=(0, 1000, 3000), heading=0, seconds=5):
    packets = []
    for i in range(seconds * 20 + 1):
        for name, side, position in (("ally_1", "ally", ally), ("ennemy_1", "target", target)):
            packets.append({"id": name, "side": side, "sim_time": i / 20, "position": list(position),
                            "heading": heading, "pitch": 0})
    return packets


def quiet():
    config = sensors.load_config()
    config["own"] = {"position_sigma_m": 0, "attitude_sigma_deg": 0}
    for name in ("ir", "eo"):
        config[name]["angle_sigma_mrad"] = 0
    config["lrf"]["range_sigma_m"] = 0
    return config


def test_angles_and_range_without_noise():
    found = sensors.simulate(flight(target=(3000, 1000, 3000), heading=45), quiet())
    angle = next(m for m in found if m["sensor"] == "ir")
    distance = next(m for m in found if m["sensor"] == "lrf")
    assert angle["azimuth"] == pytest.approx(np.pi / 4) and angle["elevation"] == 0
    assert distance["range"] == pytest.approx(3000 * np.sqrt(2))


def test_rates():
    found = sensors.simulate(flight(), quiet())
    assert sum(m["sensor"] == "ir" for m in found) == 101
    assert sum(m["sensor"] == "lrf" for m in found) == 6


def test_range_limits_and_field_of_view():
    kinds = lambda **k: {m["sensor"] for m in sensors.simulate(flight(**k), quiet())}
    assert kinds(target=(0, 1000, 9000)) == {"ir", "eo"}
    assert kinds(target=(0, 1000, 15000)) == {"ir"}
    assert kinds(target=(0, 1000, 25000)) == set()
    assert kinds(heading=180) == set()


def test_seed_repeats_and_rangefinder_does_not_change_the_angles():
    config = sensors.load_config()
    angles = lambda **k: [m["azimuth"] for m in sensors.simulate(flight(), config, **k) if "azimuth" in m]
    assert angles(seed=1) == angles(seed=1) == angles(seed=1, use_range=False)
    assert angles(seed=1) != angles(seed=2)


def biased(tau):
    config = quiet()
    config["own"] = {"position_bias_sigma_m": 3.0, "bias_time_constant_s": tau}
    return config


def test_gps_bias_is_shared_by_all_samples():
    found = sensors.simulate(flight(), biased(0))
    offsets = np.array([m["own"] for m in found]) - [0, 1000, 0]
    assert np.linalg.norm(offsets[0]) > 0.1
    assert offsets == pytest.approx(np.tile(offsets[0], (len(offsets), 1)))
    assert found[0]["own_bias_sigma"] == 3.0


def test_gps_bias_drifts_with_its_time_constant():
    offset = lambda tau: np.array([m["own"] for m in sensors.simulate(flight(seconds=60), biased(tau))]) - [0, 1000, 0]
    slow, fast = offset(6000), offset(1)
    assert 0 < np.abs(np.diff(slow, axis=0)).max() < 0.2
    assert np.abs(np.diff(fast, axis=0)).max() > 0.5
