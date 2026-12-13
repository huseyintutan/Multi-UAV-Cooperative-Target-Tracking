"""Simulated EO/IR camera and laser rangefinder measurements from a recording.

A recording holds the true state of every aircraft. Here noise is added to it,
so the same flight can be measured again with another seed or other sensors.
Angles are in the world frame: azimuth 0 = north, 90 = east; elevation up.
The values are in sensors.json. A measurement can not come faster than the
recording's own rate.

The own position (GPS) error has two parts: white noise (position_sigma_m),
new at every sample, and a bias that drifts slowly (position_bias_sigma_m,
a first order Gauss-Markov process with bias_time_constant_s; 0 or missing
means a constant bias). The bias does not average out, so the filters are
told about it (own_bias_sigma, own_bias_tau in every measurement).
"""
import json
from pathlib import Path

import numpy as np

CONFIG = Path(__file__).resolve().parent / "sensors.json"
SENSORS = ("ir", "eo", "lrf")


def load_config(path=CONFIG):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def direction(azimuth, elevation):
    """Unit vector (east, up, north) from angles in radians."""
    return np.array([np.sin(azimuth) * np.cos(elevation), np.sin(elevation),
                     np.cos(azimuth) * np.cos(elevation)])


def angles(vector):
    """(azimuth, elevation) in radians of an (east, up, north) vector."""
    east, up, north = vector
    return np.arctan2(east, north), np.arctan2(up, np.hypot(east, north))


def wrap(angle):
    """Difference of angles, brought into [-pi, pi)."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def tracks(packets):
    """Aircraft id -> arrays of its true states, sorted by simulation time."""
    found = {}
    for p in packets:
        found.setdefault(p["id"], []).append(p)
    result = {}
    for name, rows in found.items():
        rows.sort(key=lambda p: p["sim_time"])
        result[name] = {"side": rows[0]["side"],
                        "t": np.array([p["sim_time"] for p in rows], float),
                        "position": np.array([p["position"] for p in rows], float),
                        "heading": np.radians([p["heading"] for p in rows]),
                        "pitch": np.radians([p["pitch"] for p in rows])}
    return result


def interpolate(track, t):
    return np.array([np.interp(t, track["t"], track["position"][:, i]) for i in range(3)])


class Observer:
    """The sensors of one aircraft. number tells the aircraft's noise apart."""

    def __init__(self, name, number, config, seed=0, use_range=True):
        self.name = name
        self.config = config
        self.sensors = [s for s in SENSORS if s in config and (use_range or s != "lrf")]
        # One generator per purpose: switching the rangefinder off must not
        # change the angle noise, so the two cases can be compared
        self.own_rng = np.random.default_rng([seed, number, 0])
        self.rngs = {s: np.random.default_rng([seed, number, i + 1]) for i, s in enumerate(SENSORS)}
        self.next_time = dict.fromkeys(self.sensors, -np.inf)
        own = config["own"]
        self.bias_sigma = own.get("position_bias_sigma_m", 0.0)
        self.bias_tau = own.get("bias_time_constant_s", 0.0)
        # Own generator, so the bias does not change the other noises
        self.bias_rng = np.random.default_rng([seed, number, len(SENSORS) + 1])
        self.bias, self.bias_time = None, None
        self.own_error = None  # measured minus true own position at the last measure()

    def own_bias(self, t):
        """The GPS bias at time t, a Gauss-Markov process."""
        if self.bias is None:
            self.bias = self.bias_rng.normal(0, self.bias_sigma, 3)
        elif self.bias_tau > 0 and t > self.bias_time:
            a = np.exp(-(t - self.bias_time) / self.bias_tau)
            self.bias = a * self.bias + np.sqrt(1 - a * a) * self.bias_rng.normal(0, self.bias_sigma, 3)
        self.bias_time = t
        return self.bias

    def measure(self, t, position, heading, pitch, target):
        """Measurements at time t. Angles of the own attitude are in radians."""
        own_sigma = self.config["own"].get("position_sigma_m", 0.0)
        attitude = np.radians(self.config["own"].get("attitude_sigma_deg", 0.0))
        own = position + self.own_rng.normal(0, own_sigma, 3) + self.own_bias(t)
        self.own_error = own - position
        line = target - position
        distance = np.linalg.norm(line)
        off_nose = np.degrees(np.arccos(np.clip(direction(heading, pitch) @ line / distance, -1, 1)))
        azimuth, elevation = angles(line)
        result = []
        for sensor in self.sensors:
            spec = self.config[sensor]
            # Half a millisecond of slack, the recorded times are not exact
            if t < self.next_time[sensor] - 5e-4:
                continue
            if distance > spec["range_m"] or off_nose > spec["fov_half_angle_deg"]:
                continue
            self.next_time[sensor] = t + 1 / spec["rate_hz"]
            measurement = {"t": float(t), "id": self.name, "sensor": sensor, "own": own, "own_sigma": own_sigma,
                           "own_bias_sigma": self.bias_sigma, "own_bias_tau": self.bias_tau}
            if sensor == "lrf":
                sigma = spec["range_sigma_m"]
                measurement.update(range=distance + self.rngs[sensor].normal(0, sigma), sigma_range=sigma)
            else:
                sigma = np.hypot(spec["angle_sigma_mrad"] / 1000, attitude)
                noise = self.rngs[sensor].normal(0, sigma, 2)
                measurement.update(azimuth=wrap(azimuth + noise[0] / np.cos(elevation)),
                                   elevation=elevation + noise[1], sigma_angle=sigma)
            result.append(measurement)
        return result


def simulate(packets, config, seed=0, use_range=True):
    """Measurements of the target by every ally, sorted by time.

    Each one is a dict: t, id, sensor, own (measured own position) and either
    azimuth, elevation, sigma_angle (rad) or range, sigma_range (m).
    own_sigma is the white noise of the own position (m), own_bias_sigma and
    own_bias_tau (s) describe its slowly drifting bias.
    """
    all_tracks = tracks(packets)
    targets = [t for t in all_tracks.values() if t["side"] == "target"]
    if len(targets) != 1:
        raise ValueError("The recording needs exactly one target")
    target = targets[0]

    result = []
    allies = sorted(name for name, t in all_tracks.items() if t["side"] == "ally")
    for number, name in enumerate(allies):
        observer = Observer(name, number, config, seed, use_range)
        track = all_tracks[name]
        for i, t in enumerate(track["t"]):
            if target["t"][0] <= t <= target["t"][-1]:
                result += observer.measure(t, track["position"][i], track["heading"][i], track["pitch"][i],
                                           interpolate(target, t))
    result.sort(key=lambda m: (m["t"], m["id"]))
    return result
