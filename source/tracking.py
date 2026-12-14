"""Live tracking inside the simulator, from the telemetry packets.

Every packet goes through annotate(): the allies measure the target with
simulated sensors and the filters estimate it. The results are added to the
packets, so the dashboard and the recordings get them:

    ally:   "measurement": {"azimuth", "elevation" (deg), "range" (m, if any)}
    target: "estimate": {"position", "velocity", "sigma" (m), "method", "error" (m)}

"error" is the distance to the true position, known only to a simulation.
"""
from collections import namedtuple

import numpy as np

import fusion
import sensors

SAME_TIME = 0.01  # s
MAX_WAIT = 1.0  # s, ally packets further from the newest one are dropped
NO_NEWS = 5.0  # s after which an estimate is no longer extrapolated
RANGE_PERIODS = 1.5  # a range is shown for this many periods of the rangefinder
RESTART = 1.0  # s back in time means the mission was started again

Prediction = namedtuple("Prediction", "position velocity sigma fresh")


class LiveTracker:
    def __init__(self, allies=("ally_1", "ally_2", "ally_3"), target="ennemy_1",
                 config=None, seed=0, use_range=True):
        self.allies, self.target = tuple(allies), target
        self.config = config or sensors.load_config()
        self.seed, self.use_range = seed, use_range
        self.reset()

    def reset(self):
        self.observers = {name: sensors.Observer(name, i, self.config, self.seed, self.use_range)
                          for i, name in enumerate(self.allies)}
        self.fusion = fusion.Fusion(self.allies)
        self.truth = []  # the last two (time, position) of the target
        self.waiting = []  # ally packets until the target's position at their time is known
        self.measurements = {}
        self.range_times = {}  # ally -> time of its last range
        self.estimate = None  # (time, state, covariance, method)

    def annotate(self, packet):
        name, t = packet["id"], packet["sim_time"]
        if self.truth and t < self.truth[-1][0] - RESTART:
            self.reset()
        if name in self.observers:
            # Without this, packets pile up while there is no target (menu)
            self.waiting = [p for p in self.waiting if abs(p["sim_time"] - t) <= MAX_WAIT]
            self.waiting.append(packet)
            if name in self.measurements:
                packet["measurement"] = self.measurements[name]
        elif name == self.target:
            self.truth = [*self.truth[-1:], (t, np.array(packet["position"], float))]
            self._measure()
            self._estimate(packet)

    def _measure(self):
        """Measures for the allies whose time the target's positions cover."""
        times, positions = zip(*self.truth)
        later = []
        for p in sorted(self.waiting, key=lambda p: p["sim_time"]):
            t = p["sim_time"]
            if t > times[-1] + SAME_TIME:
                later.append(p)
                continue
            if t < times[0] - SAME_TIME:
                continue
            target = np.array([np.interp(t, times, [pos[i] for pos in positions]) for i in range(3)])
            found = self.observers[p["id"]].measure(t, np.array(p["position"], float), np.radians(p["heading"]),
                                                    np.radians(p["pitch"]), target)
            for m in found:
                self.fusion.add(m)
            if found:
                if any("range" in m for m in found):
                    self.range_times[p["id"]] = t
                self.measurements[p["id"]] = describe(found, self._recent_range(p["id"], t))
            else:
                self.measurements.pop(p["id"], None)
        self.waiting = later

    def _recent_range(self, name, t):
        """The last range of an ally, or None when the next one is overdue (out of range)."""
        then = self.range_times.get(name)
        if then is None or t - then > RANGE_PERIODS / self.config["lrf"]["rate_hz"]:
            return None
        return self.measurements.get(name, {}).get("range")

    def _estimate(self, packet):
        t, position = self.truth[-1]
        best = self.fusion.best(t)
        if best is None:
            return
        method, x, covariance = best
        self.estimate = (t, x, covariance, method)
        packet["estimate"] = {"position": x[:3].round(2).tolist(), "velocity": x[3:].round(2).tolist(),
                              "sigma": round(float(np.sqrt(np.trace(covariance[:3, :3]))), 2), "method": method,
                              "error": round(float(np.linalg.norm(x[:3] - position)), 2)}

    def own_position(self, name, true_position):
        """Where an ally believes it is: the true position with its latest GPS error.

        None for an unknown aircraft or before its first measurement. Between
        two GPS samples the error is held, it changes slowly anyway.
        """
        observer = self.observers.get(name)
        if observer is None or observer.own_error is None:
            return None
        return np.asarray(true_position, float) + observer.own_error

    def predicted(self, t, max_age=NO_NEWS):
        """The Prediction of the target at time t, or None. After NO_NEWS seconds it is no longer fresh."""
        if self.estimate is None:
            return None
        then, x, covariance, _ = self.estimate
        age = t - then
        if not -RESTART <= age <= max_age:
            return None
        return Prediction(x[:3] + x[3:] * age, x[3:], float(np.sqrt(np.trace(covariance[:3, :3]))), age <= NO_NEWS)


def describe(found, last_range=None):
    """The measurements of one aircraft for its packet. last_range fills the time between two ranges."""
    result = {}
    if last_range is not None:
        result["range"] = last_range
    for m in found:
        if "range" in m:
            result["range"] = round(float(m["range"]), 1)
        else:
            result["azimuth"] = round(float(np.degrees(m["azimuth"]) % 360), 3)
            result["elevation"] = round(float(np.degrees(m["elevation"])), 3)
    return result
