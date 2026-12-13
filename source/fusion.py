"""Tracks the target with every MIUS and fuses the results.

local:   one filter per aircraft, only its own measurements
fused:   the local filters combined with Covariance Intersection
central: one filter that gets the measurements of all aircraft

A filter starts from its own first rangefinder measurement, or from the point
where the lines of sight of two or more aircraft cross. A filter without any
measurement for LOST_AFTER seconds is dropped and starts again in the same way:
its uncertainty has grown to kilometres, and an EKF diverges when it is updated
from there. A filter that diverged (TargetTracker.healthy) is dropped as well.
"""
import numpy as np

from ekf_module import TargetTracker, position_from_range, triangulate

STEPS = 20  # resolution of the weight search
BEARING_MEMORY = 0.05  # s, bearings this close in time are crossed
LOST_AFTER = 10.0  # s without a measurement until a filter is dropped
RANGE_MEMORY = 3.0  # s, how long a range measurement counts as current


def covariance_intersection(estimates):
    """[(state, covariance), ...] -> (state, covariance).

    Safe when the correlation between the estimates is unknown. The weights are
    searched for the smallest position uncertainty.
    """
    if len(estimates) == 1:
        return estimates[0]
    information = np.array([np.linalg.inv(p) for _, p in estimates])
    vectors = np.array([i @ x for i, (x, _) in zip(information, estimates)])
    weights = simplex(len(estimates))
    covariances = np.linalg.inv(np.einsum("wn,nij->wij", weights, information))
    best = np.argmin(np.trace(covariances[:, :3, :3], axis1=1, axis2=2))
    covariance = covariances[best]
    return covariance @ (weights[best] @ vectors), covariance


def simplex(n, steps=STEPS):
    """All weight vectors of length n in steps of 1/steps that add up to 1."""
    def split(total, parts):
        if parts == 1:
            yield [total]
            return
        for first in range(total + 1):
            for rest in split(total - first, parts - 1):
                yield [first, *rest]
    return np.array(list(split(steps, n))) / steps


class Fusion:
    """The filters of all aircraft and the central one, fed one measurement at a time."""

    def __init__(self, ids, **options):
        """options go to TargetTracker."""
        self.ids = sorted(ids)
        self.options = options
        self.local, self.central = {}, None
        self.latest_angle, self.latest_range = {}, {}

    def _drop_lost(self, t):
        usable = lambda tracker: t - tracker.last_measurement <= LOST_AFTER and tracker.healthy
        self.local = {name: tracker for name, tracker in self.local.items() if usable(tracker)}
        if self.central is not None and not usable(self.central):
            self.central = None

    def add(self, m):
        name = m["id"]
        self._drop_lost(m["t"])
        (self.latest_range if "range" in m else self.latest_angle)[name] = m
        if self.central is not None:
            self.central.update(m)
        if name in self.local:
            self.local[name].update(m)

        # Start the filters that do not exist yet
        angle, distance = self.latest_angle.get(name), self.latest_range.get(name)
        found = None
        if angle and distance and abs(angle["t"] - distance["t"]) <= BEARING_MEMORY:
            found = position_from_range(angle, distance)
            if name not in self.local:
                self.local[name] = TargetTracker(m["t"], *found, **self.options)
        if self.central is None or len(self.local) < len(self.ids):
            recent = {k: b for k, b in self.latest_angle.items() if m["t"] - b["t"] <= BEARING_MEMORY}
            crossed = triangulate(list(recent.values())) if len(recent) > 1 else None
            if crossed:
                for other in recent:
                    if other not in self.local:
                        self.local[other] = TargetTracker(m["t"], *crossed, **self.options)
            if self.central is None and (crossed or found):
                self.central = TargetTracker(m["t"], *(crossed or found), **self.options)

    def local_estimates(self, t):
        self._drop_lost(t)
        result = {}
        for name, tracker in self.local.items():
            tracker.predict(t)
            result[name] = tracker.state
        return result

    def fused(self, t):
        """The local filters combined, None when there is none yet."""
        estimates = list(self.local_estimates(t).values())
        return covariance_intersection(estimates) if estimates else None

    def central_estimate(self, t):
        self._drop_lost(t)
        if self.central is None:
            return None
        self.central.predict(t)
        return self.central.state

    def best(self, t):
        """(method, state, covariance), or None.

        CI while every aircraft that sees the target also measured its range
        recently, otherwise the central filter: with angles only the single
        filters can not hold the distance, and fusing them does not repair that.
        """
        self._drop_lost(t)
        recent = lambda found, name: name in found and t - found[name]["t"] <= RANGE_MEMORY
        seeing = [name for name in self.ids if recent(self.latest_angle, name)]
        if seeing and all(name in self.local and recent(self.latest_range, name) for name in seeing):
            return ("fused", *self.fused(t))
        central = self.central_estimate(t)
        return None if central is None else ("central", *central)


def run(measurements, times, ids=None, **options):
    """Estimates at the given times.

    Returns {"local": {id: {t: (x, P)}}, "fused": {t: ...}, "central": {t: ...}}.
    A time is missing while there is no estimate yet.
    """
    ids = ids or sorted({m["id"] for m in measurements})
    fusion = Fusion(ids, **options)
    result = {"local": {name: {} for name in ids}, "fused": {}, "central": {}}
    index = 0
    for t in times:
        while index < len(measurements) and measurements[index]["t"] <= t:
            fusion.add(measurements[index])
            index += 1
        estimates = fusion.local_estimates(t)
        for name, estimate in estimates.items():
            result["local"][name][t] = estimate
        if estimates:
            result["fused"][t] = covariance_intersection(list(estimates.values()))
        central = fusion.central_estimate(t)
        if central is not None:
            result["central"][t] = central
    return result
