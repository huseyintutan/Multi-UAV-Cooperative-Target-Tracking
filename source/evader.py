"""Simulation-only target profiles. Commands use degrees, metres and km/h."""
from math import atan2, degrees, dist
from random import Random


def steps(base, profile, positions):
    """Read positions at each decision, after the previous command has flown."""
    rng = Random(profile["seed"])
    yield base
    time = 0
    side = rng.choice((-1, 1))
    while True:
        time += rng.randint(10, 18)
        # Suspend here so fly_route waits before sampling the scene.
        yield {"time": time}
        heading = base["heading"] + side * rng.uniform(30, 65)
        altitude = base["altitude"] + rng.uniform(-350, 350)
        speed = base["speed_kmh"] + rng.uniform(-90, 90)
        if profile["mode"] == "reactive":
            target, allies = positions()
            nearest = min(allies, key=lambda p: dist(target, p), default=None)
            if nearest is not None and dist(target, nearest) < 5000:
                east, north = target[0] - nearest[0], target[2] - nearest[2]
                heading = degrees(atan2(east, north)) + side * 90
                altitude = min(altitude, target[1] - 250)
                speed = base["speed_kmh"] + 100
        yield {"time": time, "heading": heading % 360,
               "altitude": max(200, min(8000, altitude)),
               "speed_kmh": max(300, min(2000, speed))}
        side *= -1
