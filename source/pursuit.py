"""Where each MIUS flies to follow the target. No simulator needed."""
from math import atan2, degrees, sqrt

# Aim point of each MIUS, (east, north) from the target, m
OFFSETS = {"ally_1": (500, 0), "ally_2": (0, 0), "ally_3": (-500, 0)}
CLOSE = 2000  # m, slower inside this distance
# Above this uncertainty the estimate is not steered by
MAX_SIGMA = 500  # m

follow_estimate = False  # set by the "follow" argument of main.py


def command(name, own, target):
    """(heading in degrees, speed) for the autopilot; positions are (east, up, north).

    None for an aircraft without a place in the formation.
    """
    if name not in OFFSETS:
        return None
    east, north = OFFSETS[name]
    heading = degrees(atan2(target[0] + east - own[0], target[2] + north - own[2])) % 360
    distance = sqrt(sum((a - b) ** 2 for a, b in zip(target, own)))
    return heading, 250 if distance < CLOSE else 500


def own_position(name, truth, tracker):
    """(position, "measured" or "truth") of the MIUS itself.

    With follow_estimate the aircraft also uses its own GPS position, as a real
    one would; the estimate of the target is built from those positions, so
    the two stay consistent. Before the first GPS sample the truth is used.
    """
    if follow_estimate and tracker is not None:
        found = tracker.own_position(name, truth)
        if found is not None:
            return tuple(float(v) for v in found), "measured"
    return truth, "truth"


def target_position(truth, tracker, t):
    """(position, "estimate" or "truth") to steer by.

    Until there is a usable estimate the true position is used, as if another
    radar pointed the aircraft at the target.
    """
    if follow_estimate and tracker is not None:
        found = tracker.predicted(t)
        if found is not None and found[1] <= MAX_SIGMA:
            return tuple(float(v) for v in found[0]), "estimate"
    return truth, "truth"
