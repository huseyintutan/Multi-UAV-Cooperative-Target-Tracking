"""Where each MIUS flies to follow the target. No simulator needed.

Every MIUS has a place in a formation that turns with the target: behind it,
the two outer ones far to the sides, so that the three lines of sight cross at
large angles (that is what makes the estimate good) and the target stays in
front of the sensors. The guidance works with velocities: that of the place
itself plus a part that closes the gap. When the sum is more than the aircraft
can fly, it takes the collision course to its place at full speed.

Positions and velocities are (east, up, north) in metres and m/s.
"""
from math import atan2, cos, degrees, exp, hypot, pi, radians, sin, sqrt

# Place of each MIUS from the target, (ahead, right, up) of its course, m
SLOTS = {"ally_1": (-2600, 1400, 950), "ally_2": (-2900, 0, 800), "ally_3": (-2600, -1400, 650)}
GAP_GAIN = 0.12  # 1/s, closing speed per metre of gap
BRAKING = 3.0  # m/s2, the closing speed can still be stopped with this
MAX_FALL_BACK = 60.0  # m/s, how much slower than the target one that is too far ahead flies
TURN_LAG = 2.0  # s, smoothing of the target's turn rate
MAX_TURN = 0.2  # rad/s
MAX_SLOT_SPEED = 60.0  # m/s, of a place around the turning target
SEPARATION = 500.0  # m, desired minimum, not a guarantee
BUFFER = SEPARATION + 450.0  # allow time for the autopilot to respond
SEPARATION_GAIN = 0.3  # 1/s
HEIGHT_GAIN = 0.5  # 1/s, turns the vertical part of it into a height
MAX_LOOK = radians(50)  # the sensors see 60 degrees to each side of the nose
SEARCH_LOOK = radians(20)  # while the target is lost
BEHIND = radians(135)  # further than this from its course, the target will pass by itself: wait for it
WAIT_DISTANCE = 2500.0  # m, up to which an aircraft waits
LOOK_DISTANCE = 300.0  # m, nearer than this the direction to the target changes too fast to hold
MIN_SPEED = 110.0  # m/s
MAX_SPEED = 500.0  # m/s, for the sandbox's physics
# Above this uncertainty the estimate is not steered by
MAX_SIGMA = 500  # m
MEMORY = 20.0  # s a lost target is followed along its last estimate

follow_estimate = False  # set by the "follow" argument of main.py


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


def clip(value, low, high):
    return min(max(value, low), high)


class Guidance:
    """The guidance of one MIUS."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.time = None
        self.course = None
        self.turn = 0.0  # rad/s, of the target, to the right

    def _watch(self, t, velocity):
        """Course and smoothed turn rate of the target."""
        if self.time is not None and not 0 <= t - self.time < 2:
            self.reset()
        speed = hypot(velocity[0], velocity[2])
        course = atan2(velocity[0], velocity[2]) if speed > 20 or self.course is None else self.course
        if self.time is not None and t > self.time:
            dt = t - self.time
            rate = clip(wrap(course - self.course) / dt, -2 * MAX_TURN, 2 * MAX_TURN)
            self.turn += (rate - self.turn) * (1 - exp(-dt / TURN_LAG))
        self.time, self.course = t, course
        return course, clip(self.turn, -MAX_TURN, MAX_TURN)

    def command(self, name, t, own, target, velocity, others=(), max_speed=MAX_SPEED, lost=False):
        """(heading in degrees, speed, altitude) for the autopilot.

        others are the positions of the other MIUS. lost means that the
        target is only extrapolated, the nose then points closer to it. None
        for an aircraft without a place in the formation.
        """
        if name not in SLOTS:
            return None
        course, turn = self._watch(t, velocity)
        ahead, right, up = SLOTS[name]
        s, c = sin(course), cos(course)
        offset = ahead * s + right * c, ahead * c - right * s  # east, north
        # The place moves with the target and around it
        around = turn * offset[1], -turn * offset[0]
        part = min(1.0, MAX_SLOT_SPEED / max(hypot(*around), 1e-6))
        place = velocity[0] + part * around[0], velocity[2] + part * around[1]

        gap = target[0] + offset[0] - own[0], target[2] + offset[1] - own[2]
        distance = hypot(*gap)
        if distance > 1:
            towards = gap[0] / distance, gap[1] / distance
            closing = min(GAP_GAIN * distance, sqrt(2 * BRAKING * distance))
            backwards = -(towards[0] * s + towards[1] * c)
            if backwards > 0:  # too far ahead: slow down, do not turn round
                closing = min(closing, MAX_FALL_BACK / max(backwards, 0.2))
            wanted = reachable(place, towards, closing, max_speed)
        else:
            wanted = place
        away = keep_apart(own, [target, *others])
        wanted = wanted[0] + away[0], wanted[1] + away[2]

        heading = self._keep_in_view(atan2(*wanted), own, target, course, SEARCH_LOOK if lost else MAX_LOOK)
        altitude = target[1] + up + away[1] / HEIGHT_GAIN
        return degrees(heading) % 360, clip(hypot(*wanted), MIN_SPEED, max_speed), altitude

    @staticmethod
    def _keep_in_view(heading, own, target, course, most):
        """Limits the angle between the nose and the target, unless the target comes from behind."""
        east, north = target[0] - own[0], target[2] - own[2]
        distance, bearing = hypot(east, north), atan2(east, north)
        if distance < LOOK_DISTANCE or (distance < WAIT_DISTANCE and abs(wrap(bearing - course)) > BEHIND):
            return heading
        return bearing + clip(wrap(heading - bearing), -most, most)


def reachable(place, towards, closing, max_speed):
    """Velocity place + closing * towards, or the fastest closing one that can be flown.

    The second case is the collision course: the place is then seen in a
    constant direction until it is reached.
    """
    wanted = place[0] + closing * towards[0], place[1] + closing * towards[1]
    if hypot(*wanted) <= max_speed:
        return wanted
    along = place[0] * towards[0] + place[1] * towards[1]
    root = along * along - (place[0] ** 2 + place[1] ** 2) + max_speed ** 2
    if root >= 0 and sqrt(root) - along > 0:
        closing = min(closing, sqrt(root) - along)
        return place[0] + closing * towards[0], place[1] + closing * towards[1]
    scale = max_speed / hypot(*wanted)  # the place is faster than the aircraft
    return wanted[0] * scale, wanted[1] * scale


def keep_apart(own, others):
    """Velocity (east, up, north) away from aircraft that are too close."""
    push_by = [0.0, 0.0, 0.0]
    for other in others:
        apart = [a - b for a, b in zip(own, other)]
        distance = sqrt(sum(v * v for v in apart))
        flat = hypot(apart[0], apart[2])
        if distance < BUFFER and distance > 0:
            push = SEPARATION_GAIN * (BUFFER - distance)
            if flat > 1:
                push_by[0] += push * apart[0] / flat
                push_by[2] += push * apart[2] / flat
            # Avoid reversing the climb command for tiny GPS fluctuations.
            push_by[1] += min(push, 120.0) * clip(apart[1] / 30, -1, 1)
    return tuple(push_by)


class DataLink:
    """The MIUS tell each other where they are, as they believe it themselves."""

    def __init__(self):
        self.places = {}

    def send(self, name, t, position):
        self.places[name] = (t, position)

    def others(self, name, t):
        return [position for other, (then, position) in self.places.items() if other != name and abs(t - then) < 1]


data_link = DataLink()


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


def target_state(position, velocity, tracker, t):
    """(position, velocity, source) to steer by. position and velocity are the true ones.

    source is "estimate"; "memory" when the target is lost and its last
    estimate is extended for MEMORY seconds; or "truth". The truth is used
    until there is an estimate and when the memory is too old, as if another
    radar pointed the aircraft at the target.
    """
    if follow_estimate and tracker is not None:
        found = tracker.predicted(t, MEMORY)
        if found is not None and found.sigma <= MAX_SIGMA:
            return (tuple(float(v) for v in found.position), tuple(float(v) for v in found.velocity),
                    "estimate" if found.fresh else "memory")
    return position, velocity, "truth"
