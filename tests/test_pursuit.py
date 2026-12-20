"""The guidance flies simple point aircraft behind a target."""
from math import cos, degrees, dist, hypot, pi, radians, sin

import pytest

import pursuit

DT = 0.1
MAX_TURN = radians(12)  # rad/s, of the point aircraft
PUSH = 6.0  # m/s2


def chase(route, starts, seconds, max_speed=310.0):
    """Returns per step: (target, course, {name: (position, heading)}). route(t) gives the target's course."""
    guidance = {name: pursuit.Guidance() for name in starts}
    target, speed = [0.0, 2000.0, 0.0], 220.0
    flying = {name: [list(position), 0.0, 220.0] for name, position in starts.items()}
    result = []
    for i in range(round(seconds / DT)):
        course = route(i * DT)
        velocity = speed * sin(course), 0.0, speed * cos(course)
        places = {name: tuple(a[0]) for name, a in flying.items()}
        for name, a in flying.items():
            others = [p for other, p in places.items() if other != name]
            heading, wanted, altitude = guidance[name].command(name, i * DT, places[name], target, velocity, others,
                                                               max_speed)
            a[1] += pursuit.clip(pursuit.wrap(radians(heading) - a[1]), -MAX_TURN * DT, MAX_TURN * DT)
            a[2] += pursuit.clip(wanted - a[2], -PUSH * DT, PUSH * DT)
            a[0][0] += a[2] * sin(a[1]) * DT
            a[0][1] += pursuit.clip(altitude - a[0][1], -20 * DT, 20 * DT)
            a[0][2] += a[2] * cos(a[1]) * DT
        target = [p + v * DT for p, v in zip(target, velocity)]
        result.append((tuple(target), course, {name: (tuple(a[0]), a[1]) for name, a in flying.items()}))
    return result


STARTS = {"ally_1": (1500, 2000, -5000), "ally_2": (0, 2000, -6000), "ally_3": (-1500, 2000, -5000)}


def slot_error(step, name):
    target, course, flying = step
    ahead, right, up = pursuit.SLOTS[name]
    place = (target[0] + ahead * sin(course) + right * cos(course), target[1] + up,
             target[2] + ahead * cos(course) - right * sin(course))
    return dist(place, flying[name][0])


def off_nose(target, position, heading):
    from math import atan2
    return abs(degrees(pursuit.wrap(atan2(target[0] - position[0], target[2] - position[2]) - heading)))


def test_reaches_its_place_and_stays():
    end = chase(lambda t: 0.5, STARTS, 120)[-100:]
    assert max(slot_error(step, name) for step in end for name in STARTS) < 15


def test_formation_turns_with_the_target():
    steps = chase(lambda t: 0.0 if t < 80 else min((t - 80) * 0.1, pi / 2), STARTS, 180)
    assert max(slot_error(steps[-1], name) for name in STARTS) < 25


def test_sees_the_target_through_a_weave():
    steps = chase(lambda t: 0.8 * sin(t / 8), STARTS, 200)
    seen = [off_nose(target, *flying[name]) < 60 for target, _, flying in steps for name in STARTS]
    assert sum(seen) / len(seen) > 0.97


def test_aircraft_keep_apart():
    """Even when all three start at almost the same place."""
    starts = {"ally_1": (-100, 2000, -3000), "ally_2": (0, 2000, -3300), "ally_3": (100, 2000, -3000)}
    steps = chase(lambda t: 0.0, starts, 90)[150:]
    for target, _, flying in steps:
        places = [position for position, _ in flying.values()]
        assert min(dist(a, b) for i, a in enumerate(places) for b in places[:i]) > 250
        assert min(dist(target, p) for p in places) > 400


def test_flies_the_collision_course_when_it_is_too_far():
    """The target crosses to the east: the MIUS aims ahead of it, its place stays in the same direction."""
    # Keep the slot 1300 m west of the aircraft as the formation changes.
    own = (pursuit.SLOTS["ally_2"][0] + 1300, 2000.0, -8000.0)
    target = (0.0, 2000.0, 0.0)
    heading, speed, _ = pursuit.Guidance().command("ally_2", 0, own, target, (200.0, 0.0, 0.0), max_speed=250)
    assert speed == pytest.approx(250)
    heading = radians(heading)
    gap = (-1300.0, 8000.0)  # to the place behind the target
    closing = 200 - 250 * sin(heading), -250 * cos(heading)
    assert gap[0] * closing[1] - gap[1] * closing[0] == pytest.approx(0, abs=1)
    assert gap[0] * closing[0] + gap[1] * closing[1] < 0


def test_waits_when_it_is_ahead():
    heading, speed, _ = pursuit.Guidance().command("ally_2", 0, (0, 2000, 2000), (0, 2000, 0), (0, 0, 220))
    assert heading == pytest.approx(0, abs=1) and speed == pytest.approx(160)


def test_looks_at_a_target_beside_it():
    """Waiting beside the target would keep it out of sight."""
    heading, _, _ = pursuit.Guidance().command("ally_1", 0, (1500, 2000, 400), (0, 2000, 0), (0, 0, 220))
    assert off_nose((0, 2000, 0), (1500, 2000, 400), radians(heading)) < 51


def test_searches_with_the_nose_close_to_the_last_estimate():
    own, target = (0, 2000, -4000), (1500, 2000, 0)
    heading, _, _ = pursuit.Guidance().command("ally_3", 0, own, target, (-200, 0, 0), lost=True)
    assert off_nose(target, own, radians(heading)) < 21


def test_unknown_aircraft_has_no_place():
    assert pursuit.Guidance().command("ally_9", 0, (0, 0, 0), (0, 0, 1000), (0, 0, 200)) is None


def test_reachable_when_the_place_is_faster():
    velocity = pursuit.reachable((0.0, 400.0), (1.0, 0.0), 50.0, 300.0)
    assert hypot(*velocity) == pytest.approx(300) and velocity[1] > 0


def test_data_link_forgets_old_messages():
    link = pursuit.DataLink()
    link.send("ally_1", 10.0, (1, 2, 3))
    link.send("ally_2", 10.0, (4, 5, 6))
    assert link.others("ally_1", 10.1) == [(4, 5, 6)]
    assert link.others("ally_1", 20) == []


def test_buffer_starts_before_minimum_distance_and_handles_vertical_alignment():
    origin = (0, 0, 0)
    assert pursuit.keep_apart(origin, [(700, 0, 0)])[0] < 0
    assert pursuit.keep_apart(origin, [(0, -100, 0)])[1] > 0
    assert pursuit.keep_apart(origin, [(0, 0, 1100)]) == origin
