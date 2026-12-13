import copy

import pytest

import flight
import scenario


@pytest.mark.parametrize("name", scenario.names())
def test_included_scenarios_are_valid(name):
    scenario.load(name)


def test_unknown_name():
    with pytest.raises(ValueError, match="Available"):
        scenario.load("missing")


@pytest.mark.parametrize("change, message", [
    (lambda s: s["route"].clear(), "at least one"),
    (lambda s: s["route"][1].update(time=-5), "increase"),
    (lambda s: s["route"][1].update(hedaing=5), "unknown"),
    (lambda s: s["route"][1].update(heading="north"), "number"),
    (lambda s: s["start"]["target"].update(position=[0, 50, 0]), "altitude"),
    (lambda s: s["start"].pop("allies"), "start must"),
])
def test_mistakes_are_reported(change, message):
    data = copy.deepcopy(scenario.load("air_turns"))
    change(data)
    with pytest.raises(ValueError, match=message):
        scenario.check(data)


def test_route_steps_run_at_their_time():
    calls, step = [], 0

    class Autopilot:
        active = False

        def set_autopilot_heading(self, value):
            calls.append((step, "heading", value))

        def set_autopilot_altitude(self, value):
            calls.append((step, "altitude", value))

        def set_autopilot_speed(self, value):
            calls.append((step, "speed", value))

        def is_activated(self):
            return self.active

        def activate(self):
            self.active = True

    class Target:
        autopilot = Autopilot()

        def get_device(self, name):
            return self.autopilot

    route = [{"time": 0, "heading": 0, "altitude": 1000, "speed_kmh": 720}, {"time": 2, "heading": 90}]
    for _ in flight.fly_route(Target(), route, 0.5):
        step += 1
    assert calls == [(0, "heading", 0), (0, "altitude", 1000), (0, "speed", 200), (4, "heading", 90)]
    assert Target.autopilot.active
