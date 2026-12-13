"""Flies a scenario (see scenario.py) inside the simulator.

The network client reacts in real time, so its commands land on a different
simulation step in every run. Here each step is tied to simulation time instead.
"""
from math import radians


def wait(seconds, timestep):
    for _ in range(round(seconds / timestep)):
        yield


def place_in_air(aircraft, state):
    import harfang as hg  # only needed here, the rest is testable without it

    aircraft.reset_matrix(hg.Vec3(*state["position"]), hg.Vec3(0, radians(state["heading"]), 0))
    gear = aircraft.get_device("Gear")
    if gear is not None:
        gear.record_start_state(False)
        gear.reset()
    aircraft.set_linear_speed(state["speed_kmh"] / 3.6)
    aircraft.flag_landed = False
    aircraft.record_start_state()


def prepare(main, scenario):
    """Start positions. Called once, after the mission created the aircraft."""
    start = scenario["start"]
    if start == "carrier":
        return
    if len(start["allies"]) != len(main.players_allies):
        raise ValueError(f"The scenario has {len(start['allies'])} allies, the mission {len(main.players_allies)}")
    place_in_air(main.players_ennemies[0], start["target"])
    for aircraft, state in zip(main.players_allies, start["allies"]):
        place_in_air(aircraft, state)


def take_off(target):
    """Same take-off as network_client_example/client_sample.py."""
    target.reset()
    target.set_thrust_level(1)
    while target.get_thrust_level() < 1:
        yield
    target.activate_post_combustion()
    target.set_pitch_level(-0.5)
    while target.get_pitch_attitude() < 15:
        yield
    target.stabilize(True, True, True)
    target.get_device("Gear").deactivate()
    while target.get_linear_speed() < 500 / 3.6:
        yield
    target.deactivate_post_combustion()
    while target.get_altitude() < 500:
        yield


def fly_route(target, route, timestep):
    autopilot = target.get_device("AutopilotControlDevice")
    setters = {"heading": autopilot.set_autopilot_heading,
               "altitude": autopilot.set_autopilot_altitude,
               "speed_kmh": lambda value: autopilot.set_autopilot_speed(value / 3.6)}
    now = 0
    for step in route:
        yield from wait(step["time"] - now, timestep)
        now = step["time"]
        for name, setter in setters.items():
            if name in step:
                setter(step[name])
        if not autopilot.is_activated():
            autopilot.activate()


def fly(main, scenario):
    """Generator, advanced once per simulation step before the physics update."""
    target = main.players_ennemies[0]
    on_carrier = scenario["start"] == "carrier"
    if on_carrier:
        yield from wait(2, main.timestep)
    for aircraft in main.players_allies:
        aircraft.get_device("IAControlDevice").activate()
    if on_carrier:
        yield from take_off(target)
    yield from fly_route(target, scenario["route"], main.timestep)
