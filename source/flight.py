"""Flies a scenario (see scenario.py) inside the simulator.

The network client reacts in real time, so its commands land on a different
simulation step in every run. Here each step is tied to simulation time instead.
"""
from math import radians
from random import Random

import evader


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


def disperse(start, run):
    """The same start with other places and speeds of the MIUS, for Monte Carlo run number run."""
    chance = Random(f"{run} start")
    return {**start, "allies": [
        {**state, "position": [state["position"][0] + chance.gauss(0, 200), state["position"][1] + chance.gauss(0, 50),
                               state["position"][2] + chance.gauss(0, 200)],
         "speed_kmh": state["speed_kmh"] + chance.gauss(0, 20)} for state in start["allies"]]}


def stop_gear_animations(aircrafts):
    """To be done for all aircraft before any of them is reset.

    The engine can give two aircraft the same animation number at the start of a mission.
    Stopping that of a MIUS then also stopped the TF-X's, which flew with its gear out.
    """
    for aircraft in aircrafts:
        gear = aircraft.get_device("Gear")
        if gear is not None and gear.gear_anim_play is not None:
            gear.scene.StopAnim(gear.gear_anim_play)
            gear.gear_anim_play = None


def prepare(main, scenario):
    """Start positions. Called once, after the mission created the aircraft."""
    import flight_link  # needs harfang

    start = scenario["start"]
    if start == "carrier":
        return
    if len(start["allies"]) != len(main.players_allies):
        raise ValueError(f"The scenario has {len(start['allies'])} allies, the mission {len(main.players_allies)}")
    if flight_link.run:
        start = disperse(start, flight_link.run)
    stop_gear_animations([*main.players_ennemies, *main.players_allies])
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
    route = scenario["route"]
    if "maneuver" in scenario:
        def position(aircraft):
            p = aircraft.parent_node.GetTransform().GetPos()
            return p.x, p.y, p.z

        def positions():
            return position(target), [position(a) for a in main.players_allies]

        route = evader.steps(route[0], scenario["maneuver"], positions)
    yield from fly_route(target, route, main.timestep)
