"""Flies the aircraft of the simulator with the six degree of freedom model.

Switched on by the "sixdof" argument of main.py. Machines.py asks flies() at
every step: on the deck, close to the ground and after a hit the sandbox's own
physics (Physics.py) goes on. Harfang axes are x east, y up, z north; the model
uses north, east, down.

run > 0 is one flight of a Monte Carlo series: weights, engine, drag and
weather then differ a little from the nominal aircraft, the same way every time
this run is flown.
"""
import copy
from math import atan2, degrees, dist, hypot, radians
from random import Random

import harfang as hg

import environment
import flight_control
import six_dof
import telemetry

enabled = False
weather = "calm"
wind_from = 270.0  # degrees
run = 0

START_HEIGHT, START_SPEED = 40.0, 90.0  # m above the ground, m/s: the model takes over after take-off
STOP_HEIGHT = 5.0  # m
JUMP = 2.0  # m, a larger difference means the simulator has moved the aircraft

_data = None


def disperse(data, number, name):
    """The aircraft of Monte Carlo run number. Run 0 is the nominal one."""
    if number == 0:
        return data
    data = copy.deepcopy(data)
    chance = Random(f"{number} {name}")
    data["empty_mass_kg"] *= chance.gauss(1, 0.02)
    data["fuel_kg"] = min(data["fuel_kg"] * chance.gauss(1, 0.15), data["fuel_capacity_kg"])
    thrust, drag = chance.gauss(1, 0.03), chance.gauss(1, 0.05)
    data["thrust_dry_n"] *= thrust
    data["thrust_reheat_n"] *= thrust
    data["drag"]["cd0"] = [value * drag for value in data["drag"]["cd0"]]
    return data


def weather_of_run(number):
    """(direction the wind comes from, factor of its strength)"""
    if number == 0:
        return wind_from, 1.0
    chance = Random(f"{number} weather")
    return chance.uniform(0, 360), max(0.0, chance.gauss(1, 0.3))


def to_ned(v):
    return v.z, v.x, -v.y


def to_harfang(v):
    return hg.Vec3(v[1], -v[2], v[0])


class Link:
    """The model of one aircraft."""

    def __init__(self, aircraft, data):
        position = aircraft.get_position()
        latitude = telemetry.to_geodetic(position.x, position.y, position.z)[0]
        self.vehicle = six_dof.Vehicle(disperse(data, run, aircraft.name), latitude)
        direction, factor = weather_of_run(run)
        self.wind = environment.Wind(weather, direction, f"{run} {aircraft.name}", factor)
        self.position = None  # where the model has put the aircraft

    def start(self, aircraft):
        matrix = aircraft.get_parent_node().GetTransform().GetWorld()
        position, velocity = to_ned(hg.GetT(matrix)), to_ned(aircraft.v_move)
        height = -position[2] - aircraft.terrain_altitude
        speed = hypot(velocity[0], velocity[1])
        self.vehicle.wind = self.wind.step(0.0, height, speed, atan2(velocity[1], velocity[0]))
        self.vehicle.trim(position, velocity)
        self.position = position

    def step(self, aircraft, dt):
        vehicle = self.vehicle
        if self.position is None or dist(self.position, to_ned(aircraft.get_position())) > JUMP:
            self.start(aircraft)
        gear = aircraft.get_device("Gear")
        vehicle.gear = gear.gear_level if gear is not None else 0.0
        vehicle.flaps = aircraft.flaps_level
        pilot = aircraft.get_device("AutopilotControlDevice")
        automatic = pilot is not None and pilot.is_activated()
        throttle = automatic and pilot.autopilot_speed >= 0
        count = max(1, round(dt / six_dof.SUBSTEP))
        for _ in range(count):
            state = vehicle.state
            air_speed = vehicle.air(state)[0]
            vehicle.wind = self.wind.step(dt / count, -state[2] - aircraft.terrain_altitude, air_speed,
                                          atan2(state[4], state[3]))
            if automatic:
                flight_control.autopilot(vehicle, radians(pilot.autopilot_heading), pilot.autopilot_altitude,
                                         pilot.autopilot_speed if throttle else None)
            else:
                # The sandbox counts pitch down and roll to the left as positive
                wanted = aircraft.angular_levels_dest
                flight_control.stick(vehicle, -wanted.z, -wanted.x, wanted.y)
            if not throttle:
                dry, reheat = vehicle.thrust_limits(-state[2], vehicle.air(state)[4])
                vehicle.thrust_command = reheat if aircraft.post_combustion else dry * aircraft.thrust_level
                vehicle.brake = aircraft.brake_level
            vehicle.step(dt / count)
        self.position = vehicle.state[:3]
        self.show(aircraft, throttle)
        return self.result()

    def show(self, aircraft, throttle):
        """Moves the control surfaces and the engine flame of the 3D model."""
        limit = radians(self.vehicle.data["surface_limit_deg"])
        aileron, elevator, rudder = (value / limit for value in self.vehicle.surfaces)
        # The deflections in fast flight are too small to see, so they are shown three times as large
        shown = [six_dof.clip(3 * value, -1, 1) for value in (elevator, rudder, -aileron)]
        aircraft.angular_levels = hg.Vec3(*shown)
        if throttle:
            dry, _ = self.vehicle.thrust_limits(-self.vehicle.state[2], self.vehicle.air(self.vehicle.state)[4])
            level = min(self.vehicle.thrust / max(dry, 1.0), 1.0)
            aircraft.reset_thrust_level(level)
            if self.vehicle.thrust > 1.02 * dry:
                aircraft.activate_post_combustion()
            else:
                aircraft.deactivate_post_combustion()

    def result(self):
        """The same as Physics.update_physics returns."""
        state = self.vehicle.state
        m = six_dof.to_matrix(state[6:10])
        forward, right, down = (tuple(row[i] for row in m) for i in range(3))
        axes = hg.Mat3(to_harfang(right), to_harfang([-v for v in down]), to_harfang(forward))
        roll, pitch, yaw = six_dof.to_euler(state[6:10])
        return hg.TransformationMat4(to_harfang(state[:3]), axes), {
            "v_move": to_harfang(state[3:6]), "pitch_attitude": degrees(pitch), "heading": degrees(yaw) % 360,
            "roll_attitude": -degrees(roll)}

    def instruments(self):
        """For the telemetry and the displays."""
        _, alpha, beta, _, mach = self.vehicle.air(self.vehicle.state)
        north, east, _ = self.vehicle.wind
        return {"mach": round(mach, 3), "alpha": round(degrees(alpha), 2), "beta": round(degrees(beta), 2),
                "load_factor": round(self.vehicle.load_factor, 2), "fuel_kg": round(self.vehicle.fuel, 1),
                "thrust_kn": round(self.vehicle.thrust / 1000, 1), "wind": [round(east, 2), round(north, 2)]}


def flies(aircraft):
    """True when the model moves this aircraft in this step."""
    global _data
    if not enabled:
        return False
    if _data is None:
        _data = six_dof.load_data()
    if aircraft.model_name not in _data:
        return False
    height = aircraft.get_altitude() - aircraft.terrain_altitude
    link = aircraft.flight_link
    active = link is not None and link.position is not None
    flying = not aircraft.wreck and not aircraft.flag_crashed and height > (STOP_HEIGHT if active else START_HEIGHT) \
        and (active or aircraft.get_linear_speed() > START_SPEED)
    if not flying:
        if active:
            link.position = None
        return False
    if link is None:
        aircraft.flight_link = Link(aircraft, _data[aircraft.model_name])
    return True


def step(aircraft, dt):
    return aircraft.flight_link.step(aircraft, dt)


def instruments(aircraft):
    """The flight data of an aircraft, None while the sandbox's physics moves it."""
    link = getattr(aircraft, "flight_link", None)
    return link.instruments() if link is not None and link.position is not None else None


def max_speed(aircraft):
    """Fastest speed the autopilot can hold, m/s, or None for the sandbox's physics."""
    link = getattr(aircraft, "flight_link", None)
    if link is None or link.position is None:
        return None
    sound = environment.atmosphere(aircraft.get_altitude())[1]
    return sound * (link.vehicle.data["max_mach"] - flight_control.MACH_MARGIN)
