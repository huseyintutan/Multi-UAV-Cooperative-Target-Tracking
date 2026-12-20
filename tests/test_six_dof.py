"""Environment, equations of motion and control laws, without the simulator."""
from math import atan2, cos, degrees, hypot, pi, radians, sqrt

import pytest

import environment
import flight_control
import six_dof

DATA = six_dof.load_data()


@pytest.mark.parametrize("field,value", [
    ("empty_mass_kg", 8500), ("fuel_kg", 1801), ("stores_kg", 1501),
    ("inertia_kgm2", {"xx": 1, "yy": 1, "zz": 3, "xz": 0}),
    ("inertia_kgm2", {"xx": 1, "yy": 1, "zz": 1, "xz": 2}),
    ("lift", {"alpha_deg": [0, 0], "cl": [0.1, 0.2]}),
    ("drag", {"mach": [0, 1], "cd0": [-1, 0.1], "induced": 0.1}),
])
def test_rejects_inconsistent_aircraft_data(field, value):
    with pytest.raises(ValueError):
        six_dof.Vehicle({**DATA["Miuss"], field: value})


def flying(name, speed=222.0, height=1500.0):
    vehicle = six_dof.Vehicle(DATA[name], 0.0)
    vehicle.trim((0.0, 0.0, -height), (speed, 0.0, 0.0))
    return vehicle


def fly(vehicle, seconds, heading, height, speed, wind=None, watch=None):
    for _ in range(round(seconds / six_dof.SUBSTEP)):
        if wind is not None:
            vehicle.wind = wind.step(six_dof.SUBSTEP, -vehicle.state[2], 222, 0)
        flight_control.autopilot(vehicle, heading, height, speed)
        vehicle.step(six_dof.SUBSTEP)
        if watch is not None:
            watch(vehicle)


def course(vehicle):
    return atan2(vehicle.state[4], vehicle.state[3])


@pytest.mark.parametrize("height, density, sound", [
    (0, 1.2250, 340.29), (5000, 0.73643, 320.55), (11000, 0.36480, 295.15), (20000, 0.088910, 295.07)])
def test_standard_atmosphere(height, density, sound):
    """Values of the tables of the US Standard Atmosphere 1976."""
    found = environment.atmosphere(height)
    assert found[0] == pytest.approx(density, rel=1e-3) and found[1] == pytest.approx(sound, rel=1e-3)


def test_gravity():
    assert environment.gravity(0, 0) == pytest.approx(9.78033, abs=1e-5)
    assert environment.gravity(90, 0) == pytest.approx(9.83218, abs=1e-5)
    assert environment.gravity(45, 10000) == pytest.approx(9.80620 - 0.0308, abs=1e-3)


def test_turbulence_has_the_wanted_strength():
    wind = environment.Wind("moderate", from_deg=270, seed=3)
    samples = [wind.step(1 / 30, 2000, 222, 0) for _ in range(120000)]
    mean = [sum(s[i] for s in samples) / len(samples) for i in range(3)]
    sigma = [sqrt(sum((s[i] - mean[i]) ** 2 for s in samples) / len(samples)) for i in range(3)]
    assert mean[1] == pytest.approx(wind.steady(2000), abs=0.3)  # from the west, so it blows to the east
    assert sigma == pytest.approx([2.5, 2.5, 2.5], rel=0.12)


def test_free_fall_and_spin_keep_energy_and_momentum():
    """Without air only gravity acts, and the angular momentum stays constant in the world."""
    data = {**DATA["TFX"], "wing_area_m2": 0.0}
    vehicle = six_dof.Vehicle(data)
    vehicle.fuel = 0.0
    vehicle.set_state((0, 0, -3000), (100, 0, 0), (1, 0, 0, 0), (0.5, 0.2, -0.3))

    def momentum():
        xx, yy, zz, xz = vehicle.inertia()
        p, q, r = vehicle.state[10:13]
        return six_dof.to_world(six_dof.to_matrix(vehicle.state[6:10]), (xx * p - xz * r, yy * q, zz * r - xz * p))

    before = momentum()
    for _ in range(600):
        vehicle.step(six_dof.SUBSTEP)
    assert momentum() == pytest.approx(before, rel=1e-5)
    assert vehicle.state[5] == pytest.approx(5 * 9.771, rel=1e-3)
    assert vehicle.state[3] == pytest.approx(100)


def test_euler_angles_and_quaternion_agree():
    for angles in ((0.3, -0.4, 2.0), (-2.5, 1.2, -3.0)):
        q = six_dof.from_euler(*angles)
        assert six_dof.to_euler(q) == pytest.approx(angles)
        assert six_dof.to_euler(six_dof.from_matrix(six_dof.to_matrix(q))) == pytest.approx(angles)


@pytest.mark.parametrize("name", DATA)
def test_level_flight_stays_level(name):
    vehicle = flying(name)
    heights = []
    fly(vehicle, 20, 0, 1500, 222, watch=lambda v: heights.append(-v.state[2]))
    assert max(abs(h - 1500) for h in heights) < 3
    assert hypot(*vehicle.state[3:5]) == pytest.approx(222, abs=1)
    assert vehicle.load_factor == pytest.approx(1, abs=0.02)


@pytest.mark.parametrize("name", DATA)
@pytest.mark.parametrize("wind", [None, "severe"])
def test_turn_and_climb(name, wind):
    vehicle = flying(name)
    loads = []
    wind = environment.Wind(wind, seed=1) if wind else None
    fly(vehicle, 25, pi / 2, 1500, 222, wind, lambda v: loads.append(v.load_factor))
    assert degrees(course(vehicle)) == pytest.approx(90, abs=3)
    assert -vehicle.state[2] == pytest.approx(1500, abs=30)
    assert max(loads) < DATA[name]["max_load_factor"] + 1.5
    highest = []
    fly(vehicle, 40, pi / 2, 2200, 222, wind, lambda v: highest.append(-v.state[2]))
    assert -vehicle.state[2] == pytest.approx(2200, abs=30)
    assert max(highest) < 2300


def test_the_mius_gets_supersonic_but_not_faster_than_its_limit():
    vehicle = flying("Miuss")
    fly(vehicle, 120, 0, 1500, 500)
    assert 1.1 < vehicle.air(vehicle.state)[4] <= DATA["Miuss"]["max_mach"]


def test_fuel_burns_and_the_aircraft_gets_lighter():
    vehicle = flying("Miuss")
    before = vehicle.mass
    fly(vehicle, 30, 0, 1500, 300)
    assert vehicle.fuel < DATA["Miuss"]["fuel_kg"] and vehicle.mass < before


def test_stick_pulls_and_rolls():
    vehicle = flying("TFX")
    for _ in range(120):
        flight_control.stick(vehicle, 0, 0.5, 0)
        vehicle.step(six_dof.SUBSTEP)
    assert vehicle.state[5] < -5  # climbing
    for _ in range(60):
        flight_control.stick(vehicle, 0.5, 0, 0)
        vehicle.step(six_dof.SUBSTEP)
    assert degrees(six_dof.to_euler(vehicle.state[6:10])[0]) > 15  # right wing down


def test_full_stick_stays_within_the_limits():
    vehicle = flying("TFX", speed=300)
    loads, alphas = [], []
    for _ in range(360):
        flight_control.stick(vehicle, 0, 1, 0)
        vehicle.step(six_dof.SUBSTEP)
        loads.append(vehicle.load_factor)
        alphas.append(vehicle.air(vehicle.state)[1])
    assert max(loads) < 9.5 and max(alphas) < radians(27)
