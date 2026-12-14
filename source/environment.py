"""Atmosphere, gravity, wind and turbulence for the six degree of freedom model.

No simulator needed. SI units, angles in radians unless the name says otherwise.
The Earth is flat: the flights stay within 40 km of the origin.
"""
from math import cos, exp, radians, sin, sqrt
from random import Random

# US Standard Atmosphere 1976 (geopotential height m, temperature K, lapse K/m, pressure Pa)
LAYERS = ((0, 288.15, -0.0065, 101325.0), (11000, 216.65, 0.0, 22632.06), (20000, 216.65, 0.001, 5474.889),
          (32000, 228.65, 0.0028, 868.0187), (47000, 270.65, 0.0, 110.9063))
G0 = 9.80665
GAS = 287.053
EARTH_RADIUS = 6356766.0  # m, for the geopotential height


def atmosphere(altitude):
    """(density kg/m3, speed of sound m/s, pressure Pa) at a height above the sea."""
    h = max(-1000.0, altitude)
    h = min(51000.0, EARTH_RADIUS * h / (EARTH_RADIUS + h))
    base, temperature, lapse, pressure = next((row for row in reversed(LAYERS) if h >= row[0]), LAYERS[0])
    t = temperature + lapse * (h - base)
    if lapse:
        p = pressure * (t / temperature) ** (-G0 / (GAS * lapse))
    else:
        p = pressure * exp(-G0 * (h - base) / (GAS * temperature))
    return p / (GAS * t), sqrt(1.4 * GAS * t), p


def gravity(latitude_deg, altitude):
    """WGS84 normal gravity (Somigliana) with its change with height, m/s2."""
    s = sin(radians(latitude_deg)) ** 2
    surface = 9.7803253359 * (1 + 0.00193185265241 * s) / sqrt(1 - 0.00669437999013 * s)
    f, m, a = 1 / 298.257223563, 0.00344978650684, 6378137.0
    return surface * (1 - 2 / a * (1 + f + m - 2 * f * s) * altitude + 3 * altitude ** 2 / a ** 2)


# wind at 10 m (m/s) and strength of the turbulence well above the ground (m/s, MIL-F-8785C orders of magnitude)
WEATHER = {"calm": (0.0, 0.0), "light": (5.0, 1.0), "moderate": (10.0, 2.5), "severe": (18.0, 5.0)}
FOOT = 0.3048


class Wind:
    """Mean wind that grows with height, plus Dryden turbulence. One per aircraft.

    It has its own random numbers, so the weather does not change the rest of the flight.
    """

    def __init__(self, weather="calm", from_deg=270.0, seed=0, factor=1.0):
        self.mean, self.sigma = (factor * value for value in WEATHER[weather])
        self.toward = radians(from_deg + 180)
        self.random = Random(seed)
        self.u = 0.0
        self.v, self.w = [0.0, 0.0], [0.0, 0.0]

    def steady(self, height):
        """Wind speed at a height above the ground. Constant above 1 km."""
        return self.mean * (min(max(height, 2.0), 1000.0) / 10) ** 0.143

    def scales(self, height):
        """(length along and across, vertical length, sigma along and across, vertical sigma), MIL-F-8785C."""
        feet = max(height, 3.0) / FOOT
        low = min(feet, 1000.0)
        shape = 0.177 + 0.000823 * low
        # Near the ground the strength follows from the wind at 6 m
        near = 0.1 * self.steady(6.0)
        below = (low / shape ** 1.2 * FOOT, low * FOOT, near / shape ** 0.4, near)
        above = (1750 * FOOT, 1750 * FOOT, self.sigma, self.sigma)
        mix = min(max((feet - 1000) / 1000, 0.0), 1.0)
        return tuple(a + (b - a) * mix for a, b in zip(below, above))

    def step(self, dt, height, airspeed, course):
        """Velocity of the air (north, east, down). course is the direction of flight."""
        speed = self.steady(height)
        north, east, down = speed * cos(self.toward), speed * sin(self.toward), 0.0
        if self.sigma > 0:
            length, length_w, sigma, sigma_w = self.scales(height)
            v = max(airspeed, 30.0)
            a = exp(-dt * v / length)
            self.u = a * self.u + sqrt(1 - a * a) * self.random.gauss(0, sigma)
            side = self._second_order(self.v, dt * v / length, sigma)
            up = self._second_order(self.w, dt * v / length_w, sigma_w)
            north += self.u * cos(course) - side * sin(course)
            east += self.u * sin(course) + side * cos(course)
            down += up
        return north, east, down

    def _second_order(self, state, step, sigma):
        """(1 + sqrt(3) T s) / (1 + T s)^2 driven by white noise; its standard deviation is sigma."""
        a = exp(-step)
        # x1 is the first lag with variance 1/2, x2 the second one; the sum below has variance 1
        state[0] = a * state[0] + sqrt((1 - a * a) / 2) * self.random.gauss(0, 1)
        state[1] = a * state[1] + (1 - a) * state[0]
        return sigma * (sqrt(3) * state[0] + (1 - sqrt(3)) * state[1])
