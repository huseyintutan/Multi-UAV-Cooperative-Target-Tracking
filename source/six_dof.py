"""Six degree of freedom flight model: rigid body, aerodynamic tables, engine, fuel.

No simulator needed. World axes are north, east, down (NED); body axes are
forward, right, down. The attitude is a quaternion (w, x, y, z) from body to
world. SI units and radians. The numbers of each aircraft are in aircraft.json,
the control laws in flight_control.py, the link with the simulator in
flight_link.py.
"""
import json
from bisect import bisect_right
from math import asin, atan2, cos, exp, isfinite, pi, radians, sin, sqrt
from pathlib import Path

import environment

DATA = Path(__file__).resolve().parent / "aircraft.json"
SUBSTEP = 1 / 120  # s
ACTUATOR_LAG = 0.04  # s
IDLE = 0.05  # thrust of the idling engine, as a part of the dry thrust


def load_data(path=DATA):
    return {name: value for name, value in json.loads(Path(path).read_text(encoding="utf-8")).items()
            if name != "note"}


def validate_aircraft(data):
    """Physical consistency checks, including after Monte Carlo perturbations."""
    for key in ("empty_mass_kg", "inertia_mass_kg", "fuel_capacity_kg", "mtow_kg"):
        if not isfinite(data[key]) or data[key] <= 0:
            raise ValueError(f"Invalid {key}")
    if not 0 <= data["fuel_kg"] <= data["fuel_capacity_kg"]:
        raise ValueError("Invalid fuel load")
    if not 0 <= data["stores_kg"] <= data.get("max_payload_kg", data["mtow_kg"]):
        raise ValueError("Invalid payload")
    if sum(data[k] for k in ("empty_mass_kg", "fuel_kg", "stores_kg")) > data["mtow_kg"]:
        raise ValueError("Take-off mass exceeds MTOW")
    # Only the xz product of inertia is nonzero. The three principal moments
    # must be positive and satisfy the triangle inequality.
    x, y, z, xz = (data["inertia_kgm2"][k] for k in ("xx", "yy", "zz", "xz"))
    delta = sqrt((x - z) ** 2 + 4 * xz ** 2)
    a, b, c = sorted(((x + z - delta) / 2, y, (x + z + delta) / 2))
    if not (0 < a and c <= a + b and isfinite(c)):
        raise ValueError("Invalid inertia tensor")
    for table_name, axis, values in (("lift", "alpha_deg", "cl"), ("drag", "mach", "cd0")):
        xs, ys = data[table_name][axis], data[table_name][values]
        if (len(xs) < 2 or len(xs) != len(ys) or not all(map(isfinite, xs + ys))
                or any(a >= b for a, b in zip(xs, xs[1:]))):
            raise ValueError(f"Invalid {table_name} table")
    if min(data["drag"]["cd0"]) < 0 or not 0 <= data["drag"]["induced"] < float("inf"):
        raise ValueError("Invalid drag coefficient")


def clip(value, low, high):
    return low if value < low else high if value > high else value


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


def table(x, xs, ys):
    """Linear interpolation, held constant outside of the table."""
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = bisect_right(xs, x)
    return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])


# ---------------------------------------------------------------- attitude

def from_euler(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (roll, pitch, yaw) for f in (cos, sin))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def to_matrix(q):
    """Rows of the rotation matrix from body to world."""
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def from_matrix(m):
    roll, pitch, yaw = atan2(m[2][1], m[2][2]), -asin(clip(m[2][0], -1, 1)), atan2(m[1][0], m[0][0])
    return from_euler(roll, pitch, yaw)


def to_euler(q):
    """(roll, pitch, yaw)"""
    m = to_matrix(q)
    return atan2(m[2][1], m[2][2]), -asin(clip(m[2][0], -1, 1)), atan2(m[1][0], m[0][0])


def to_world(m, v):
    return tuple(r[0] * v[0] + r[1] * v[1] + r[2] * v[2] for r in m)


def to_body(m, v):
    return tuple(m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2] for i in range(3))


# ---------------------------------------------------------------- aircraft

class Vehicle:
    """State and equations of one aircraft.

    state is (position NED, velocity NED, quaternion, body rates), 13 numbers.
    """

    def __init__(self, data, latitude=0.0):
        validate_aircraft(data)
        self.data = data
        self.latitude = latitude
        self.fuel = data["fuel_kg"]
        self.state = (0.0, 0.0, -1000.0, 200.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.surfaces = [0.0, 0.0, 0.0]  # aileron, elevator, rudder, rad
        self.surface_commands = [0.0, 0.0, 0.0]
        self.thrust = 0.0  # N, lags behind thrust_command
        self.thrust_command = 0.0
        self.brake = self.gear = self.flaps = 0.0  # 0 to 1
        self.wind = (0.0, 0.0, 0.0)
        self.alphas = [radians(a) for a in data["lift"]["alpha_deg"]]
        self.load_factor = 1.0

    # ---- mass
    @property
    def mass(self):
        return self.data["empty_mass_kg"] + self.data["stores_kg"] + self.fuel

    def inertia(self):
        scale = self.mass / self.data["inertia_mass_kg"]
        return tuple(scale * self.data["inertia_kgm2"][k] for k in ("xx", "yy", "zz", "xz"))

    # ---- engine
    def thrust_limits(self, altitude, mach):
        """(dry, with reheat) at this height and speed, N."""
        density = environment.atmosphere(altitude)[0] / 1.225
        factor = density ** 0.75 * (1 - 0.25 * mach + 0.35 * mach * mach)
        if self.fuel <= 0:
            factor = 0.0
        return self.data["thrust_dry_n"] * factor, self.data["thrust_reheat_n"] * factor

    def fuel_flow(self, dry_limit):
        """kg/s at the present thrust."""
        dry = min(self.thrust, dry_limit)
        return (dry * self.data["fuel_flow_dry_kg_per_ns"]
                + (self.thrust - dry) * self.data["fuel_flow_reheat_kg_per_ns"])

    # ---- air
    def air(self, state, m=None):
        """(airspeed, alpha, beta, dynamic pressure, mach)"""
        m = m or to_matrix(state[6:10])
        u, v, w = to_body(m, [state[3 + i] - self.wind[i] for i in range(3)])
        speed = max(sqrt(u * u + v * v + w * w), 1.0)
        density, sound, _ = environment.atmosphere(-state[2])
        return speed, atan2(w, u), asin(clip(v / speed, -1, 1)), 0.5 * density * speed * speed, speed / sound

    def lift_factor(self, mach):
        """Compressibility: the lift slope grows towards Mach 1 and falls again behind it."""
        return 1 / sqrt(max(abs(1 - mach * mach), 0.36)) if mach > 0.3 else 1.0

    def lift_coefficient(self, alpha, mach):
        return table(alpha, self.alphas, self.data["lift"]["cl"]) * self.lift_factor(mach) \
            + self.flaps * self.data["flap_cl"]

    def drag_coefficient(self, lift, mach):
        d = self.data
        return (table(mach, d["drag"]["mach"], d["drag"]["cd0"]) + d["drag"]["induced"] * lift * lift
                + self.brake * d["brake_cd"] + self.gear * d["gear_cd"] + self.flaps * d["flap_cd"])

    def forces(self, air, surfaces):
        """Aerodynamic force in body axes, N."""
        _, alpha, beta, q, mach = air
        area = q * self.data["wing_area_m2"]
        cl = self.lift_coefficient(alpha, mach)
        lift, drag = area * cl, area * self.drag_coefficient(cl, mach)
        side = area * (self.data["side"]["beta"] * beta + self.data["side"]["rudder"] * surfaces[2])
        ca, sa, cb, sb = cos(alpha), sin(alpha), cos(beta), sin(beta)
        return -drag * ca * cb + lift * sa, side - drag * sb, -drag * sa * cb - lift * ca

    def moments(self, air, rates, surfaces):
        """Aerodynamic moment in body axes, N m."""
        speed, alpha, beta, q, _ = air
        d = self.data
        span, chord = d["span_m"], d["chord_m"]
        area = q * d["wing_area_m2"]
        p, r = rates[0] * span / (2 * speed), rates[2] * span / (2 * speed)
        pitch_rate = rates[1] * chord / (2 * speed)
        a, e, n = surfaces
        roll, pitch, yaw = d["roll"], d["pitch"], d["yaw"]
        return (area * span * (roll["beta"] * beta + roll["rate"] * p + roll["yaw_rate"] * r
                               + roll["aileron"] * a + roll["rudder"] * n),
                area * chord * (pitch["zero"] + pitch["alpha"] * alpha + pitch["rate"] * pitch_rate
                                + pitch["elevator"] * e),
                area * span * (yaw["beta"] * beta + yaw["rate"] * r + yaw["roll_rate"] * p
                               + yaw["aileron"] * a + yaw["rudder"] * n))

    def rate_change(self, rates, moments):
        """Rotational equations: J^-1 (M - w x J w), for a symmetric aircraft (only Jxz)."""
        xx, yy, zz, xz = self.inertia()
        p, q, r = rates
        l = moments[0] - (q * r * (zz - yy) - p * q * xz)
        m = moments[1] - (p * r * (xx - zz) + (p * p - r * r) * xz)
        n = moments[2] - (p * q * (yy - xx) + q * r * xz)
        det = xx * zz - xz * xz
        return (zz * l + xz * n) / det, m / yy, (xz * l + xx * n) / det

    # ---- equations of motion
    def derivative(self, state):
        m = to_matrix(state[6:10])
        air = self.air(state, m)
        rates = state[10:13]
        fx, fy, fz = self.forces(air, self.surfaces)
        mass = self.mass
        ax, ay, az = to_world(m, (fx + self.thrust, fy, fz))
        w, x, y, z = state[6:10]
        p, q, r = rates
        return (*state[3:6], ax / mass, ay / mass, az / mass + environment.gravity(self.latitude, -state[2]),
                0.5 * (-x * p - y * q - z * r), 0.5 * (w * p + y * r - z * q),
                0.5 * (w * q + z * p - x * r), 0.5 * (w * r + x * q - y * p),
                *self.rate_change(rates, self.moments(air, rates, self.surfaces)))

    def step(self, dt):
        """Actuators, engine, fuel, then the rigid body with Runge-Kutta 4."""
        limit, rate = radians(self.data["surface_limit_deg"]), radians(self.data["surface_rate_deg_s"])
        for i, command in enumerate(self.surface_commands):
            move = (clip(command, -limit, limit) - self.surfaces[i]) * (1 - exp(-dt / ACTUATOR_LAG))
            self.surfaces[i] += clip(move, -rate * dt, rate * dt)
        mach = self.air(self.state)[4]
        dry, reheat = self.thrust_limits(-self.state[2], mach)
        wanted = clip(self.thrust_command, IDLE * dry, reheat)
        self.thrust += (wanted - self.thrust) * (1 - exp(-dt / self.data["spool_s"]))
        self.fuel = max(0.0, self.fuel - self.fuel_flow(dry) * dt)

        s = self.state
        k1 = self.derivative(s)
        k2 = self.derivative([a + dt / 2 * b for a, b in zip(s, k1)])
        k3 = self.derivative([a + dt / 2 * b for a, b in zip(s, k2)])
        k4 = self.derivative([a + dt * b for a, b in zip(s, k3)])
        new = [a + dt / 6 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(s, k1, k2, k3, k4)]
        size = sqrt(sum(v * v for v in new[6:10]))
        new[6:10] = [v / size for v in new[6:10]]
        self.state = tuple(new)
        self.load_factor = -self.forces(self.air(self.state), self.surfaces)[2] / (self.mass * environment.G0)

    def trim(self, position, velocity):
        """Wings level, flying towards velocity with the lift and thrust that carry the aircraft."""
        north, east, down = (a - b for a, b in zip(velocity, self.wind))
        flat = sqrt(north * north + east * east)
        self.load_factor, alpha = 1.0, 0.0
        for _ in range(20):
            self.set_state(position, velocity, from_euler(0.0, atan2(-down, flat) + alpha, atan2(east, north)))
            _, alpha, _, q, mach = self.air(self.state)
            area = q * self.data["wing_area_m2"]
            cl = self.lift_coefficient(alpha, mach)
            missing = self.mass * environment.gravity(self.latitude, -position[2]) / area - cl
            alpha = clip(alpha + missing / 5, 0.0, radians(self.data["max_alpha_deg"]))
        self.thrust = self.thrust_command = min(area * self.drag_coefficient(cl, mach),
                                                self.thrust_limits(-position[2], mach)[1])

    def set_state(self, position, velocity, quaternion, rates=(0.0, 0.0, 0.0)):
        self.state = (*position, *velocity, *quaternion, *rates)
