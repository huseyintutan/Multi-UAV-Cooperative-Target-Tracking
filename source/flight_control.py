"""Control laws of the six degree of freedom model: from heading, height and
speed (or the stick) to the control surfaces and the thrust.

The outer loop turns the commands into the accelerations they need and those
into bank and angle of attack. The inner loop is a dynamic inversion: it
computes the moments that give the wanted body rates and the surface angles
that make them. Load factor and angle of attack stay within the limits of the
aircraft.
"""
from math import atan2, cos, hypot, radians, sin, sqrt

import environment
from six_dof import clip, to_body, to_matrix, to_euler, wrap

HEADING_GAIN = 0.35  # 1/s
HEIGHT_GAIN, CLIMB_GAIN = 0.25, 1.0  # 1/s
SPEED_GAIN = 0.35  # 1/s
SAFE_SPEED = 150.0  # m/s, slower aircraft climb gently
LEVEL_OFF = 3.0  # m/s2, used to plan the end of a climb
BANK_GAIN, ALPHA_GAIN, BETA_GAIN, RATE_GAIN = 2.0, 3.0, 1.5, 9.0  # 1/s
MAX_BANK = radians(80)
MAX_CLIMB = radians(25)
MACH_MARGIN = 0.02


def alpha_for(vehicle, lift, air):
    """Angle of attack that gives this lift in N, within the limit of the aircraft."""
    _, _, _, q, mach = air
    low, high = radians(-8), radians(vehicle.data["max_alpha_deg"])
    wanted = lift / (q * vehicle.data["wing_area_m2"])
    for _ in range(12):  # the lift grows with alpha up to the limit, so halving finds it
        middle = (low + high) / 2
        if vehicle.lift_coefficient(middle, mach) < wanted:
            low = middle
        else:
            high = middle
    return (low + high) / 2


def autopilot(vehicle, heading, altitude, speed):
    """Sets surfaces and thrust. heading is the wanted course over ground (rad), speed over ground (m/s)
    or None to leave the thrust alone."""
    state, data = vehicle.state, vehicle.data
    m = to_matrix(state[6:10])
    air = vehicle.air(state, m)
    north, east, down = state[3:6]
    ground = max(hypot(north, east), 1.0)
    total = sqrt(ground * ground + down * down)
    g = environment.gravity(vehicle.latitude, -state[2])

    # Accelerations: upwards and to the right of the course
    error = altitude + state[2]
    # Not faster than what can still be stopped at the wanted height
    steepest = sin(MAX_CLIMB)
    if error > 0:
        steepest = min(steepest, climb_reserve(vehicle, air, g, speed))
    climb = min(HEIGHT_GAIN * abs(error), sqrt(2 * LEVEL_OFF * abs(error)), total * steepest)
    climb = climb if error > 0 else -climb
    up = clip(g + CLIMB_GAIN * (climb + down), 0.2 * g, 2.5 * g)
    most = data["autopilot_load_factor"] * g
    room = sqrt(max(most * most - up * up, 0.0))
    right = clip(ground * HEADING_GAIN * wrap(heading - atan2(east, north)), -room, room)
    bank = clip(atan2(right, up), -MAX_BANK, MAX_BANK)
    # While the aircraft is still rolling, only the part along its own lift is asked for
    roll, _, _ = to_euler(state[6:10])
    lift = vehicle.mass * clip(up * cos(roll) + right * sin(roll), -g, data["max_load_factor"] * g)
    alpha = alpha_for(vehicle, lift, air)

    rate = radians(data["roll_rate_deg_s"])
    inner_loop(vehicle, m, air, clip(BANK_GAIN * wrap(bank - roll), -rate, rate), alpha=alpha)
    if speed is not None:
        auto_throttle(vehicle, m, air, speed, total)


def climb_reserve(vehicle, air, g, speed):
    """Sine of the steepest climb that leaves thrust for gaining speed while the aircraft is slow."""
    true_speed, alpha, _, q, mach = air
    cl = vehicle.lift_coefficient(alpha, mach)
    drag = q * vehicle.data["wing_area_m2"] * vehicle.drag_coefficient(cl, mach)
    spare = (vehicle.thrust_limits(-vehicle.state[2], mach)[1] - drag) / (vehicle.mass * g)
    missing = clip((max(speed or 0.0, SAFE_SPEED) - true_speed) / SAFE_SPEED, 0.0, 0.8)
    return max(spare * (1 - missing), 0.02)


def stick(vehicle, roll, pitch, yaw):
    """Rate command from stick and pedals, each -1 to 1 (right, nose up, nose right)."""
    data = vehicle.data
    m = to_matrix(vehicle.state[6:10])
    air = vehicle.air(vehicle.state, m)
    inner_loop(vehicle, m, air, roll * radians(data["roll_rate_deg_s"]), pitch_rate=pitch * radians(25),
               beta=-yaw * radians(5))


def inner_loop(vehicle, m, air, roll_rate, alpha=None, pitch_rate=None, beta=0.0):
    state, data = vehicle.state, vehicle.data
    speed, now_alpha, now_beta, q, _ = air
    p, pitch, r = state[10:13]
    g = environment.gravity(vehicle.latitude, -state[2])
    fx, fy, fz = vehicle.forces(air, vehicle.surfaces)
    gx, gy, gz = to_body(m, (0.0, 0.0, g))
    ay, az = fy / vehicle.mass + gy, fz / vehicle.mass + gz
    limit = radians(data["max_alpha_deg"])
    if alpha is None:
        # The stick commands a rate, up to the limits of angle of attack and load factor
        heaviest = data["max_load_factor"] * environment.G0 * vehicle.mass
        most = min(limit, alpha_for(vehicle, heaviest, air))
        wanted_q = min(pitch_rate, ALPHA_GAIN * (most - now_alpha) - az / speed)
    else:
        # alpha' = q + az / V, so this q makes alpha approach its command
        wanted_q = ALPHA_GAIN * (min(alpha, limit) - now_alpha) - az / speed
    wanted_p = roll_rate * cos(now_alpha)
    # beta' = p sin(alpha) - r cos(alpha) + ay / V
    wanted_r = (wanted_p * sin(now_alpha) + ay / speed - BETA_GAIN * (beta - now_beta)) / max(cos(now_alpha), 0.5)

    # Moments for the wanted change of the rates, minus those that are there without the surfaces
    xx, yy, zz, xz = vehicle.inertia()
    dp, dq, dr = (RATE_GAIN * (a - b) for a, b in ((wanted_p, p), (wanted_q, pitch), (wanted_r, r)))
    free = vehicle.moments(air, (p, pitch, r), (0.0, 0.0, 0.0))
    l = xx * dp - xz * dr + pitch * r * (zz - yy) - p * pitch * xz - free[0]
    mm = yy * dq + p * r * (xx - zz) + (p * p - r * r) * xz - free[1]
    n = zz * dr - xz * dp + p * pitch * (yy - xx) + pitch * r * xz - free[2]
    area = q * data["wing_area_m2"]
    l, mm, n = l / (area * data["span_m"]), mm / (area * data["chord_m"]), n / (area * data["span_m"])
    roll, yaw = data["roll"], data["yaw"]
    det = roll["aileron"] * yaw["rudder"] - roll["rudder"] * yaw["aileron"]
    vehicle.surface_commands = [(l * yaw["rudder"] - n * roll["rudder"]) / det, mm / data["pitch"]["elevator"],
                                (n * roll["aileron"] - l * yaw["aileron"]) / det]


def auto_throttle(vehicle, m, air, speed, ground_speed):
    """Thrust for the wanted speed over ground, air brake when idling is not enough."""
    true_speed, alpha, _, q, mach = air
    data = vehicle.data
    # Not faster than the aircraft may fly
    allowed = (data["max_mach"] - MACH_MARGIN) / mach * true_speed
    change = min(SPEED_GAIN * (speed - ground_speed), SPEED_GAIN * (allowed - true_speed))
    climb = -vehicle.state[5] / ground_speed
    g = environment.gravity(vehicle.latitude, -vehicle.state[2])
    cl = vehicle.lift_coefficient(alpha, mach)
    area = q * data["wing_area_m2"]
    drag = area * (vehicle.drag_coefficient(cl, mach) - vehicle.brake * data["brake_cd"])
    needed = vehicle.mass * (change + g * climb) + drag
    idle = 0.05 * vehicle.thrust_limits(-vehicle.state[2], mach)[0]
    vehicle.thrust_command = max(needed, 0.0)
    vehicle.brake = clip((idle - needed) / (area * data["brake_cd"]), 0.0, 1.0)
