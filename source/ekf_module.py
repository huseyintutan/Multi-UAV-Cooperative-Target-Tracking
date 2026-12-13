"""Extended Kalman filter for one target, optionally as an IMM.

State: [east, up, north, v_east, v_up, v_north] (m, m/s), and the turn rate
omega (rad/s, positive to the right) when the IMM is used.
model="cv":  constant velocity, with white acceleration noise for manoeuvres.
model="imm": interacting multiple model of constant velocity and a horizontal
             coordinated turn, for targets that turn hard.
The GPS bias of each aircraft is carried as a consider state (Schmidt-Kalman).
"""
import numpy as np

from sensors import angles, direction, wrap

# Spectral density of the unknown acceleration, (m/s^2)^2 s. Larger follows
# turns faster, smaller smooths more.
ACCELERATION_NOISE = 100.0
INITIAL_SPEED_SIGMA = 300.0  # m/s, the velocity is unknown at the start
MIN_CROSSING_ANGLE = np.radians(3)  # for a start from two bearings

DEFAULT_MODEL = "imm"  # "cv" is the plain constant velocity EKF

# IMM: acceleration noise of each mode, (m/s^2)^2 s
IMM_CV_NOISE = 10.0
IMM_TURN_NOISE = 10.0
TURN_RATE_NOISE = 0.003  # (rad/s^2)^2 s, how fast the turn rate may change
INITIAL_TURN_RATE_SIGMA = 0.1  # rad/s
MODE_SOJOURN = {"cv": 20.0, "ct": 8.0}  # s, mean time before switching
INITIAL_MODE_PROBABILITY = {"cv": 0.8, "ct": 0.2}
MIN_MODE_PROBABILITY = 1e-4

# A filter that breaks one of these has diverged, see TargetTracker.healthy
MAX_SPEED = 1500.0  # m/s
MAX_TURN_RATE = 2.0  # rad/s
MAX_SURPRISE = 30.0  # squared residual in units of its covariance, about 2 is normal
MAX_SURPRISES = 5  # measurements in a row


def angle_model(x, own):
    return np.array(angles(x[:3] - own))


def angle_jacobian(x, own):
    east, up, north = x[:3] - own
    flat2 = east ** 2 + north ** 2
    flat, r2 = np.sqrt(flat2), flat2 + up ** 2
    jacobian = np.zeros((2, 6))
    jacobian[0, :3] = north / flat2, 0, -east / flat2
    jacobian[1, :3] = -east * up / (flat * r2), flat / r2, -north * up / (flat * r2)
    return jacobian


def range_model(x, own):
    return np.array([np.linalg.norm(x[:3] - own)])


def range_jacobian(x, own):
    line = x[:3] - own
    jacobian = np.zeros((1, 6))
    jacobian[0, :3] = line / np.linalg.norm(line)
    return jacobian


def turn_motion(x, dt):
    """Coordinated turn in the horizontal plane, constant climb rate. x: 7 states."""
    east, up, north, ve, vu, vn, omega = x
    turn = omega * dt
    if abs(turn) < 1e-6:
        sine, versine = dt, turn * dt / 2  # sin(turn)/omega and (1 - cos(turn))/omega for small turns
    else:
        sine, versine = np.sin(turn) / omega, (1 - np.cos(turn)) / omega
    c, s = np.cos(turn), np.sin(turn)
    return np.array([east + ve * sine + vn * versine, up + vu * dt, north + vn * sine - ve * versine,
                     ve * c + vn * s, vu, vn * c - ve * s, omega])


def turn_jacobian(x, dt):
    step = np.array([1, 1, 1, 0.01, 0.01, 0.01, 1e-5])
    return np.column_stack([(turn_motion(x + d, dt) - turn_motion(x - d, dt)) / (2 * d[i])
                            for i, d in enumerate(np.diag(step))])


def white_acceleration(q, dt):
    eye = np.eye(3)
    return q * np.block([[dt ** 3 / 3 * eye, dt ** 2 / 2 * eye], [dt ** 2 / 2 * eye, dt * eye]])


class TargetTracker:
    """EKF (or IMM of EKFs) of the target, with the GPS biases as "consider" states.

    A bias is not estimated (one aircraft can not tell it from the target's
    position), but its uncertainty and its correlation with the estimate are
    carried along (Schmidt-Kalman filter). Without that the filter believes
    every GPS sample is independent and becomes too sure of itself.
    links: {aircraft: (sensitivity, sigma, tau)} of the biases the starting
    position depends on, as position_from_range and triangulate give them.
    """

    def __init__(self, t, position, position_covariance, links=None, acceleration_noise=ACCELERATION_NOISE,
                 consider_bias=True, model=DEFAULT_MODEL):
        if model == "cv":
            self.modes, self.n = [("cv", acceleration_noise)], 6
        elif model == "imm":
            self.modes, self.n = [("cv", IMM_CV_NOISE), ("ct", IMM_TURN_NOISE)], 7
        else:
            raise ValueError(f"unknown model {model!r}")
        x = np.zeros(self.n)
        x[:3] = position
        P = np.eye(self.n) * INITIAL_SPEED_SIGMA ** 2
        P[:3, :] = P[:, :3] = 0
        P[:3, :3] = position_covariance
        if self.n == 7:
            P[6, 6] = INITIAL_TURN_RATE_SIGMA ** 2
        k = len(self.modes)
        self.x, self.P = np.tile(x, (k, 1)), np.tile(P, (k, 1, 1))
        self.mu = np.array([INITIAL_MODE_PROBABILITY[name] for name, _ in self.modes]) if k > 1 else np.ones(1)
        self.t = t
        self.last_measurement = t
        self.surprises = 0  # measurements in a row that do not fit at all
        self.consider_bias = consider_bias
        self.biases = []  # (aircraft, sigma, tau), in the order of the extra states
        for name, (sensitivity, sigma, tau) in (links or {}).items():
            self._add_bias(name, sigma, tau, sensitivity)

    def _add_bias(self, name, sigma, tau, sensitivity=None):
        """3 more states for the bias of an aircraft. Returns their first index or None."""
        if not self.consider_bias or sigma <= 0:
            return None
        for i, (known, _, _) in enumerate(self.biases):
            if known == name:
                return self.n + 3 * i
        k, n = self.x.shape
        x, P = np.zeros((k, n + 3)), np.zeros((k, n + 3, n + 3))
        x[:, :n], P[:, :n, :n] = self.x, self.P
        P[:, n:, n:] = np.eye(3) * sigma ** 2
        if sensitivity is not None:
            # The start position moved with the bias: error = -sensitivity @ bias
            P[:, :3, n:] = -sensitivity * sigma ** 2
            P[:, n:, :3] = np.swapaxes(P[:, :3, n:], 1, 2)
        self.x, self.P = x, P
        self.biases.append((name, sigma, tau))
        return n

    def _mix(self, dt):
        """IMM interaction: each mode starts from a blend of all of them."""
        stay = np.array([np.exp(-dt / MODE_SOJOURN[name]) for name, _ in self.modes])
        k = len(self.modes)
        switch = np.where(np.eye(k, dtype=bool), stay[:, None], ((1 - stay) / (k - 1))[:, None])
        predicted = self.mu @ switch
        weights = switch * self.mu[:, None] / predicted  # [from, to]
        x = weights.T @ self.x
        P = np.zeros_like(self.P)
        for j in range(k):
            for i in range(k):
                d = self.x[i] - x[j]
                P[j] += weights[i, j] * (self.P[i] + np.outer(d, d))
        self.x, self.P, self.mu = x, P, predicted

    def predict(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        if len(self.modes) > 1:
            self._mix(dt)
        size = self.x.shape[1]
        for j, (name, q) in enumerate(self.modes):
            F, Q = np.eye(size), np.zeros((size, size))
            if name == "ct":
                F[:7, :7] = turn_jacobian(self.x[j, :7], dt)
                Q[6, 6] = TURN_RATE_NOISE * dt
            else:
                F[:3, 3:6] = dt * np.eye(3)
            Q[:6, :6] = white_acceleration(q, dt)
            for i, (_, sigma, tau) in enumerate(self.biases):
                if tau > 0:
                    a = np.exp(-dt / tau)
                    b = slice(self.n + 3 * i, self.n + 3 + 3 * i)
                    F[b, b] = a * np.eye(3)
                    Q[b, b] = sigma ** 2 * (1 - a * a) * np.eye(3)
            if name == "ct":
                self.x[j, :7] = turn_motion(self.x[j, :7], dt)
                self.x[j, 7:] = F[7:, 7:] @ self.x[j, 7:]
            else:
                self.x[j] = F @ self.x[j]
            self.P[j] = F @ self.P[j] @ F.T + Q
        self.t = t

    def update(self, m):
        """A measurement from sensors.simulate. The white own position noise is added to R."""
        self.predict(m["t"])
        self.last_measurement = m["t"]
        own = m["own"]
        column = self._add_bias(m["id"], m.get("own_bias_sigma", 0.0), m.get("own_bias_tau", 0.0)) \
            if "id" in m else None
        likelihood = np.ones(len(self.modes))
        surprise = np.zeros(len(self.modes))
        for j in range(len(self.modes)):
            x, P = self.x[j], self.P[j]
            if "range" in m:
                z, H6 = np.array([m["range"]]), range_jacobian(x[:6], own)
                residual = z - range_model(x[:6], own)
                R = np.array([[m["sigma_range"] ** 2 + m["own_sigma"] ** 2]])
            else:
                line = x[:3] - own
                distance = np.linalg.norm(line)
                elevation = angles(line)[1]
                variance = m["sigma_angle"] ** 2 + (m["own_sigma"] / distance) ** 2
                R = np.diag([variance / np.cos(elevation) ** 2, variance])
                z, H6 = np.array([m["azimuth"], m["elevation"]]), angle_jacobian(x[:6], own)
                residual = wrap(z - angle_model(x[:6], own))
            H = np.zeros((len(z), len(x)))
            H[:, :6] = H6
            if column is not None:
                # The true own position is the measured one minus the bias
                H[:, column:column + 3] = H6[:, :3]
            S = H @ P @ H.T + R
            surprise[j] = residual @ np.linalg.solve(S, residual)
            K = np.linalg.solve(S, H @ P).T
            K[self.n:] = 0  # the biases are considered, not estimated
            self.x[j] = x + K @ residual
            A = np.eye(len(x)) - K @ H
            self.P[j] = A @ P @ A.T + K @ R @ K.T  # Joseph form, needed with the cut gain
            if len(self.modes) > 1:
                likelihood[j] = np.exp(-0.5 * surprise[j]) / np.sqrt(np.linalg.det(2 * np.pi * S))
        self.surprises = self.surprises + 1 if surprise.min() > MAX_SURPRISE else 0
        if len(self.modes) > 1:
            mu = self.mu * likelihood
            if mu.sum() > 0:
                self.mu = np.maximum(mu / mu.sum(), MIN_MODE_PROBABILITY)
                self.mu /= self.mu.sum()

    @property
    def healthy(self):
        """False when the filter diverged: impossible numbers or measurements that keep contradicting it."""
        variances = np.diagonal(self.P, axis1=1, axis2=2)
        return bool(np.isfinite(self.x).all() and np.isfinite(self.P).all() and (variances >= 0).all()
                    and np.linalg.norm(self.x[:, 3:6], axis=1).max() <= MAX_SPEED
                    and (self.n == 6 or np.abs(self.x[:, 6]).max() <= MAX_TURN_RATE)
                    and self.surprises < MAX_SURPRISES)

    @property
    def state(self):
        """(x, P) of position and velocity, the modes combined."""
        x = self.mu @ self.x[:, :6]
        P = np.zeros((6, 6))
        for mu, xj, Pj in zip(self.mu, self.x, self.P):
            d = xj[:6] - x
            P += mu * (Pj[:6, :6] + np.outer(d, d))
        return x, P

    @property
    def mode_probabilities(self):
        return {name: float(mu) for (name, _), mu in zip(self.modes, self.mu)}


def bias_of(m):
    return m.get("own_bias_sigma", 0.0), m.get("own_bias_tau", 0.0)


def with_biases(covariance, links):
    """The covariance with the bias part of every link added."""
    covariance = covariance.copy()
    for sensitivity, sigma, _ in links.values():
        covariance += sigma ** 2 * sensitivity @ sensitivity.T
    return covariance


def position_from_range(angle, distance):
    """(position, covariance, links) from one angle and one range measurement of the same aircraft.

    links: {aircraft: (d position / d its GPS bias, bias sigma, bias tau)}.
    """
    u = direction(angle["azimuth"], angle["elevation"])
    position = angle["own"] + distance["range"] * u
    along = np.outer(u, u)
    across = (distance["range"] * angle["sigma_angle"]) ** 2 + angle["own_sigma"] ** 2
    covariance = (distance["sigma_range"] ** 2 + angle["own_sigma"] ** 2) * along + across * (np.eye(3) - along)
    links = {angle["id"]: (np.eye(3), *bias_of(angle))} if "id" in angle and bias_of(angle)[0] > 0 else {}
    return position, with_biases(covariance, links), links


def triangulate(bearings):
    """(position, covariance, links) where the lines of sight of two or more aircraft cross.

    None when the lines are nearly parallel or cross behind an aircraft.
    """
    lines = [direction(b["azimuth"], b["elevation"]) for b in bearings]
    crossing = max((np.arccos(np.clip(a @ b, -1, 1)) for a in lines for b in lines), default=0)
    if crossing < MIN_CROSSING_ANGLE:
        return None
    position = None
    for _ in range(3):  # the weights depend on the distance, which the solution gives
        information, vector = np.zeros((3, 3)), np.zeros(3)
        for b, u in zip(bearings, lines):
            distance = 1000.0 if position is None else np.linalg.norm(position - b["own"])
            weight = (np.eye(3) - np.outer(u, u)) / ((distance * b["sigma_angle"]) ** 2 + b["own_sigma"] ** 2)
            information += weight
            vector += weight @ b["own"]
        position = np.linalg.solve(information, vector)
    if any(u @ (position - b["own"]) <= 0 for b, u in zip(bearings, lines)):
        return None
    covariance = np.linalg.inv(information)
    links = {}
    for b, u in zip(bearings, lines):
        if "id" in b and bias_of(b)[0] > 0:
            distance = np.linalg.norm(position - b["own"])
            weight = (np.eye(3) - np.outer(u, u)) / ((distance * b["sigma_angle"]) ** 2 + b["own_sigma"] ** 2)
            links[b["id"]] = (covariance @ weight, *bias_of(b))
    return position, with_biases(covariance, links), links
