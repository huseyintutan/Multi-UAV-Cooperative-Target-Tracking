"""Aircraft telemetry: one UDP/JSON packet per aircraft.

The values are the simulator's own state (ground truth). tracking.py adds the
simulated sensor measurements and the estimate of the target.
Harfang axes: x = east, y = up, z = north.
"""
import json
import socket
import traceback

from pyproj import Transformer

import replay
import tracking

HOST = "127.0.0.1"
PORT = 1234
RATE_HZ = 20

_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
_sock.setblocking(False)
_file = None  # set by record_to(), packets then go there and not to the dashboard
# always_xy: input is (easting, northing), output is (longitude, latitude)
_to_wgs84 = Transformer.from_crs("epsg:32630", "epsg:4326", always_xy=True)


tracker = None  # tracking.LiveTracker, see start_tracking()


def start_tracking(use_range=True, seed=0):
    global tracker
    tracker = tracking.LiveTracker(use_range=use_range, seed=seed)


def annotate(packet):
    """Adds measurements and estimate. A mistake there must not stop the flight."""
    global tracker
    if tracker is None:
        return
    try:
        tracker.annotate(packet)
    except Exception:
        traceback.print_exc()
        print("Tracking is switched off")
        tracker = None


def to_geodetic(x, y, z):
    """Simulator position -> (latitude, longitude, altitude)."""
    lon, lat = _to_wgs84.transform(x, z)
    return lat, lon, y


def heading_rate(previous, current, dt):
    """Heading change in deg/s, taking the 360 -> 0 wrap into account."""
    return ((current - previous + 180) % 360 - 180) / dt


def record_to(path, scenario, **more):
    """Writes packets straight to a file, in the same format as server.py.

    Used without a window, where the simulation runs faster than real time
    and UDP packets could get lost.
    """
    global _file
    _file = open(path, "w", encoding="utf-8")
    _file.write(replay.header_line(scenario, **more))


def stop_recording():
    global _file
    _file.close()
    _file = None


class TelemetrySender:
    """Throttled sender owned by one aircraft. Runs on simulation time."""

    def __init__(self):
        self.time = 0.0
        self.last_sent = None
        self.last_heading = None
        self.guidance = None  # what a follower steers by, "truth" or "estimate"

    def update(self, aircraft, dts):
        self.time += dts
        elapsed = None if self.last_sent is None else self.time - self.last_sent
        if elapsed is not None and elapsed < 1 / RATE_HZ - 1e-6:
            return

        pos = aircraft.parent_node.GetTransform().GetPos()
        lat, lon, alt = to_geodetic(pos.x, pos.y, pos.z)
        heading = aircraft.get_heading()
        yaw_rate = 0.0 if not elapsed else heading_rate(self.last_heading, heading, elapsed)
        packet = {
            "id": aircraft.name,
            "model": aircraft.model_name,
            "side": "ally" if aircraft.nationality == 1 else "target",
            "sim_time": self.time,
            "position": [pos.x, pos.y, pos.z],
            "latitude": lat,
            "longitude": lon,
            "altitude": alt,
            "speed_kmh": aircraft.get_linear_speed() * 3.6,
            "heading": heading,
            "pitch": aircraft.get_pitch_attitude(),
            "roll": aircraft.get_roll_attitude(),
            "yaw_rate": yaw_rate,
        }
        link = getattr(aircraft, "flight_link", None)
        if link is not None and link.position is not None:
            packet["flight"] = link.instruments()
        if self.guidance:
            packet["guidance"] = self.guidance
        self.last_sent = self.time
        self.last_heading = heading
        annotate(packet)
        if _file is not None:
            _file.write(json.dumps({"t": round(self.time, 4), **packet}) + "\n")
            return
        try:
            _sock.sendto(json.dumps(packet).encode("utf-8"), (HOST, PORT))
        except OSError:
            pass  # the dashboard is optional, never stop the simulation for it
