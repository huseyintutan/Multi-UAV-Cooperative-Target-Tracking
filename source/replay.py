"""Recorded flights: JSON lines, one header and then one line per telemetry packet."""
import json
import subprocess
import time
from bisect import bisect_right
from datetime import datetime
from pathlib import Path


def code_version():
    """Git commit, with -dirty when files were changed since. None without git."""
    try:
        return subprocess.run(["git", "describe", "--always", "--dirty"], cwd=Path(__file__).resolve().parent,
                              capture_output=True, text=True, timeout=5, check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None


def header_line(scenario=None, **more):
    """First line of a recording. load() skips it because it has no time."""
    return json.dumps({"header": {"scenario": scenario, "version": code_version(),
                                  "created": datetime.now().isoformat(timespec="seconds"), **more}}) + "\n"


def summary(path):
    """Header values and duration without reading the whole file. None if there is no flight in it.

    Recordings made before the header was added get the file's own date.
    """
    path = Path(path)
    try:
        with open(path, "rb") as file:
            lines = [file.readline(), file.readline()]
            file.seek(max(0, path.stat().st_size - 4096))
            lines += file.read().split(b"\n")
        created = datetime.fromtimestamp(path.stat().st_mtime).isoformat(timespec="seconds")
    except OSError:
        return None
    header, times = {}, []
    for line in lines:
        try:
            data = json.loads(line)
            if "header" in data:
                header = dict(data["header"])
            else:
                times.append(float(data["t"]))
        except (ValueError, KeyError, TypeError):
            continue  # the block at the end starts in the middle of a line
    if not times:
        return None
    return {"scenario": header.get("scenario"), "version": header.get("version"),
            "created": header.get("created") or created, "duration": max(times) - min(times)}


def load(path):
    """Recorded packets sorted by time. Incomplete lines are skipped."""
    packets = []
    with open(path, encoding="utf-8") as file:
        for line in file:
            try:
                packet = json.loads(line)
                packets.append((float(packet["t"]), packet))
            except (ValueError, KeyError, TypeError):
                continue  # the last line is cut when the recording was interrupted
    if not packets:
        raise ValueError(f"No telemetry in {path}")
    packets.sort(key=lambda item: item[0])
    start = packets[0][0]
    return [{**packet, "t": t - start} for t, packet in packets]


class Player:
    """A recording with a play position. `clock` is replaceable for tests."""

    def __init__(self, packets, clock=time.monotonic):
        self.packets = packets
        self.times = [p["t"] for p in packets]
        self.duration = self.times[-1]
        self.ids = sorted({p["id"] for p in packets})
        self.clock = clock
        self.speed = 1.0
        self.playing = True
        self._position = 0.0
        self._since = clock()

    @property
    def position(self):
        if not self.playing:
            return self._position
        return min(self.duration, self._position + (self.clock() - self._since) * self.speed)

    def control(self, playing=None, position=None, speed=None):
        current = self.position if position is None else position
        self._position = min(max(float(current), 0.0), self.duration)
        self._since = self.clock()
        if speed is not None:
            self.speed = min(max(float(speed), 0.1), 20.0)
        if playing is not None:
            self.playing = bool(playing)

    def current(self):
        """(age, packet) of the newest packet of each aircraft."""
        now, found = self.position, {}
        for i in range(bisect_right(self.times, now) - 1, -1, -1):
            packet = self.packets[i]
            found.setdefault(packet["id"], (now - packet["t"], packet))
            if len(found) == len(self.ids):
                break
        return list(found.values())

    def history(self, seconds, step=0.2):
        """Thinned packets of the last `seconds` before the play position."""
        now, last, result = self.position, {}, []
        for i in range(bisect_right(self.times, now - seconds), bisect_right(self.times, now)):
            packet = self.packets[i]
            if packet["t"] - last.get(packet["id"], -step) >= step - 1e-6:
                last[packet["id"]] = packet["t"]
                result.append(packet)
        return result
