"""How well the MIUS followed the target in recorded flights.

python pursuit_report.py ../recordings/batch_....          every recording of a folder
python pursuit_report.py flight1.jsonl flight2.jsonl

seen      part of the time a MIUS has the target in its field of view and range, average of the aircraft
all seen  part of the time all of them have it
blind     part of the time none of them has it
distance  median distance to the target, m
nearest   smallest distance to the target and between two MIUS, m (the first 5 s do not count)
error     median and 95th percentile of the live estimate's position error, m
"""
import sys
from pathlib import Path

import numpy as np

import replay
import sensors

STEP = 0.1  # s
SETTLE = 5.0  # s
COLUMNS = ("seen", "all_seen", "blind", "distance", "nearest_target", "nearest_ally", "error", "error_95")


def score(packets, config=None):
    """Dict with COLUMNS, or None without a target and an ally."""
    config = config or sensors.load_config()
    tracks = sensors.tracks(packets)
    target = next((t for t in tracks.values() if t["side"] == "target"), None)
    allies = [t for _, t in sorted(tracks.items()) if t["side"] == "ally"]
    if target is None or not allies:
        return None
    start = max(t["t"][0] for t in (target, *allies))
    end = min(t["t"][-1] for t in (target, *allies))
    times = np.arange(start, end, STEP)
    if len(times) <= SETTLE / STEP:
        return None

    def at(track):
        return np.stack([np.interp(times, track["t"], track["position"][:, i]) for i in range(3)], axis=1)

    goal, places, distances, seen = at(target), [], [], []
    reach = max(config[s]["range_m"] for s in ("ir", "eo"))
    cone = max(config[s]["fov_half_angle_deg"] for s in ("ir", "eo"))
    for ally in allies:
        place = at(ally)
        heading = np.interp(times, ally["t"], np.unwrap(ally["heading"]))
        pitch = np.interp(times, ally["t"], ally["pitch"])
        line = goal - place
        distance = np.linalg.norm(line, axis=1)
        nose = sensors.direction(heading, pitch).T
        off = np.degrees(np.arccos(np.clip((nose * line).sum(axis=1) / np.maximum(distance, 1e-6), -1, 1)))
        places.append(place)
        distances.append(distance)
        seen.append((off < cone) & (distance < reach))
    seen, late = np.array(seen), times > times[0] + SETTLE
    apart = [np.linalg.norm(a - b, axis=1)[late].min() for i, a in enumerate(places) for b in places[:i]]
    errors = [p["estimate"]["error"] for p in packets if "estimate" in p]
    return {"seen": seen.mean(), "all_seen": seen.all(axis=0).mean(), "blind": (~seen.any(axis=0)).mean(),
            "distance": np.median(distances), "nearest_target": np.array(distances)[:, late].min(),
            "nearest_ally": min(apart, default=np.nan),
            "error": np.median(errors) if errors else np.nan,
            "error_95": np.percentile(errors, 95) if errors else np.nan}


def line(name, found):
    return (f"{name:28}{100 * found['seen']:6.0f}%{100 * found['all_seen']:9.0f}%{100 * found['blind']:7.1f}%"
            f"{found['distance']:10.0f}{found['nearest_target']:9.0f}{found['nearest_ally']:6.0f}"
            f"{found['error']:8.1f}{found['error_95']:8.1f}")


def report(files):
    """Text with one line per flight and, for several of them, the mean and the worst values."""
    rows = []
    for path in files:
        found = score(replay.load(path))
        if found is not None:
            rows.append((Path(path).stem, found))
    if not rows:
        return "No flight with a target and a MIUS"
    text = [f"{'':28}{'seen':>7}{'all seen':>10}{'blind':>8}{'distance':>10}{'nearest':>15}{'error':>8}{'95 %':>8}"]
    text += [line(*row) for row in rows]
    if len(rows) > 1:
        values = {c: np.array([found[c] for _, found in rows]) for c in COLUMNS}
        low = ("seen", "all_seen", "nearest_target", "nearest_ally")
        text.append(line("mean", {c: np.nanmean(v) for c, v in values.items()}))
        text.append(line("worst", {c: np.nanmin(v) if c in low else np.nanmax(v) for c, v in values.items()}))
    return "\n".join(text)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    files = []
    for name in sys.argv[1:]:
        path = Path(name)
        files += sorted(path.glob("*.jsonl")) if path.is_dir() else [path]
    print(report(files))


if __name__ == "__main__":
    main()
