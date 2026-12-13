"""Turns a recorded flight into a CSV table and figures.

python plot_flight.py ../recordings/flight_....jsonl [output folder]

For a flight with --follow it also prints how long each MIUS steered by the
estimate and how long it fell back to the true position (the "guidance" field).
"""
import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

import replay

COLORS = ["#257de0", "#f47230", "#00b894"]  # MIUS 1, 2, 3
TARGET_COLOR = "#191919"
FIELDS = ["t", "id", "model", "x", "y", "z", "latitude", "longitude", "altitude",
          "speed_kmh", "heading", "pitch", "roll", "yaw_rate"]


def write_csv(packets, path):
    with open(path, "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, FIELDS, extrasaction="ignore")
        writer.writeheader()
        for p in packets:
            x, y, z = p["position"]
            writer.writerow({**p, "x": x, "y": y, "z": z})


def series(packets):
    """Aircraft id -> its packets, allies first."""
    result = {}
    for p in sorted(packets, key=lambda p: (p["side"], p["id"], p["t"])):
        result.setdefault(p["id"], []).append(p)
    return result


def style(aircraft):
    """Colour belongs to the aircraft number; the target is also dashed."""
    number = int("".join(c for c in aircraft["id"] if c.isdigit()))
    name = f"{aircraft['model']} {number}"
    if aircraft["side"] == "target":
        return {"color": TARGET_COLOR, "linestyle": "--", "label": name}
    return {"color": COLORS[(number - 1) % len(COLORS)], "label": name}


def new_axes(size, xlabel, ylabel):
    figure, axes = plt.subplots(figsize=size, layout="constrained")
    axes.set(xlabel=xlabel, ylabel=ylabel)
    axes.spines[["top", "right"]].set_visible(False)
    axes.grid(color="#e5e5e5", linewidth=0.8)
    axes.set_axisbelow(True)
    return figure, axes


def save(figure, axes, path):
    axes.legend(frameon=False, loc="upper center", bbox_to_anchor=(0.5, 1.12), ncols=4)
    figure.savefig(path, dpi=200)
    plt.close(figure)


def write_figures(packets, folder):
    flights = series(packets)
    figure, axes = new_axes((6, 6), "East (km)", "North (km)")
    for flight in flights.values():
        x = [p["position"][0] / 1000 for p in flight]
        z = [p["position"][2] / 1000 for p in flight]
        line = style(flight[0])
        axes.plot(x, z, linewidth=1.8, **line)
        axes.plot(x[0], z[0], "o", color=line["color"], markersize=6)
    axes.set_aspect("equal", adjustable="datalim")
    save(figure, axes, folder / "route.png")

    for name, label in (("altitude", "Altitude (m)"), ("speed_kmh", "Speed (km/h)")):
        figure, axes = new_axes((8, 3.6), "Time (s)", label)
        for flight in flights.values():
            axes.plot([p["t"] for p in flight], [p[name] for p in flight], linewidth=1.8, **style(flight[0]))
        save(figure, axes, folder / f"{name.split('_')[0]}.png")


def guidance_summary(packets):
    """Aircraft id -> {"estimate": s, "truth": s, "switches": n} from the "guidance" field.

    The time between two packets counts for the guidance of the first one.
    """
    result = {}
    for name, flight in series(packets).items():
        flight = sorted((p for p in flight if "guidance" in p), key=lambda p: p["sim_time"])
        if not flight:
            continue
        found = {"estimate": 0.0, "truth": 0.0, "switches": 0}
        for a, b in zip(flight, flight[1:]):
            found[a["guidance"]] = found.get(a["guidance"], 0.0) + b["sim_time"] - a["sim_time"]
            found["switches"] += a["guidance"] != b["guidance"]
        result[name] = found
    return result


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    source = Path(sys.argv[1])
    folder = Path(sys.argv[2]) if len(sys.argv) == 3 else source.with_suffix("")
    folder.mkdir(parents=True, exist_ok=True)
    packets = replay.load(source)
    write_csv(packets, folder / "flight.csv")
    write_figures(packets, folder)
    for name, found in guidance_summary(packets).items():
        total = found["estimate"] + found["truth"]
        share = 100 * found["estimate"] / total if total else 0
        print(f"{name}: estimate {found['estimate']:.0f} s ({share:.0f}%), true position {found['truth']:.0f} s, "
              f"{found['switches']} switches")
    print("Written to", folder.resolve())


if __name__ == "__main__":
    main()
