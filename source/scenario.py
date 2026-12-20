"""Scenario files: how the aircraft start and what the target flies.

{
  "start": "carrier"                       take off from the carriers, or
  "start": {"target": STATE, "allies": [STATE, ...]}      start in the air
  "route": [{"time": 0, "heading": 360, "altitude": 600, "speed_kmh": 900}, ...]
}
STATE is {"position": [east, altitude, north], "heading": 0, "speed_kmh": 800}.
Metres, degrees (0 = north, 90 = east) and km/h. A route step may leave out
values that stay the same. Its time counts from the start in the air, or from
the end of the climb after a carrier take-off.
Optional "maneuver": {"mode": "weave" or "reactive", "seed": 42}.
The single initial route step sets the centre of the maneuver profile.
"""
import json
from pathlib import Path

FOLDER = Path(__file__).resolve().parent / "scenarios"
DEFAULT = "carrier_takeoff"
SAFE_DISTANCE = 40000  # m from the origin, the simulator turns aircraft back beyond it
ROUTE_VALUES = ("heading", "altitude", "speed_kmh")


def names():
    return sorted(path.stem for path in FOLDER.glob("*.json"))


def number(value, what, low=None, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{what} must be a number")
    if (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(f"{what} is {value}, allowed is {low} to {high}")


def check_state(state, what):
    position = state.get("position")
    if not isinstance(position, list) or len(position) != 3:
        raise ValueError(f"{what}: position must be [east, altitude, north]")
    for value, axis, low, high in zip(position, ("east", "altitude", "north"),
                                      (-SAFE_DISTANCE, 200, -SAFE_DISTANCE), (SAFE_DISTANCE, 8000, SAFE_DISTANCE)):
        number(value, f"{what}: {axis}", low, high)
    number(state.get("heading"), f"{what}: heading", 0, 360)
    number(state.get("speed_kmh"), f"{what}: speed_kmh", 300, 2000)


def check(data):
    """Raises ValueError with a readable message when the scenario is wrong."""
    start = data.get("start")
    if start != "carrier":
        if not isinstance(start, dict) or "target" not in start or not isinstance(start.get("allies"), list):
            raise ValueError('start must be "carrier" or contain target and allies')
        check_state(start["target"], "target")
        for i, ally in enumerate(start["allies"]):
            check_state(ally, f"ally {i + 1}")
    route = data.get("route")
    if not isinstance(route, list) or not route:
        raise ValueError("route needs at least one step")
    last = 0
    for i, step in enumerate(route):
        what = f"route step {i + 1}"
        number(step.get("time"), f"{what}: time")
        if (i == 0 and step["time"] != 0) or step["time"] < last:
            raise ValueError(f"{what}: times must start at 0 and increase")
        last = step["time"]
        unknown = set(step) - {"time", *ROUTE_VALUES}
        if unknown:
            raise ValueError(f"{what}: unknown value {', '.join(sorted(unknown))}")
        if i == 0 and not all(value in step for value in ROUTE_VALUES):
            raise ValueError(f"{what}: needs heading, altitude and speed_kmh")
        for value, (low, high) in zip(ROUTE_VALUES, ((0, 360), (200, 8000), (300, 2000))):
            if value in step:
                number(step[value], f"{what}: {value}", low, high)
    if "maneuver" in data:
        profile = data["maneuver"]
        if (not isinstance(profile, dict) or set(profile) != {"mode", "seed"}
                or profile["mode"] not in ("weave", "reactive") or type(profile["seed"]) is not int):
            raise ValueError("maneuver needs a mode (weave or reactive) and an integer seed")
        if len(route) != 1:
            raise ValueError("maneuver needs exactly one initial route step")
    return data


def load(name):
    path = FOLDER / f"{name}.json"
    if not path.is_file():
        raise ValueError(f"No scenario '{name}'. Available: {', '.join(names())}")
    try:
        return check(json.loads(path.read_text(encoding="utf-8")))
    except ValueError as error:
        raise ValueError(f"{path.name}: {error}") from None
