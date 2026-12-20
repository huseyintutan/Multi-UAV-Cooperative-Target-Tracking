from itertools import islice

import numpy as np
import pytest

import evaluate
import evader
import scenario


@pytest.mark.parametrize("profile", [None, {}, {"mode": "unknown", "seed": 5},
                                     {"mode": "weave", "seed": True}])
def test_invalid_profile(profile):
    with pytest.raises(ValueError, match="maneuver"):
        scenario.check(dict(scenario.load("air_straight"), maneuver=profile))


def test_profile_conflicts_with_script():
    with pytest.raises(ValueError, match="one initial"):
        scenario.check(dict(scenario.load("air_turns"), maneuver={"mode": "weave", "seed": 1}))


def test_seeded_weave():
    def commands(seed):
        base = scenario.load("air_random")["route"][0]
        return list(islice(evader.steps(base, {"mode": "weave", "seed": seed}, None), 21))

    steps = commands(7)
    assert commands(7) == steps != commands(8)
    turns = [s for s in steps[1:] if "heading" in s]
    assert all((a["heading"] > 180) != (b["heading"] > 180) for a, b in zip(turns, turns[1:]))
    assert len({s["altitude"] for s in turns}) > 1
    assert len({s["speed_kmh"] for s in turns}) > 1


def test_reaction_uses_current_scene():
    data = scenario.load("air_reactive")
    allies = [(0, 220, -7000)]
    route = evader.steps(data["route"][0], data["maneuver"], lambda: ((0, 220, 0), allies))
    next(route)
    assert 10 <= next(route)["time"] <= 18
    allies.append((100, 220, 0))
    command = next(route)
    assert command["heading"] in (0, 180)
    assert command["altitude"] == 200
    assert command["speed_kmh"] == 900


def test_compare_pairs_times_per_seed(monkeypatch):
    def run(packets, config, seed, use_range, model, **kwargs):
        times = [1, 2] if model == "cv" else [2, 3]
        return {m: np.array([[t, 0, 0] for t in times]) for m in evaluate.METHODS}, times

    monkeypatch.setattr(evaluate, "one_run", run)
    rows = list(evaluate.compare_models([], {}, 2))
    assert len(rows) == 12
    assert all(row[3:6] == [2, 2, 2.0] for row in rows)
