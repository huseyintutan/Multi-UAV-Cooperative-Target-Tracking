import flight


def test_wait_counts_simulation_steps():
    assert len(list(flight.wait(2, 1 / 60))) == 120


def test_monte_carlo_starts_differ_but_can_be_repeated():
    start = {"target": {}, "allies": [{"position": [0, 1500, -4000], "heading": 0, "speed_kmh": 800}] * 3}
    first, again, other = (flight.disperse(start, run)["allies"] for run in (1, 1, 2))
    assert first == again != other
    assert first[0] != first[1] and start["allies"][0]["position"] == [0, 1500, -4000]
