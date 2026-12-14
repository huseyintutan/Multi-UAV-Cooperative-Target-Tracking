import numpy as np
import pytest

import pursuit_report


def flight(heading):
    """Two MIUS 1000 m behind the target and 400 m apart, flying north with it. The second has another heading."""
    packets = []
    for t in np.arange(0, 20, 0.1):
        rows = (("ally_1", "ally", -200, -1000, 0), ("ally_2", "ally", 200, -1000, heading),
                ("ennemy_1", "target", 0, 0, 0))
        for name, side, x, z, nose in rows:
            packets.append({"id": name, "side": side, "t": t, "sim_time": t, "position": [x, 1000, z + 200 * t],
                            "heading": nose, "pitch": 0})
        packets[-1]["estimate"] = {"error": 5.0}
    return packets


def test_everybody_sees_the_target():
    found = pursuit_report.score(flight(0))
    assert found["seen"] == found["all_seen"] == 1 and found["blind"] == 0
    assert found["distance"] == pytest.approx(np.hypot(1000, 200)) and found["nearest_ally"] == pytest.approx(400)
    assert found["error"] == 5


def test_one_looks_away():
    found = pursuit_report.score(flight(120))
    assert found["seen"] == 0.5 and found["all_seen"] == 0 and found["blind"] == 0


def test_no_target():
    assert pursuit_report.score([p for p in flight(0) if p["side"] == "ally"]) is None
