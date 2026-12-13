import csv

from test_replay import packet

import plot_flight


def test_export(tmp_path):
    packets = [packet(t, n, s) for t in range(5) for n, s in (("ally_1", "ally"), ("ennemy_1", "target"))]
    plot_flight.write_csv(packets, tmp_path / "flight.csv")
    plot_flight.write_figures(packets, tmp_path)
    with open(tmp_path / "flight.csv", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == 10 and rows[2]["x"] == "1" and rows[2]["z"] == "2"
    assert {p.name for p in tmp_path.glob("*.png")} == {"route.png", "altitude.png", "speed.png"}


def test_guidance_summary():
    packets = [{"id": "ally_1", "side": "ally", "t": t, "sim_time": t, "guidance": g}
               for t, g in [(0, "truth"), (1, "truth"), (2, "estimate"), (5, "estimate"), (6, "truth"), (7, "truth")]]
    packets.append({"id": "ennemy_1", "side": "target", "t": 0, "sim_time": 0})
    assert plot_flight.guidance_summary(packets) == {"ally_1": {"estimate": 4.0, "truth": 3.0, "switches": 2}}
