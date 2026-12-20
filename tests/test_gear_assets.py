import json
from pathlib import Path

import pytest


@pytest.mark.parametrize("asset", [
    "eurofighter/eurofighter_anim", "f16/F16_rigged", "mius/miuss",
    "rafale/rafale_rigged", "tfx/TFX",
])
def test_gear_has_scene_and_node_tracks(asset):
    path = Path(__file__).resolve().parents[1] / "source/assets/machines" / (asset + ".scn")
    data = json.loads(path.read_bytes())
    tracks = {track["idx"] for track in data["anims"]}
    gear = [a for a in data["scene_anims"] if a["name"].startswith("gear_")]
    assert len(gear) == 2
    for motion in gear:
        assert motion["anim"] in tracks
        assert motion["node_anims"]
        assert all(node["anim"] in tracks for node in motion["node_anims"])
