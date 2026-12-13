import json

import pytest
from test_replay import packet

import replay
import server


@pytest.fixture
def client(monkeypatch):
    monkeypatch.setattr(server, "aircraft", {})
    monkeypatch.setattr(server, "player", None)
    monkeypatch.setattr(server, "recording", None)
    monkeypatch.setattr(server, "live", True)
    return server.app.test_client()


def test_live_state(client):
    server.store(packet(0, "ennemy_1", "target"))
    server.store(packet(0))
    data = client.get("/api/state").get_json()
    assert [a["id"] for a in data["aircraft"]] == ["ally_1", "ennemy_1"]
    assert all(a["online"] for a in data["aircraft"])
    assert data["replay"] is None
    assert client.post("/api/replay", json={"playing": False}).status_code == 409


def test_silent_aircraft_is_lost(client):
    server.store(packet(0))
    arrival, data = server.aircraft["ally_1"]
    server.aircraft["ally_1"] = (arrival - 10, data)
    assert client.get("/api/state").get_json()["aircraft"][0]["online"] is False


def test_replay_control(client, monkeypatch):
    monkeypatch.setattr(server, "player", replay.Player([packet(t) for t in range(11)]))
    assert client.post("/api/replay", json={"playing": False, "position": 4}).status_code == 200
    data = client.get("/api/state").get_json()
    assert data["time"] == 4 and data["replay"]["playing"] is False
    assert client.post("/api/replay", json={"speed": "fast"}).status_code == 400


def test_page_loads(client):
    assert client.get("/").status_code == 200


def test_list_and_open_recordings(client, monkeypatch, tmp_path):
    folder = tmp_path / "recordings"
    (folder / "batch").mkdir(parents=True)
    monkeypatch.setattr(server, "RECORDINGS", folder)
    flight = replay.header_line("air_turns") + "".join(json.dumps(packet(t)) + "\n" for t in range(5))
    (folder / "batch" / "air_turns.jsonl").write_text(flight)
    (folder / "empty.jsonl").write_text("")
    (tmp_path / "outside.jsonl").write_text(flight)

    found = client.get("/api/recordings").get_json()
    assert [(r["file"], r["scenario"], r["duration"]) for r in found] == [("batch/air_turns.jsonl", "air_turns", 4)]
    assert client.post("/api/open", json={"file": "../outside.jsonl"}).status_code == 404
    assert client.post("/api/open", json={"file": "empty.jsonl"}).status_code == 400
    assert client.get("/api/state").get_json()["replay"] is None

    assert client.post("/api/open", json={"file": "batch/air_turns.jsonl"}).status_code == 200
    assert client.get("/api/state").get_json()["replay"]["file"] == "batch/air_turns.jsonl"
    assert client.post("/api/open", json={"file": None}).status_code == 200
    assert client.get("/api/state").get_json()["replay"] is None


def test_no_live_view_to_return_to(client, monkeypatch):
    monkeypatch.setattr(server, "live", False)
    assert client.post("/api/open", json={"file": None}).status_code == 409
