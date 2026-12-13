import json

import pytest

import replay


def packet(t, name="ally_1", side="ally"):
    return {"t": t, "id": name, "side": side, "model": "Miuss", "position": [t, 100, 2 * t],
            "latitude": 0, "longitude": 0, "altitude": 100, "speed_kmh": 500,
            "heading": 0, "pitch": 0, "roll": 0, "yaw_rate": 0}


class Clock:
    now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture
def clock():
    return Clock()


@pytest.fixture
def player(clock):
    packets = [packet(i / 10, name) for i in range(101) for name in ("ally_1", "ennemy_1")]
    return replay.Player(packets, clock)


def test_load_sorts_rebases_time_and_skips_cut_lines(tmp_path):
    path = tmp_path / "flight.jsonl"
    path.write_text(json.dumps(packet(6)) + "\n" + json.dumps(packet(5)) + '\n{"t": 7, "id"')
    assert [p["t"] for p in replay.load(path)] == [0, 1]


def test_load_rejects_empty_file(tmp_path):
    path = tmp_path / "flight.jsonl"
    path.write_text("")
    with pytest.raises(ValueError):
        replay.load(path)


def test_play_pause_seek_and_speed(player, clock):
    clock.now = 2
    assert player.position == 2
    player.control(playing=False)
    clock.now = 5
    assert player.position == 2
    player.control(playing=True, speed=2)
    clock.now = 6
    assert player.position == 4
    player.control(position=99)
    assert player.position == player.duration == 10


def test_current_and_history(player):
    player.control(playing=False, position=5)
    assert {p["id"]: p["t"] for _, p in player.current()} == {"ally_1": 5, "ennemy_1": 5}
    times = [p["t"] for p in player.history(2) if p["id"] == "ally_1"]
    assert times[0] >= 3 and times[-1] <= 5 and len(times) == 10


def test_summary_reads_header_and_duration(tmp_path):
    path = tmp_path / "flight.jsonl"
    path.write_text(replay.header_line("air_turns") + "".join(json.dumps(packet(t)) + "\n" for t in range(200)) + '{"t": 2')
    info = replay.summary(path)
    assert info["scenario"] == "air_turns" and info["duration"] == 199 and info["created"]
    assert len(replay.load(path)) == 200


def test_summary_of_old_and_empty_recordings(tmp_path):
    path = tmp_path / "flight.jsonl"
    path.write_text(json.dumps(packet(0)) + "\n" + json.dumps(packet(3)) + "\n")
    info = replay.summary(path)
    assert info["scenario"] is None and info["duration"] == 3 and info["created"]
    path.write_text(replay.header_line())
    assert replay.summary(path) is None
