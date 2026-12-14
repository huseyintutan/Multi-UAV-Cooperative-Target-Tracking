import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import run_batch


def simulator(code, text):
    def run(command, **_):
        Path(command[command.index("headless") + 1]).write_text(text)
        return SimpleNamespace(returncode=code)
    return run


def test_complete_flight_is_kept(tmp_path, monkeypatch):
    monkeypatch.setattr(subprocess, "run", simulator(0, json.dumps({"t": 0}) + "\n"))
    assert run_batch.fly("air_turns", 5, tmp_path) is None
    assert [p.name for p in tmp_path.iterdir()] == ["air_turns.jsonl"]


def test_failed_flight_is_not_a_recording(tmp_path, monkeypatch):
    monkeypatch.setattr(subprocess, "run", simulator(1, "half"))
    assert "code 1" in run_batch.fly("air_turns", 5, tmp_path)
    assert not list(tmp_path.glob("*.jsonl"))
    assert (tmp_path / "air_turns.log").is_file()


def test_monte_carlo_flights_get_their_own_name(tmp_path, monkeypatch):
    monkeypatch.setattr(subprocess, "run", simulator(0, "x"))
    assert run_batch.fly("air_turns", 5, tmp_path, ["sixdof", "run", "2"], "air_turns_002") is None
    assert [p.name for p in tmp_path.iterdir()] == ["air_turns_002.jsonl"]
