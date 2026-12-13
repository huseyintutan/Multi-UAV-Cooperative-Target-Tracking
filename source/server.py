"""Telemetry dashboard.

python server.py                          live view, records to ../recordings/
python server.py --scenario NAME          same, NAME is written into the recording
python server.py --no-record              live view only
python server.py --replay FILE.jsonl      plays a recorded flight back
Recordings can also be opened from the list in the dashboard.
"""
import argparse
import json
import logging
import socket
import threading
import time
from datetime import datetime
from pathlib import Path

from flask import Flask, jsonify, render_template, request

import replay
from telemetry import HOST, PORT

WEB_PORT = 8181
STALE_AFTER = 2.0  # s without a packet before an aircraft is shown as lost
RECORDINGS = Path(__file__).resolve().parent.parent / "recordings"

app = Flask(__name__)
lock = threading.Lock()
aircraft = {}  # id -> (arrival time, packet)
player = None  # replay.Player in replay mode
recording = None  # name of the recording that is played
live = False  # telemetry is being received


def store(packet):
    with lock:
        aircraft[packet["id"]] = (time.monotonic(), packet)


def listen(record, scenario=None):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((HOST, PORT))
    output = None
    start = None
    while True:
        try:
            packet = json.loads(sock.recv(65535))
            store(packet)
        except (ValueError, KeyError, TypeError, OSError) as error:
            print("Bad packet ignored:", error)
            continue
        if record:
            if output is None:
                RECORDINGS.mkdir(exist_ok=True)
                path = RECORDINGS / datetime.now().strftime("flight_%Y%m%d_%H%M%S.jsonl")
                output = open(path, "w", encoding="utf-8", buffering=1)
                output.write(replay.header_line(scenario))
                start = time.monotonic()
                print("Recording to", path)
            output.write(json.dumps({"t": round(time.monotonic() - start, 4), **packet}) + "\n")


@app.route("/")
def index():
    return render_template("dashboard.html")


@app.route("/api/state")
def state():
    with lock:
        opened, name = player, recording
    if opened:
        now, found = opened.position, opened.current()
        replay_info = {"position": now, "duration": opened.duration, "speed": opened.speed,
                       "playing": opened.playing, "file": name}
    else:
        now, replay_info = time.monotonic(), None
        with lock:
            found = [(now - arrival, packet) for arrival, packet in aircraft.values()]
    result = [{**packet, "age": age, "online": age < STALE_AFTER} for age, packet in found]
    return jsonify({"time": now, "replay": replay_info, "live": live,
                    "aircraft": sorted(result, key=lambda a: (a["side"], a["id"]))})


@app.route("/api/history")
def get_history():
    """The minute before the play position, so charts are full after a jump."""
    opened = player
    return jsonify(opened.history(60) if opened else [])


@app.route("/api/recordings")
def list_recordings():
    """Newest first. `file` is the path inside the recordings folder."""
    found = []
    for path in RECORDINGS.rglob("*.jsonl"):
        info = replay.summary(path)
        if info:
            found.append({"file": path.relative_to(RECORDINGS).as_posix(), **info})
    return jsonify(sorted(found, key=lambda r: (r["created"], r["file"]), reverse=True))


@app.route("/api/open", methods=["POST"])
def open_recording():
    """{"file": name} plays a recording, {"file": null} returns to the live view."""
    global player, recording
    name = request.get_json().get("file")
    if name is None:
        if not live:
            return jsonify({"error": "started without live view"}), 409
        opened = None
    else:
        # Only files from the list, so a name cannot lead out of the folder
        path = next((p for p in RECORDINGS.rglob("*.jsonl") if p.relative_to(RECORDINGS).as_posix() == name), None)
        if path is None:
            return jsonify({"error": "no such recording"}), 404
        try:
            opened = replay.Player(replay.load(path))
        except (OSError, ValueError):
            return jsonify({"error": "recording cannot be read"}), 400
    with lock:
        player, recording = opened, name
    return jsonify({"file": name})


@app.route("/api/replay", methods=["POST"])
def control_replay():
    opened = player
    if not opened:
        return jsonify({"error": "not in replay mode"}), 409
    options = request.get_json()
    try:
        opened.control(**{k: options[k] for k in ("playing", "position", "speed") if k in options})
    except (TypeError, ValueError):
        return jsonify({"error": "bad value"}), 400
    return jsonify({"position": opened.position})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--replay", metavar="FILE")
    parser.add_argument("--scenario")
    parser.add_argument("--no-record", action="store_true")
    options = parser.parse_args()
    if options.replay:
        player, recording = replay.Player(replay.load(options.replay)), Path(options.replay).name
    else:
        live = True
        threading.Thread(target=listen, args=(not options.no_record, options.scenario), daemon=True).start()
    logging.getLogger("werkzeug").setLevel(logging.ERROR)  # no line per request
    print(f"Dashboard: http://127.0.0.1:{WEB_PORT}")
    app.run(host="127.0.0.1", port=WEB_PORT)
