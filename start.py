"""Starts the simulator, the dashboard and the flight script together.

python start.py                 everything
python start.py --no-flight     aircraft stay on the carriers
python start.py --scenario NAME a flight from source/scenarios, the same every time
python start.py --repeatable    short for --scenario carrier_takeoff
python start.py --no-browser    do not open the dashboard
python start.py --follow        the MIUS steer by the estimate, not by the true position
python start.py --passive       no rangefinder, angles only
python start.py --split         all four aircraft on the screen (F4 switches it)
python start.py --six-dof       flight with forces, moments, engine and fuel instead of the simple physics
python start.py --weather light also wind and turbulence: light, moderate or severe (with --six-dof)
Closing the simulator window stops the rest.
"""
import argparse
import json
import subprocess
import sys
import time
import urllib.request
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "source"))
import environment
import scenario

URL = "http://127.0.0.1:8181"


def get_state():
    """Dashboard state, or None while the server is not answering."""
    try:
        with urllib.request.urlopen(URL + "/api/state", timeout=1) as response:
            return json.load(response)
    except (OSError, ValueError):
        return None


def wait_for(condition, process, timeout):
    """True when condition() holds, False on timeout or if the process ended."""
    end = time.monotonic() + timeout
    while time.monotonic() < end and process.poll() is None:
        if condition():
            return True
        time.sleep(0.5)
    return False


def mission_started():
    state = get_state()
    return bool(state) and any(a["side"] == "target" and a["online"] for a in state["aircraft"])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-flight", action="store_true")
    parser.add_argument("--scenario", choices=scenario.names())
    parser.add_argument("--repeatable", action="store_const", dest="scenario", const=scenario.DEFAULT)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--follow", action="store_true")
    parser.add_argument("--passive", action="store_true")
    parser.add_argument("--split", action="store_true")
    parser.add_argument("--six-dof", action="store_true")
    parser.add_argument("--weather", choices=environment.WEATHER, help="needs --six-dof")
    options = parser.parse_args()
    if options.weather and not options.six_dof:
        parser.error("--weather needs --six-dof")
    if options.scenario:
        if options.no_flight:
            parser.error("a scenario always flies, it cannot be used with --no-flight")
        try:
            scenario.load(options.scenario)  # report mistakes before the simulator starts
        except ValueError as error:
            sys.exit(f"Scenario error: {error}")

    if get_state() is not None:
        sys.exit(f"A dashboard server is already running on {URL}. Close it first.")

    processes = []

    def run(script, folder, *args):
        process = subprocess.Popen([sys.executable, script, *args], cwd=ROOT / folder)
        processes.append(process)
        return process

    try:
        server = run("server.py", "source", *(["--scenario", options.scenario] if options.scenario else []))
        if not wait_for(lambda: get_state() is not None, server, 20):
            sys.exit("The dashboard server did not start, see the message above.")
        simulator = run("main.py", "source", "autostart", *(["scenario", options.scenario] if options.scenario else []),
                        *(word for word in ("follow", "passive", "split") if getattr(options, word)),
                        *(["sixdof", "weather", options.weather or "calm"] if options.six_dof else []))
        print("Starting the simulator. The first start compiles the assets and can take minutes.")
        if not wait_for(mission_started, simulator, 1800):
            sys.exit("The simulator did not reach the mission, see the message above.")
        if not options.no_browser:
            webbrowser.open(URL)
        # A scenario is flown by the simulator itself (source/flight.py)
        if not options.no_flight and not options.scenario:
            run("client_sample.py", "network_client_example")
        code = simulator.wait()
        if code:
            print(f"The simulator stopped with exit code {code & 0xFFFFFFFF:#x}.")
    except KeyboardInterrupt:
        pass
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    main()
