# Multi-UAV Cooperative Target Tracking

## Overview
A sophisticated simulation environment for cooperative target tracking using multiple Unmanned Aerial Vehicles (UAVs). This project was developed as a graduation thesis at Istanbul Technical University's Aeronautical Engineering Department (UCK4901-UCK4902).

> Built using [Dogfight Sandbox](https://github.com/harfang3d/dogfight-sandbox-hg2)

![Dashboard Overview](img/dashboard.png)

## Project Description
The goal is to improve target tracking accuracy by combining data from three
fixed-wing UAVs (MIUS) that follow one aircraft (TF-X).

## Status
| Part | State |
|---|---|
| Simulation with 3 MIUS and 1 TF-X | Working |
| Telemetry, dashboard, recording, replay, figures | Working |
| Sensor models (EO/IR, laser rangefinder, GPS with drifting bias) | Working, live and on recordings |
| Filter (`source/ekf_module.py`): IMM of constant velocity and coordinated turn, GPS bias as consider states | Same |
| Fusion between UAVs (CI, central filter with angles only) | Same |
| Following the estimate (`--follow`) | Working; by default the UAVs use the true position |

Open work is listed in [TODO.md](TODO.md).

## Quick Start
Python 3 and a graphics card with OpenGL are required. Tested on Windows with Python 3.12.

```bash
git clone https://github.com/huseyintutan/Multi-UAV-Cooperative-Target-Tracking
cd Multi-UAV-Cooperative-Target-Tracking
pip install -r source/requirements.txt
python start.py
```

On Windows you can run `0-install-requirements.bat` and then `1-start.bat` instead.
The first start compiles the assets and can take minutes. `start.py` then opens the
simulator and the dashboard (http://127.0.0.1:8181) and flies the aircraft.
Closing the simulator window stops everything.

### Tracking
The allies measure the target with simulated sensors while the flight runs. The
dashboard shows the measurements, the estimate and its error.

```bash
python start.py --follow       # the UAVs steer by the estimate
python start.py --passive      # no rangefinder, angles only
```

Until there is a usable estimate, `--follow` falls back to the true position.
With `--follow` each UAV also uses its own GPS position, not the true one.
`run_batch.py` takes the same two options.

### Scenarios
```bash
python start.py --scenario air_turns
```

| Scenario | Flight |
|---|---|
| `carrier_takeoff` | Take-off from the carriers, then straight (same as `--repeatable`) |
| `air_straight` | Starts in the air, the target flies straight |
| `air_turns` | Starts in the air, the target turns, climbs and slows down |

A scenario flies the same way every time: fixed time step and fixed random seed.
To record many flights without a window, faster than real time:

```bash
python run_batch.py                              # all scenarios, 120 s each
python run_batch.py air_turns --duration 300     # one scenario, longer
```

Recordings go to `recordings/batch_<time>/` and work with the replay and
`plot_flight.py`. A graphics card and a desktop session are still needed.

To make your own, copy a file in `source/scenarios/`; the format is described in
`source/scenario.py`. Compare recordings by `sim_time`, because `t` is the arrival
time. Switching aircraft or taking control during the flight can change it.

| Key | Action |
|---|---|
| F2 | Next camera view |
| F3 | Next aircraft |
| F4 | All four aircraft at once, or back to one (`python start.py --split` starts with it) |
| F10 | Hide or show the HUD |
| Esc | Quit |

## Without the Simulator
A recorded flight is included. From `source/`:

```bash
python server.py --replay ../docs/sample_flight.jsonl      # play it in the dashboard
python plot_flight.py ../docs/sample_flight.jsonl ../out   # CSV table and figures
```

Your own flights are saved to `recordings/`. Pick one from the list at the top right of
the dashboard to play it, or pick *Live* to go back. The first line of a recording
holds the scenario, date and code version.

The **3D** button on the map shows altitude as well: drag or use the arrow keys to turn
the view. Altitude may be stretched, the title then says by how much.

## Tracking Accuracy
From `source/`:

```bash
python evaluate.py ../docs/sample_flight.jsonl ../out
```

Sensor noise and ranges are assumptions set in `source/sensors.json`. Results for the
sample flight are in [docs/sonuclar.md](docs/sonuclar.md) (Turkish).

## Architecture
```mermaid
flowchart LR
    S[client_sample.py<br>flight script] -- TCP 50888 --> M[main.py<br>simulator]
    M -- telemetry.py, UDP 1234 --> V[server.py]
    V --> R[(recordings/*.jsonl)]
    R --> P[replay.py]
    P --> V
    P --> F[plot_flight.py<br>CSV and figures]
    V -- HTTP 8181 --> D[Dashboard]
```

The aircraft and carriers are set in `source/scripts/network_mission_config.json`.

The tracking chain, run live by `tracking.py` and on recordings by `evaluate.py`:

```mermaid
flowchart LR
    subgraph each[each MIUS]
        G[GPS + IMU<br>noise and slow bias] --> O[own position]
        E[EO/IR camera<br>azimuth, elevation] --> L[local IMM-EKF]
        R[laser rangefinder<br>range, 8 km] --> L
        O --> L
    end
    L -- estimate + covariance --> CI[Covariance<br>Intersection]
    E -. all measurements .-> C[central IMM-EKF]
    R -.-> C
    CI --> B{rangefinder<br>recent?}
    C --> B
    B -->|"yes: CI, no: central"| T[estimate of the TF-X]
    T --> F[pursuit.py<br>formation, --follow]
    T --> D[dashboard and recording]
```

Project code inside the simulator is kept in `source/mius_ai.py` (the AI of the aircraft)
so that `source/MachineDevice.py` stays the same as in Dogfight Sandbox. The old thesis
diagrams are in `docs/eski_diyagramlar/`.

## Tests
```bash
pip install flask pyproj numpy matplotlib tqdm pytest
pytest tests
```

The tests do not need the simulator or harfang and run on Linux as well; GitHub Actions
runs them on every push (`.github/workflows/tests.yml`).

## Platforms
The simulator has only been run on Windows with Python 3.12. harfang publishes pip wheels
for Windows only; on Linux and macOS it has to be built from source or taken from the
SDK archives of the [harfang releases](https://github.com/harfang3d/harfang3d/releases).
Everything that does not open the simulator (dashboard, replay, figures, `evaluate.py`,
tests) also works on Linux.

## Gallery
![MIUS in flight](img/simulator.png)
![Route of the sample flight](img/route.png)
![Speed during the sample flight](img/speed.png)
![Formation flight](img/formation.png)

## Contributing
Contributions are welcome! Please feel free to submit a Pull Request.

## License
Based on Dogfight Sandbox and licensed under the GNU GPL v3, see [LICENSE](LICENSE).

## Acknowledgments
- Istanbul Technical University Aeronautical Engineering Department
- Dogfight Sandbox Development Team
- All contributors and advisors

---
*This project is part of an academic study. For academic inquiries or collaborations, please open an issue or contact the repository owner.*