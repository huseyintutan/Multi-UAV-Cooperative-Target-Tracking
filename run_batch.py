"""Flies scenarios one after another without a window, faster than real time.

python run_batch.py                                all scenarios, 120 s each
python run_batch.py air_turns --duration 300       only this one, longer
python run_batch.py --follow                       the MIUS steer by the estimate
--passive switches the rangefinder off.
python run_batch.py --six-dof --weather moderate   with the six degree of freedom model and wind
python run_batch.py --six-dof --runs 10            Monte Carlo: 10 flights of each scenario with other
                                                   weights, engines, drag, starts, weather and noise
Recordings go to recordings/batch_<time>/ unless --output is given.
"""
import argparse
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "source"))
import environment
import pursuit_report
import scenario


def fly(name, duration, folder, extra=(), label=None):
    """Returns the error text, or None when the recording is complete."""
    label = label or name
    part, log = folder / f"{label}.part", folder / f"{label}.log"
    command = [sys.executable, "main.py", "scenario", name, "headless", str(part), str(duration), *extra]
    with open(log, "w", encoding="utf-8") as output:
        try:
            # The first start compiles the assets, so the limit is generous
            code = subprocess.run(command, cwd=ROOT / "source", stdout=output, stderr=subprocess.STDOUT,
                                  timeout=1800 + duration).returncode
        except subprocess.TimeoutExpired:
            return f"timeout, see {log}"
    if code or not part.is_file() or part.stat().st_size == 0:
        return f"simulator failed with code {code}, see {log}"
    part.replace(folder / f"{label}.jsonl")
    log.unlink()
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenarios", nargs="*", metavar="SCENARIO", help=", ".join(scenario.names()))
    parser.add_argument("--duration", type=float, default=120, help="simulated seconds per flight")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--follow", action="store_true")
    parser.add_argument("--passive", action="store_true")
    parser.add_argument("--six-dof", action="store_true")
    parser.add_argument("--weather", choices=environment.WEATHER, help="needs --six-dof")
    parser.add_argument("--runs", type=int, default=0, help="Monte Carlo flights per scenario, needs --six-dof")
    options = parser.parse_args()
    extra = [word for word in ("follow", "passive") if getattr(options, word)]
    if (options.weather or options.runs) and not options.six_dof:
        parser.error("--weather and --runs need --six-dof")
    if options.runs < 0:
        parser.error("--runs must be positive")
    if options.six_dof:
        extra += ["sixdof", "weather", options.weather or "calm"]
    if options.duration <= 0:
        parser.error("--duration must be positive")
    names = list(dict.fromkeys(options.scenarios or scenario.names()))
    try:
        for name in names:
            scenario.load(name)
    except ValueError as error:
        sys.exit(f"Scenario error: {error}")
    folder = options.output or ROOT / "recordings" / datetime.now().strftime("batch_%Y%m%d_%H%M%S")
    folder = folder.resolve()
    folder.mkdir(parents=True, exist_ok=True)

    failed = 0
    flights = [(name, name, extra) for name in names]
    if options.runs:
        flights = [(name, f"{name}_{run:03}", [*extra, "run", str(run)])
                   for name in names for run in range(1, options.runs + 1)]
    for i, (name, label, words) in enumerate(flights, 1):
        print(f"[{i}/{len(flights)}] {label} ... ", end="", flush=True)
        start = time.monotonic()
        error = fly(name, options.duration, folder, words, label)
        failed += error is not None
        print(error or f"{options.duration:g} s flown in {time.monotonic() - start:.0f} s")
    print("Recordings:", folder)
    done = [folder / f"{label}.jsonl" for _, label, _ in flights if (folder / f"{label}.jsonl").is_file()]
    if done:
        print(pursuit_report.report(done))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
