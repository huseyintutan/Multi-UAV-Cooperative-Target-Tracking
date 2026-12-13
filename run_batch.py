"""Flies scenarios one after another without a window, faster than real time.

python run_batch.py                                all scenarios, 120 s each
python run_batch.py air_turns --duration 300       only this one, longer
python run_batch.py --follow                       the MIUS steer by the estimate
--passive switches the rangefinder off.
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
import scenario


def fly(name, duration, folder, extra=()):
    """Returns the error text, or None when the recording is complete."""
    part, log = folder / f"{name}.part", folder / f"{name}.log"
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
    part.replace(folder / f"{name}.jsonl")
    log.unlink()
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenarios", nargs="*", metavar="SCENARIO", help=", ".join(scenario.names()))
    parser.add_argument("--duration", type=float, default=120, help="simulated seconds per flight")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--follow", action="store_true")
    parser.add_argument("--passive", action="store_true")
    options = parser.parse_args()
    extra = [word for word in ("follow", "passive") if getattr(options, word)]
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
    for i, name in enumerate(names, 1):
        print(f"[{i}/{len(names)}] {name} ... ", end="", flush=True)
        start = time.monotonic()
        error = fly(name, options.duration, folder, extra)
        failed += error is not None
        print(error or f"{options.duration:g} s flown in {time.monotonic() - start:.0f} s")
    print("Recordings:", folder)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
