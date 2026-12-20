"""Compares the estimates with the true position of the target.

python evaluate.py ../docs/sample_flight.jsonl [output folder] [--seeds 20] [--model cv]

Two cases: angles only (passive) and angles with the rangefinder. All methods
are compared over the same moments, those where every method has an estimate.
NEES tests whether a filter's own uncertainty is believable. Its median
should be about 2.4 (mean 3), much larger means it is too sure of itself.
"""
import argparse
import csv
from pathlib import Path

import numpy as np

import ekf_module
import fusion
import replay
import sensors

CASES = {"angles only": False, "angles + rangefinder": True}
METHODS = ("single", "fused", "central")
WARMUP = 5.0  # s after the first common estimate, not scored


def true_states(packets):
    """Times, and the true [position, velocity] of the target at them."""
    target = next(t for t in sensors.tracks(packets).values() if t["side"] == "target")
    velocity = np.gradient(target["position"], target["t"], axis=0)
    return target["t"], np.hstack([target["position"], velocity])


def errors(estimates, truth, times):
    """Per time: position error, velocity error, NEES of the position."""
    result = []
    for t in times:
        x, p = estimates[t]
        e = x - truth[t]
        result.append((np.linalg.norm(e[:3]), np.linalg.norm(e[3:]), e[:3] @ np.linalg.solve(p[:3, :3], e[:3])))
    return np.array(result)


def one_run(packets, config, seed, use_range, **options):
    """{method: errors array} and the times. "single" is the average aircraft."""
    times, states = true_states(packets)
    truth = dict(zip(times, states))
    measurements = sensors.simulate(packets, config, seed, use_range)
    found = fusion.run(measurements, times, **options)
    local = found["local"].values()
    common = [t for t in times if t in found["central"] and len(local) and all(t in one for one in local)]
    common = [t for t in common if t >= common[0] + WARMUP]
    if not common:
        return None, []
    result = {"fused": errors(found["fused"], truth, common), "central": errors(found["central"], truth, common)}
    result["single"] = np.stack([errors(one, truth, common) for one in local])
    return result, common


def summarise(runs):
    """Over all seeds: RMSE, median error and median NEES per method."""
    table = {}
    for method in METHODS:
        stacked = np.concatenate([run[method].reshape(-1, 3) for run in runs])
        table[method] = {"position_rmse": np.sqrt(np.mean(stacked[:, 0] ** 2)),
                         "position_median": np.median(stacked[:, 0]),
                         "velocity_rmse": np.sqrt(np.mean(stacked[:, 1] ** 2)),
                         "nees_median": np.median(stacked[:, 2])}
    return table


def evaluate(packets, config, seeds, **options):
    """{case: (table, times, {method: median position error over seeds, per time})}"""
    result = {}
    for case, use_range in CASES.items():
        runs, times = [], []
        for seed in range(seeds):
            run, common = one_run(packets, config, seed, use_range, **options)
            if run is None:
                continue
            runs.append(run)
            times.append(common)
        if not runs:
            continue
        shared = sorted(set.intersection(*map(set, times)))
        curves = {}
        for method in METHODS:
            values = []
            for run, common in zip(runs, times):
                keep = np.isin(common, shared)
                values.append(run[method][..., keep, 0].reshape(-1, len(shared)))
            curves[method] = np.median(np.concatenate(values), axis=0)
        result[case] = (summarise(runs), np.array(shared), curves)
    return result


def write(result, folder):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "errors.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["case", "method", "position_rmse_m", "position_median_m", "velocity_rmse_ms", "nees_median"])
        for case, (table, _, _) in result.items():
            for method, row in table.items():
                writer.writerow([case, method, *(round(float(v), 2) for v in row.values())])
    figure, axes = plt.subplots(len(result), figsize=(8, 3.2 * len(result)), layout="constrained", squeeze=False)
    for (case, (_, times, curves)), ax in zip(result.items(), axes[:, 0]):
        for method, color in zip(METHODS, ("#f47230", "#257de0", "#191919")):
            ax.plot(times, curves[method], color=color, linewidth=1.2, label=method)
        ax.set(title=case, xlabel="Time (s)", ylabel="Position error (m)", yscale="log")
        ax.grid(color="#e5e5e5")
        ax.legend(frameon=False)
    figure.savefig(folder / "errors.png", dpi=150)
    plt.close(figure)


def compare_models(packets, config, seeds, consider_bias=True):
    """Pair CV and IMM by sensor seed and simulation time for each case."""
    for case, use_range in CASES.items():
        paired = {"cv": [], "imm": []}
        for seed in range(seeds):
            runs = {model: one_run(packets, config, seed, use_range, model=model,
                                   consider_bias=consider_bias) for model in paired}
            shared = set.intersection(*(set(times) for _, times in runs.values()))
            if not shared:
                continue
            for model, (run, times) in runs.items():
                keep = [t in shared for t in times]
                paired[model].append({m: values[..., keep, :] for m, values in run.items()})
        if not paired["cv"]:
            continue
        count = sum(len(run["central"]) for run in paired["cv"])
        for model, runs in paired.items():
            for method, row in summarise(runs).items():
                yield [case, model, method, len(runs), count, *map(float, row.values())]


def compare_recordings(options):
    path = options.recording
    files = sorted(path.glob("*.jsonl")) if path.is_dir() else [path]
    folder = options.output or (path if path.is_dir() else path.with_suffix(""))
    config = sensors.load_config(options.config)
    rows = []
    for file in files:
        name = (replay.summary(file) or {}).get("scenario") or file.stem
        results = list(compare_models(replay.load(file), config, options.seeds, not options.ignore_gps_bias))
        if not results:
            print(f"{file.name}: no common estimates")
        for row in results:
            rows.append([file.name, name, *row])
            print(f"{file.name} {row[0]} {row[1]} {row[2]} RMSE {row[5]:.2f} m", flush=True)
    if not rows:
        raise SystemExit("No comparable recordings")
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "comparison.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["recording", "scenario", "case", "model", "method", "seeds", "samples",
                         "position_rmse_m", "position_median_m", "velocity_rmse_ms", "nees_median"])
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--compare", action="store_true", help="compare CV and IMM on one file or a folder")
    parser.add_argument("--config", type=Path, default=sensors.CONFIG)
    parser.add_argument("--model", choices=("imm", "cv"), default=ekf_module.DEFAULT_MODEL,
                        help="motion model of the filters")
    parser.add_argument("--ignore-gps-bias", action="store_true",
                        help="filters that take every GPS sample as independent, for comparison")
    options = parser.parse_args()
    if options.seeds < 1:
        parser.error("--seeds must be positive")
    if options.compare:
        return compare_recordings(options)
    packets = replay.load(options.recording)
    result = evaluate(packets, sensors.load_config(options.config), options.seeds, model=options.model,
                      consider_bias=not options.ignore_gps_bias)
    if not result:
        raise SystemExit("No estimate: the target was never in range of the sensors")
    for case, (table, times, _) in result.items():
        print(f"\n{case}  ({times[0]:.0f}-{times[-1]:.0f} s, {options.seeds} seeds)")
        print(f"{'':9}{'RMSE m':>9}{'median m':>10}{'RMSE m/s':>10}{'NEES':>8}")
        for method, row in table.items():
            print(f"{method:9}" + "".join(f"{v:{w}.1f}" for v, w in zip(row.values(), (9, 10, 10, 8))))
    folder = options.output or options.recording.with_suffix("")
    write(result, folder)
    print("\nWritten to", folder.resolve())


if __name__ == "__main__":
    main()
