"""Paired offline experiment for color-preserving 3×4 rack allocation."""

import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import random
import statistics

# Rack order is physical left to right. Within a rack, fill column before row.
SLOTS = [row * 4 + col for col in range(4) for row in range(3)]
SCENARIOS = {
    "current_map": ([("RED", 9), ("BLUE", 9), ("", 0), ("", 0)], (5, 5)),
    "existing_capacity": ([("", 0), ("RED", 8), ("BLUE", 8), ("", 0)], (4, 4)),
    "multiple_partial": ([("RED", 5), ("RED", 9), ("BLUE", 8), ("", 0)], (3, 4)),
    "all_empty": ([("", 0)] * 4, (5, 5)),
}


def initial_layout(spec, rng):
    racks = []
    for color, count in spec:
        filled = set(rng.sample(range(12), count))
        racks.append([color if i in filled else "" for i in range(12)])
    return racks


def run(initial, arrivals, same_color_first):
    racks = [rack.copy() for rack in initial]
    placements = []
    unplaced = 0
    for color in arrivals:
        candidates = []
        for index, rack in enumerate(racks):
            occupied = set(rack) - {""}
            if occupied <= {color} and "" in rack:
                count = rack.count(color)
                priority = (-count, index) if same_color_first else (index,)
                candidates.append((priority, index))
        if not candidates:
            unplaced += 1
            continue
        _, index = min(candidates)
        slot = next(i for i in SLOTS if not racks[index][i])
        racks[index][slot] = color
        placements.append({"color": color, "rack": index + 1,
                           "slot": f"{slot//4+1}-{slot%4+1}"})
    assert all(len(set(rack) - {""}) <= 1 for rack in racks)
    assert len(placements) + unplaced == len(arrivals)
    for before, after in zip(initial, racks):
        assert all(not a or a == b for a, b in zip(before, after))
    metrics = {
        "partial_racks": sum(0 < rack.count("") < 12 for rack in racks),
        "full_racks": sum("" not in rack for rack in racks),
        "new_racks": sum(not any(a) and any(b) for a, b in zip(initial, racks)),
        "unplaced": unplaced,
    }
    return metrics, placements


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=100)
    parser.add_argument("--seed", type=int, default=152)
    parser.add_argument("--output", type=Path, default=Path("rack_fill_results"))
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)
    rows = []
    deltas = defaultdict(list)
    with (args.output / "placements.jsonl").open("w", encoding="utf-8") as trace:
        for scenario, (spec, (red, blue)) in SCENARIOS.items():
            arrivals = ["RED"] * red + ["BLUE"] * blue
            for trial in range(1, args.trials + 1):
                initial = initial_layout(spec, rng)
                paired = {}
                for name, enabled in (("left_first", False), ("same_color_first", True)):
                    metrics, placements = run(initial, arrivals, enabled)
                    paired[name] = metrics
                    rows.append(dict(scenario=scenario, trial=trial, seed=args.seed,
                                     policy=name, **metrics))
                    trace.write(json.dumps(dict(scenario=scenario, trial=trial, policy=name,
                                                initial=initial, arrivals=arrivals,
                                                placements=placements)) + "\n")
                for metric in paired["left_first"]:
                    deltas[scenario, metric].append(
                        paired["same_color_first"][metric] - paired["left_first"][metric])
    with (args.output / "trials.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print("Scenario | Metric | Left first | Same color first | Paired Δ")
    for (scenario, metric), values in deltas.items():
        means = [statistics.mean(r[metric] for r in rows if r["scenario"] == scenario and r["policy"] == policy)
                 for policy in ("left_first", "same_color_first")]
        print(f"{scenario} | {metric} | {means[0]:.2f} | {means[1]:.2f} | {statistics.mean(values):+.2f}")


if __name__ == "__main__":
    main()
