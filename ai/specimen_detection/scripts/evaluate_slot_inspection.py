"""Evaluate the offline slot demo against Isaac Sim ground truth."""

import argparse
from collections import Counter
import json
from math import hypot
from pathlib import Path


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def xy_distance(prediction, truth):
    pred = prediction.get("world_position")
    if pred is None:
        return float("inf")
    actual = truth["position"]
    return hypot(pred["x"] - actual["x"], pred["y"] - actual["y"])


def expected_slots(prediction, truth, annotations):
    details = prediction["slot_details"]
    if not details:
        return None
    if len(details) != 12 or len({slot["slot_id"] for slot in details}) != 12:
        raise ValueError("Expected 12 distinct slot IDs")

    expected = ["EMPTY"] * 12
    prefix = truth["rack_path"].rsplit("/", 1)[0] + "/Tube_"
    tubes = [item for item in annotations if item["prim_path"].startswith(prefix)]
    if len(tubes) != truth["tube_count"]:
        raise ValueError(f"Inconsistent tube annotations for {truth['rack_path']}")

    for tube in tubes:
        x1, y1, x2, y2 = tube["bbox"]
        u, v = (x1 + x2) / 2, (y1 + y2) / 2
        distances = [hypot(u - x, v - y) for x, y in
                     (slot["pixel_center"] for slot in details)]
        index = min(range(12), key=distances.__getitem__)
        if distances[index] > 7 or expected[index] != "EMPTY":
            return None
        expected[index] = tube["class"].upper()
    return expected


def evaluate(summary, raw_dir):
    stats = Counter()
    confusion = Counter()
    cases = []
    seen = set()

    for frame in summary["results"]:
        image = frame["image"]
        if image in seen:
            raise ValueError(f"Duplicate image: {image}")
        seen.add(image)
        truth = read_json(raw_dir / Path(image).stem / "ground_truth.json")
        predictions = frame["racks"]
        actual = truth["racks"]
        stats.update(images=1, predicted_racks=len(predictions), truth_racks=len(actual))

        pairs = sorted((xy_distance(pred, gt), i, j)
                       for i, pred in enumerate(predictions)
                       for j, gt in enumerate(actual))
        used_predictions, used_actual = set(), set()
        for distance, i, j in pairs:
            if distance > 0.03:
                break
            if i in used_predictions or j in used_actual:
                continue
            used_predictions.add(i)
            used_actual.add(j)
            pred, gt = predictions[i], actual[j]
            stats["matched_racks"] += 1
            result_correct = pred["result"] == gt["result"]
            stats["correct_results"] += result_correct
            stats["unknown_slots"] += pred["unknown_count"]
            stats["mixed_truth"] += gt["result"] == "NO"
            stats["mixed_detected"] += gt["result"] == "NO" and pred["result"] == "NO"
            count_correct = all(pred[key] == gt[key] for key in ("red_count", "blue_count"))
            stats["correct_color_counts"] += count_correct

            expected = expected_slots(pred, gt, truth["annotations"])
            if expected is None:
                stats["unscored_slot_racks"] += 1
            else:
                for want, slot in zip(expected, pred["slot_details"]):
                    confusion[f"{want} -> {slot['state']}"] += 1
                    stats["correct_slots"] += want == slot["state"]
                stats["scored_slots"] += 12

            if not result_correct or not count_correct or expected is None or (
                expected != [slot["state"] for slot in pred["slot_details"]]
            ):
                cases.append({
                    "image": image,
                    "rack_id": pred["rack_id"],
                    "expected_result": gt["result"],
                    "predicted_result": pred["result"],
                    "slot_positions_scorable": expected is not None,
                    "unknown_slots": pred["unknown_count"],
                })

        stats["missed_racks"] += len(actual) - len(used_actual)
        stats["extra_racks"] += len(predictions) - len(used_predictions)
        for j, gt in enumerate(actual):
            if j not in used_actual:
                stats["mixed_truth"] += gt["result"] == "NO"
                cases.append({"image": image, "missed_rack": gt["rack_path"]})
        for i, pred in enumerate(predictions):
            if i not in used_predictions:
                cases.append({"image": image, "extra_rack_id": pred["rack_id"]})

    stats["truth_slots"] = 12 * stats["truth_racks"]
    stats["unscored_slots"] = stats["truth_slots"] - stats["scored_slots"]
    return {"metrics": dict(stats), "slot_confusion": dict(confusion), "cases": cases}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    parser.add_argument("raw_dir", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(read_json(args.summary), args.raw_dir), indent=2))


if __name__ == "__main__":
    main()
