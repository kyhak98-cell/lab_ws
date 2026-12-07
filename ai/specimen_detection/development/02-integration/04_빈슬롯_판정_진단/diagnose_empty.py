"""Report which existing HSV gate rejected each UNKNOWN slot on empty racks."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

yy, xx = np.mgrid[-9:10, -9:10]
dist = xx**2 + yy**2
inner = dist <= 16
outer = (dist >= 49) & (dist <= 81)


def diagnose(captures, report):
    rows = []
    for frame in json.loads(report.read_text()):
        if frame["expected_counts"] != {"empty": 12}:
            continue
        hsv = cv2.cvtColor(cv2.imread(str(captures / frame["image"])), cv2.COLOR_BGR2HSV)
        for rack in frame["racks"]:
            for slot in rack["slot_details"]:
                u, v = np.rint(slot["pixel_center"]).astype(int)
                patch = hsv[v-9:v+10, u-9:u+10]
                hue, sat, value = patch[inner].T
                out = patch[outer]
                color = (sat >= 85) & (value >= 60)
                red = float(np.mean(color & ((hue <= 12) | (hue >= 165))))
                blue = float(np.mean(color & (hue >= 95) & (hue <= 135)))
                neutral = float(np.mean(sat <= 85))
                outer_neutral = float(np.mean(out[:, 1] <= 85))
                outer_value = float(np.median(out[:, 2]))
                contrast = outer_value - float(np.median(value))
                failed = [name for name, ok in {
                    "red_ratio": red <= .08, "blue_ratio": blue <= .08,
                    "inner_neutral": neutral >= .80, "outer_neutral": outer_neutral >= .60,
                    "outer_brightness": outer_value >= 150, "contrast": contrast >= 5,
                }.items() if not ok]
                rows.append(dict(image=frame["image"], slot=slot["slot_id"], state=slot["state"],
                                 contrast=contrast, outer_brightness=outer_value,
                                 visual_state=slot["visual_state"], yolo_states=slot["yolo_states"],
                                 failed=failed))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    rows = diagnose(args.captures, args.report)
    path = Path(__file__).with_name("진단결과.json")
    path.write_text(json.dumps(rows, indent=2), encoding="utf-8")
    for row in rows:
        if row["state"] == "UNKNOWN":
            print(row)
