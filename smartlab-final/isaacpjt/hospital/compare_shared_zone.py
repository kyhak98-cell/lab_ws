"""Discrete-frame experiment for two-arm shared workspace arbitration."""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Arm:
    name: str
    side: int
    progress: int = 0

    @property
    def occupies_zone(self):
        # Model the arm and its carried load as two intervals along the approach.
        tip = self.side * (10 - self.progress)
        for offset, radius in ((0, 2), (2, 1)):
            center = tip + self.side * offset
            if center - radius <= 3 and center + radius >= -3:
                return True
        return False

    def step(self, ready, hold_exit):
        if self.progress < 10:
            self.progress += 1
        elif ready and not hold_exit:
            self.progress += 1


SCENARIOS = ("normal", "simultaneous", "delayed_exit", "pause_resume", "stop_restart")


def experiment(scenario, guarded):
    arms = {name: Arm(name, side) for name, side in (("vacuum", -1), ("jaw", 1))}
    pending = ["vacuum"]
    active = set()
    complete = set()
    trace = []
    for frame in range(100):
        pause = scenario == "pause_resume" and 6 <= frame <= 10
        stop = scenario == "stop_restart" and frame == 8
        events = []
        if stop:
            # Explicitly stop both motions, restore home, then verify clearance.
            active.clear()
            for arm in arms.values():
                arm.progress = 0
            if any(arm.occupies_zone for arm in arms.values()):
                raise RuntimeError("Cannot restart with the zone occupied")
            pending = ["vacuum", "jaw"]
            complete.clear()
            events.append("stop_home_verified")
        elif not pause:
            if ((scenario == "simultaneous" and frame == 0)
                    or (scenario != "simultaneous" and frame == (11 if scenario == "pause_resume" else 10))):
                if "jaw" not in pending and "jaw" not in active and "jaw" not in complete:
                    pending.append("jaw")
            while pending and (not guarded or not active):
                name = pending.pop(0)
                active.add(name)
                events.append(f"{name}_grant")
            for name in sorted(active):
                arm = arms[name]
                hold = name == "vacuum" and scenario == "delayed_exit" and frame < 24
                arm.step(ready=True, hold_exit=hold)
                # Progress 16 is the verified clear pose on the exit side.
                if arm.progress >= 16 and not arm.occupies_zone:
                    active.remove(name)
                    complete.add(name)
                    events.append(f"{name}_clear_release")
        else:
            events.append("paused")
        occupancy = [arm.occupies_zone for arm in arms.values()]
        trace.append({
            "scenario": scenario, "policy": "exclusive" if guarded else "unrestricted",
            "frame": frame, "events": "|".join(events), "active": "|".join(sorted(active)),
            "vacuum_progress": arms["vacuum"].progress, "jaw_progress": arms["jaw"].progress,
            "vacuum_in_zone": int(occupancy[0]), "jaw_in_zone": int(occupancy[1]),
            "overlap": int(all(occupancy)),
        })
        if len(complete) == len(arms):
            return trace
    raise RuntimeError(f"Incomplete scenario: {scenario}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("shared_zone_results.csv"))
    args = parser.parse_args()
    rows = []
    print("scenario          unrestricted overlap   exclusive overlap")
    for scenario in SCENARIOS:
        baseline = experiment(scenario, False)
        guarded = experiment(scenario, True)
        overlap = sum(row["overlap"] for row in guarded)
        assert overlap == 0, scenario
        releases = [r["frame"] for r in guarded if "vacuum_clear_release" in r["events"]]
        grants = [r["frame"] for r in guarded if "jaw_grant" in r["events"]]
        assert releases and grants and grants[0] > releases[0], scenario
        if scenario == "pause_resume":
            for row in guarded[6:11]:
                assert row["active"] == guarded[5]["active"]
                assert row["vacuum_progress"] == guarded[5]["vacuum_progress"]
        if scenario == "stop_restart":
            assert guarded[8]["events"] == "stop_home_verified"
            assert not guarded[8]["active"] and guarded[9]["events"] == "vacuum_grant"
        print(f"{scenario:17} {sum(r['overlap'] for r in baseline):>20} {overlap:>19}")
        rows.extend(baseline + guarded)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"PASS: {len(SCENARIOS)} scenarios. Frame log: {args.output.resolve()}")


if __name__ == "__main__":
    main()
