"""Detect a rack at the pickup zone, stop the belt, then request live inspection."""
import argparse
from functools import partial
from time import monotonic

from run_black_belt_stop_scene import STATE
from run_conveyor_live import main
from run_conveyor_once import run


def stop_on_rack(executor, inspection, frames, inspection_id, *, empty=False):
    ready = STATE / "ready"
    mode = "empty" if empty else "rack"
    if not ready.is_file() or ready.read_text() != mode:
        raise SystemExit(f"BELT_STOP_SCENE_NOT_READY: expected {mode} scene")
    decode = inspection.on_image.__func__.__globals__["decode_image"]
    print("Watching for a rack entering the pickup zone", flush=True)
    frame_count = 0
    last_frame_at = None
    deadline = monotonic() + (15 if empty else 30)
    while monotonic() < deadline:
        executor.spin_once(timeout_sec=.1)
        if not frames:
            continue
        frame = frames.pop()
        frame_count += 1
        last_frame_at = monotonic()
        image = decode(frame)
        boxes = inspection.rack_model.predict(image, device=inspection.device, verbose=False)[0].boxes
        centers = [((x1 + x2) / 2, (y1 + y2) / 2) for x1, y1, x2, y2 in boxes.xyxy.tolist()]
        pickup = [(x, y) for x, y in centers if .25 <= x / frame.width <= .75
                  and .28 <= y / frame.height <= .72]
        if len(pickup) == 1:
            if empty:
                raise SystemExit(f"EMPTY_BELT_FAIL: false stop trigger at {pickup[0]}")
            print(f"RACK_IN_PICKUP {inspection_id} pixel={pickup[0]}", flush=True)
            pending = STATE / f".{inspection_id}"
            pending.write_text(inspection_id)
            pending.replace(STATE / "request")
            break
    else:
        if empty:
            if frame_count < 10 or last_frame_at is None or monotonic() - last_frame_at > 2:
                raise SystemExit(f"EMPTY_BELT_INCONCLUSIVE: camera stream insufficient, frames={frame_count}")
            if any((STATE / name).exists() for name in ("request", "applied")):
                raise SystemExit("EMPTY_BELT_FAIL: unexpected stop state")
            print(f"EMPTY_BELT_PASS: frames={frame_count}, stop_requests=0, inspection_requests=0", flush=True)
            return False
        raise SystemExit("PICKUP_RACK_TIMEOUT")

    applied = STATE / "applied"
    deadline = monotonic() + 5
    while monotonic() < deadline:
        executor.spin_once(timeout_sec=.1)
        if applied.is_file() and applied.read_text() == inspection_id:
            print(f"BELT_STOP_ACK {inspection_id}", flush=True)
            return
    raise SystemExit("BELT_STOP_ACK_TIMEOUT")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--empty", action="store_true", help="Verify no stop trigger on an empty belt")
    args = parser.parse_args()
    main(partial(run, before_request=partial(stop_on_rack, empty=args.empty)))
