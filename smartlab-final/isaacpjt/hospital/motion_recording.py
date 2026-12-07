"""Offscreen video capture for AMR missions."""
from datetime import datetime
from pathlib import Path
import os
import subprocess
import sys
import tempfile
import time

WIDTH, HEIGHT, FPS = 640, 360, 15


def recording_run(root, prefix):
    root.mkdir(parents=True, exist_ok=True)
    return Path(tempfile.mkdtemp(prefix=time.strftime(f"{prefix}-%Y%m%d-%H%M%S-"), dir=root))


class Clip:
    def __init__(self, directory, name):
        self.directory, self.name = directory, name
        self.product = self.rgb = self.encoder = None
        self.next_frame = 0.
        self.frame_count = 0

    def start(self, camera):
        import omni.replicator.core as rep

        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            self.path = self.directory / f"{self.name}-{stamp}.mp4"
            self.product = rep.create.render_product(camera, (WIDTH, HEIGHT), force_new=True,
                                                     render_vars=["LdrColor"])
            self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
            self.rgb.attach([str(self.product.path)])
            self.encoder = subprocess.Popen(
                ["/usr/bin/python3", "-I", str(Path(__file__).resolve()), str(self.path)],
                stdin=subprocess.PIPE, env={"PATH": "/usr/bin:/bin"})
            self.next_frame = 0.
            self.frame_count = 0
        except Exception as exc:
            print(f"[recording] {self.name} start failed: {exc}", flush=True)
            self.stop()

    def capture(self, time):
        if self.encoder is None or time < self.next_frame:
            return
        try:
            frame = self.rgb.get_data()
            if frame.shape[:2] != (HEIGHT, WIDTH):
                return
            self.encoder.stdin.write(frame[:, :, :3].tobytes())
            self.frame_count += 1
            self.next_frame = time + 1 / FPS - 1e-6
        except Exception as exc:
            print(f"[recording] {self.name} capture failed: {exc}", flush=True)
            self.stop()

    def stop(self):
        product, rgb, encoder = self.product, self.rgb, self.encoder
        self.product = self.rgb = self.encoder = None
        try:
            if rgb is not None and product is not None:
                rgb.detach([str(product.path)])
        except Exception as exc:
            print(f"[recording] {self.name} RGB detach failed: {exc}", flush=True)
        finally:
            try:
                if product is not None:
                    product.destroy()
            except Exception as exc:
                print(f"[recording] {self.name} render product cleanup failed: {exc}", flush=True)
            finally:
                if encoder is not None:
                    try:
                        encoder.stdin.close()
                    except BrokenPipeError:
                        pass
                    try:
                        code = encoder.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        encoder.kill()
                        code = encoder.wait()
                    if code or not self.frame_count:
                        self.path.unlink(missing_ok=True)
                    else:
                        print(f"[recording] saved {self.path}", flush=True)


class AmrMissionRecording:
    """Start at first motion after dispatch and keep the clip through traffic stops."""

    def __init__(self, clip):
        self.clip = clip
        self.destination = None
        self.started = False

    def on_handoff(self, state, *, stop=None, **fields):
        if state in ("dispatched", "amr_return_dispatched") and stop in ("LabA", "Room"):
            self.close()
            self.destination = stop
        elif state == "failed" and stop is None:
            self.close()
        elif stop == self.destination and state in (
                "arrived", "amr_returned", "failed", "amr_return_failed"):
            self.close()

    def step(self, camera, time, *, moving):
        if self.destination is None:
            return
        if self.started:
            self.clip.capture(time)
        elif moving:
            self.clip.name = f"amr-to-{self.destination}"
            self.clip.start(camera)
            self.started = True

    def close(self):
        self.destination = None
        self.started = False
        self.clip.stop()


def encode(path):
    import cv2
    import numpy as np

    frame_bytes = WIDTH * HEIGHT * 3
    first = sys.stdin.buffer.read(frame_bytes)
    if len(first) != frame_bytes:
        return
    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (WIDTH, HEIGHT))
    if not writer.isOpened():
        raise RuntimeError(f"Cannot open video encoder for {path}")
    try:
        frame = first
        while len(frame) == frame_bytes:
            rgb = np.frombuffer(frame, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
            writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            frame = sys.stdin.buffer.read(frame_bytes)
    finally:
        writer.release()


if __name__ == "__main__":
    encode(sys.argv[1])
