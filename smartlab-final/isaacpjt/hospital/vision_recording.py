"""Save vision decision images and metadata."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import time

import cv2


from motion_recording import recording_run


class VisionRecording:
    def __init__(self, root, logger):
        self.directory = recording_run(root, "vision")
        self.logger = logger
        logger.info(f"Vision decision files: {self.directory}")
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.active = None
        self.sequence = 0

    def _submit(self, function, *args):
        def run():
            try:
                function(*args)
            except Exception as exc:
                self.logger.warning(f"Vision recording: {exc}")

        self.worker.submit(run)

    def start(self, request):
        self.finish(status="superseded")
        self.request = dict(request)
        self.record_media = request.get("record_media", True)
        self.started_at = datetime.now(timezone.utc).isoformat()
        self.sequence += 1
        job, phase = (re.sub(r"[^A-Za-z0-9_-]", "_", str(request[key]))[:80]
                      for key in ("id", "phase"))
        self.active = self.directory / f"{self.sequence:03d}_{job}_{phase}"
        self.last_frame = time.monotonic()

    def note_frame(self):
        if self.active is not None:
            self.last_frame = time.monotonic()

    def finish(self, decision=None, *, result=None, status="completed"):
        directory, self.active = self.active, None
        if directory is not None:
            record = {"request": self.request, "status": status, "result": result,
                      "started_at": self.started_at,
                      "ended_at": datetime.now(timezone.utc).isoformat()}
            self._submit(self._finish, directory, decision if self.record_media else None, record)

    def _finish(self, directory, decision, record):
        directory.mkdir(parents=True, exist_ok=True)
        record["video"] = None
        record["decision_image"] = None
        if decision is not None:
            if not cv2.imwrite(str(directory / "decision.png"), decision):
                self.logger.warning(f"Could not save decision image in {directory}")
            else:
                record["decision_image"] = "decision.png"
        (directory / "result.json").write_text(
            json.dumps(record, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    def finish_if_idle(self):
        if self.active is not None and time.monotonic() - self.last_frame >= 15:
            self.finish(status="no_frames_timeout")

    def close(self):
        self.finish(status="shutdown")
        self.worker.shutdown(wait=True)
