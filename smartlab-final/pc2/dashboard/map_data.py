import json
import base64
from io import BytesIO
from functools import lru_cache
import math
import os
from pathlib import Path
import time

from PIL import Image
import yaml

BASE = Path(__file__).resolve().parent
MAPS = BASE / "static" / "maps"
DEFAULT_TELEMETRY = BASE / "instance" / "amr-telemetry.json"
NAMES = {"Collection": "채혈·분류실", "Room": "채혈·분류실", "LabA": "검사실 A", "LabB": "검사실 B"}


class FacilityMap:
    def __init__(self):
        metadata = yaml.safe_load((MAPS / "hospital_lobby.yaml").read_text(encoding="utf-8"))
        self.image = metadata["image"]
        self.resolution = float(metadata["resolution"])
        self.origin = [float(value) for value in metadata["origin"]]
        with Image.open(MAPS / self.image) as image:
            self.width, self.height = image.size
        # The high-resolution image occupies the SAME logical map coordinates.
        # Never use the image's physical pixel size for TF/path conversion.
        self.display_image = self.image
        self.background_label = "기준 주행 지도"
        if (self.width, self.height) == (290, 140) and math.isclose(self.resolution, 0.05) and self.origin == [-0.5, -0.5, 0.0]:
            for filename, label in (("hospital_final2_topview.png", "final2 Isaac Sim 탑뷰"),
                                    ("hospital_final2_topview_preview.png", "final2 USD 탑뷰 도식")):
                try:
                    with Image.open(MAPS / filename) as picture:
                        if picture.size != (1450, 700):
                            continue
                        picture.verify()
                    self.display_image, self.background_label = filename, label
                    break
                except (OSError, ValueError):
                    continue
        with Image.open(MAPS / self.image) as picture:
            self.occupancy_pixels = picture.convert("L").tobytes()
        calibration = Path(os.environ.get("LAB_POINTS_FILE", "~/.ros/lab_pkg/calibrated_points.yaml")).expanduser()
        points_file = calibration if calibration.is_file() else MAPS / "hospital_lobby_points.yaml"
        self.points_source = "실행 보정 좌표" if points_file == calibration else "번들 기준 좌표"
        params = yaml.safe_load(points_file.read_text(encoding="utf-8"))["send_goal"]["ros__parameters"]
        offsets = float(params["base_offset_x"]), float(params.get("base_offset_y", 0))
        stops = params["stops"]
        self.stations = []
        for key in ("Room" if "Room" in stops else "Collection", "LabA", "LabB"):
            if key not in stops:
                continue
            x, y, yaw_deg = map(float, stops[key])
            theta = math.radians(yaw_deg)
            offset_x, offset_y = offsets
            self.stations.append({
                "name": NAMES[key],
                "world": [x,y],
                "point": self.pixel(x, y),
                "goal": [x + offset_x * math.cos(theta) - offset_y * math.sin(theta),
                         y + offset_x * math.sin(theta) + offset_y * math.cos(theta)],
            })
        self.telemetry = Path(os.environ.get("SMART_LAB_TELEMETRY", DEFAULT_TELEMETRY))

    def pixel(self, x, y, grid=None):
        ox, oy, yaw = grid["origin"] if grid else self.origin
        resolution = grid["resolution"] if grid else self.resolution
        height = grid["height"] if grid else self.height
        dx, dy = x - ox, y - oy
        return [(math.cos(yaw) * dx + math.sin(yaw) * dy) / resolution,
                height - (-math.sin(yaw) * dx + math.cos(yaw) * dy) / resolution]

    def matches(self, grid):
        return (
            grid["frame"] == "map" and grid["width"] == self.width and grid["height"] == self.height
            and math.isclose(grid["resolution"], self.resolution, abs_tol=1e-6)
            and all(math.isclose(a, b, abs_tol=1e-5) for a, b in zip(grid["origin"], self.origin, strict=True))
        )

    @lru_cache(maxsize=2)
    def same_occupancy(self, image_uri):
        try:
            prefix = "data:image/png;base64,"
            if not isinstance(image_uri, str) or not image_uri.startswith(prefix):
                return False
            with Image.open(BytesIO(base64.b64decode(image_uri[len(prefix):], validate=True))) as image:
                return image.size == (self.width, self.height) and image.convert("L").tobytes() == self.occupancy_pixels
        except (OSError, ValueError, TypeError):
            return False

    def live(self):
        result = {"status": "AMR 데이터 연결 대기", "robot": None, "path": [], "destination": None, "pose_stale": False}
        try:
            snapshot = json.loads(self.telemetry.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return result
        age = time.time() - snapshot["updated_at"]
        fresh = 0 <= age < 4
        if age < 0 or age >= 30:
            result["status"] = "AMR 데이터 갱신 지연"
            return result
        if not snapshot["grid"]:
            result["status"] = "ROS 지도 수신 대기"
            return result
        grid = snapshot["grid"]
        dynamic = grid.get("image") and grid.get("frame") == "map" and grid.get("resolution",0) > 0
        if not dynamic and not self.matches(grid):
            result["status"] = "실행 지도와 화면 지도 좌표 불일치"
            return result
        if dynamic:
            result["map"] = {k: grid[k] for k in ("width","height","image")}
            if self.matches(grid) and self.same_occupancy(grid["image"]) and self.display_image != self.image:
                result["map"]["image"] = "/static/maps/" + self.display_image
                result["map"]["background"] = self.background_label
            else:
                result["map"]["background"] = "실시간 /map"
            result["map"]["stations"] = [{"name": item["name"], "point": self.pixel(*item["world"],grid)} for item in self.stations] if self.matches(grid) or self.points_source == "실행 보정 좌표" else []
        pose = snapshot.get("pose") if fresh else None
        if pose is None:
            last_at = snapshot.get("last_pose_at")
            if isinstance(last_at, (int, float)) and 0 <= time.time() - last_at < 30:
                pose = snapshot.get("last_pose")
            elif not fresh:
                pose = snapshot.get("pose")  # compatibility with old telemetry format
            result["pose_stale"] = pose is not None
        if pose is not None:
            x, y, yaw = pose
            result["robot"] = {"point": self.pixel(x, y, grid), "heading": math.degrees(grid["origin"][2] - yaw), "x": x, "y": y, "yaw_deg": math.degrees(yaw)}
            result["status"] = "위치 수신 지연 · 마지막 수신 위치" if result["pose_stale"] else "AMCL / TF 위치 수신 중"
        else:
            result["status"] = "AMR 위치 갱신 대기" if fresh else "AMR 데이터 갱신 지연"
        # Display valid Nav2 plans independently of pose availability. Never show an expired plan as current.
        points = snapshot.get("path", []) if fresh and not result["pose_stale"] else []
        if points:
            result["path"] = [self.pixel(*point, grid) for point in points]
            endpoint = points[-1]
            station = next(
                (item["name"] for item in self.stations if math.dist(item["goal"], endpoint) <= .4),
                "경로 끝 지점",
            )
            result["destination"] = station
        return result
