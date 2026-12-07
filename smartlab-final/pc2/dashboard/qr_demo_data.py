"""Synthetic registration and result payloads; no result embedded in the QR."""
from datetime import datetime, timedelta, timezone
from uuid import uuid4
from integration_store import DEMO_QR_TOPIC, DEMO_RESULT_TOPIC
QR_INTERVAL = 5.0
RESULTS = ("A-1", "A-2", "A-3", "B-1", "B-2", "B-3")
def demo_prefix():
    return "DEMO-" + uuid4().hex[:12]
def qr_demo_snapshot(index, prefix):
    result = RESULTS[index % len(RESULTS)]
    return {"ID": f"{prefix}-{index+1:03d}", "date_hour_min_sec": datetime.now(timezone(timedelta(hours=9))).strftime("%Y-%m-%d %H:%M:%S"), "exam_type": result[0]}
def result_demo_snapshot(index, registration):
    return {"ID": registration["ID"], "exam_result": RESULTS[index % len(RESULTS)]}
