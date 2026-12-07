"""Shared SQLite storage; ROS callbacks and Flask use separate connections."""
from contextlib import closing, contextmanager
from datetime import datetime, timezone
from pathlib import Path
import sqlite3
import json

BASE = Path(__file__).resolve().parent
DEFAULT_DB = BASE / 'instance' / 'smart-lab.sqlite3'

def now():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')

@contextmanager
def database(path=DEFAULT_DB):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with closing(sqlite3.connect(path, timeout=5)) as db, db:
        db.row_factory = sqlite3.Row
        db.execute('PRAGMA foreign_keys=ON')
        yield db

def initialize(path=DEFAULT_DB):
    with database(path) as db:
        schema = (BASE / 'schema.sql').read_text(encoding='utf-8')
        db.executescript(schema)
        # Transactional migration: preserve existing IDs, final results and history.
        db.execute("BEGIN IMMEDIATE")
        columns = {row['name']: row for row in db.execute("PRAGMA table_info(qr_experiments)")}
        if columns['exam_result']['notnull']:
            db.execute("ALTER TABLE qr_experiments RENAME TO qr_experiments_legacy")
            db.execute(schema[schema.index('CREATE TABLE IF NOT EXISTS qr_experiments'):].strip())
            db.execute("INSERT INTO qr_experiments(id,experiment_id,date_hour_min_sec,exam_type,exam_result,source,received_at) SELECT id,experiment_id,date_hour_min_sec,exam_type,exam_result,source,received_at FROM qr_experiments_legacy")
            db.execute("DROP TABLE qr_experiments_legacy")
        initialize_patients(db)
        from specimen_photo import initialize_recognition
        initialize_recognition(db)

def reset_specimen_session(path=DEFAULT_DB):
    """Clear specimen records and both event feeds once at web startup."""
    initialize(path)
    with database(path) as db:
        db.execute('BEGIN IMMEDIATE')
        # Reset display history atomically; retain AMR state, pose and process stage.
        for table in ('latest_vision_recognition', 'qr_experiments', 'patient_scans',
                      'integration_events', 'events'):
            db.execute(f'DELETE FROM {table}')


def text(data, key, maxlen):
    value = data.get(key)
    if not isinstance(value, str) or not value.strip() or len(value.strip()) > maxlen:
        raise ValueError(f'Invalid {key}')
    return value.strip()

def log_event(db, kind, source, message, event_id=None):
    return db.execute('INSERT INTO integration_events(event_id,kind,source,message,received_at) VALUES (?,?,?,?,?) ON CONFLICT(event_id) DO NOTHING', (event_id,kind,source,message,now())).rowcount

def save_event(data, path=DEFAULT_DB):
    if not isinstance(data,dict): raise ValueError('JSON object required')
    eid = text(data,'event_id',128)
    message = text(data,'message',500)
    stage = data.get('stage')
    if stage is not None and (type(stage) is not int or not 0 <= stage <= 5): raise ValueError('Invalid stage')
    # Optional explicit category for process events; keep older publishers compatible.
    group = data.get('event_group')
    if group is not None and group not in ('amr', 'specimen'):
        raise ValueError('Invalid event_group')
    amr_event = group == 'amr' or (group is None and stage in (1, 2, 3))
    with database(path) as db:
        if not log_event(db,'process_amr' if amr_event else 'process','ros',message,eid): return False
        if stage is not None:
            db.execute('INSERT INTO live_process(id,stage) VALUES (1,?) ON CONFLICT(id) DO UPDATE SET stage=excluded.stage',(stage,))
        return True

QR_TOPIC = "/smart_lab/specimen/qr"
DEMO_QR_TOPIC = "/smart_lab_demo/specimen/qr"
RESULT_TOPIC = "/smart_lab/specimen/result"
DEMO_RESULT_TOPIC = "/smart_lab_demo/specimen/result"
QR_FIELDS = ("ID", "date_hour_min_sec", "exam_type")

def validate_scan(data):
    if not isinstance(data, dict) or set(data) != set(QR_FIELDS):
        raise ValueError("Exactly three QR fields required")
    experiment_id = text(data, "ID", 128)
    collected = text(data, "date_hour_min_sec", 19)
    # Explicit local collection time (KST); no server-generated replacement.
    if len(collected) != 19:
        raise ValueError("Use YYYY-MM-DD HH:MM:SS")
    try:
        dt = datetime.strptime(collected, "%Y-%m-%d %H:%M:%S")
    except ValueError as exc:
        raise ValueError("Invalid collection time") from exc
    if dt.strftime("%Y-%m-%d %H:%M:%S") != collected:
        raise ValueError("Use YYYY-MM-DD HH:MM:SS")
    exam_type = data["exam_type"]
    if exam_type not in ("A", "B"):
        raise ValueError("Invalid exam type")
    return dict(ID=experiment_id, date_hour_min_sec=collected, exam_type=exam_type)


def validate_result(data):
    if not isinstance(data, dict) or set(data) != {"ID", "exam_result"}:
        raise ValueError("Exactly ID and exam_result required")
    experiment_id = text(data, "ID", 128)
    result = data["exam_result"]
    if result not in ("A-1", "A-2", "A-3", "B-1", "B-2", "B-3"):
        raise ValueError("Invalid exam result")
    return dict(ID=experiment_id, exam_result=result)


def save_scan(data, path=DEFAULT_DB, *, source="qr"):
    record = validate_scan(data)
    if source not in ("qr", "demo_qr"):
        raise ValueError("Invalid source")
    values = tuple(record[k] for k in QR_FIELDS)
    with database(path) as db:
        db.execute("BEGIN IMMEDIATE")
        old = db.execute("SELECT experiment_id AS ID, date_hour_min_sec, exam_type FROM qr_experiments WHERE source=? AND experiment_id=?", (source, record["ID"])).fetchone()
        if old is not None:
            if dict(old) != record:
                raise ValueError("Conflicting experiment ID")
            return False  # Repeated scans never erase a completed result.
        db.execute("INSERT INTO qr_experiments(experiment_id,date_hour_min_sec,exam_type,exam_result,source,received_at) VALUES (?,?,?,NULL,?,?)", (*values,source,now()))
        log_event(db, "qr_saved", source, f"실험 {record['ID']} QR 저장 · 검사 대기")
        return True


def save_result(data, path=DEFAULT_DB, *, source="qr"):
    record = validate_result(data)
    if source not in ("qr", "demo_qr"):
        raise ValueError("Invalid source")
    with database(path) as db:
        db.execute("BEGIN IMMEDIATE")
        old = db.execute("SELECT id,exam_type,exam_result FROM qr_experiments WHERE source=? AND experiment_id=?", (source, record["ID"])).fetchone()
        if old is None:
            raise ValueError("Experiment ID not registered")
        result = record["exam_result"]
        if not result.startswith(old["exam_type"] + "-"):
            raise ValueError("Exam type/result mismatch")
        if old["exam_result"] is not None:
            if old["exam_result"] != result:
                raise ValueError("Conflicting completed result")
            return False
        db.execute("UPDATE qr_experiments SET exam_result=? WHERE id=?", (result, old["id"]))
        log_event(db, "exam_completed", source, f"실험 {record['ID']} 검사 완료 · {result}")
        return True

def load_scans(db, *, demo=False):
    source = "demo_qr" if demo else "qr"
    legacy = """SELECT id AS record_id, experiment_id AS ID, NULL AS name, NULL AS slot,
        date_hour_min_sec,exam_type,exam_result,source,received_at FROM qr_experiments WHERE source=?"""
    if not demo:
        legacy += """ UNION ALL SELECT -id,patient_id,name,CASE WHEN job='seed' THEN NULL ELSE slot END,scanned_at,exam_type,result,
            CASE WHEN job='seed' THEN 'seed' ELSE 'scanner' END,received_at FROM patient_scans"""
    return [dict(row) for row in db.execute("SELECT * FROM (" + legacy + ") ORDER BY julianday(received_at) DESC, abs(record_id) DESC, record_id ASC LIMIT 50", (source,))]


def initialize_patients(db):
    db.execute("""CREATE TABLE IF NOT EXISTS patient_scans (
        id INTEGER PRIMARY KEY, job TEXT NOT NULL, slot TEXT NOT NULL,
        scanner_slot TEXT NOT NULL, patient_id TEXT NOT NULL, name TEXT NOT NULL,
        scanned_at TEXT NOT NULL, exam_type TEXT NOT NULL, result TEXT NOT NULL,
        received_at TEXT NOT NULL, UNIQUE(job,slot), UNIQUE(job,patient_id),
        UNIQUE(job,scanner_slot))""")

def save_patient_scan(data, path=DEFAULT_DB):
    import re
    qr = validate_scan({k: data.get(k) for k in QR_FIELDS})
    job, name = text(data, "job", 128), text(data, "name", 80)
    slot, scanner_slot = text(data, "slot", 3), text(data, "scanner_slot", 2)
    result = data.get("exam_result")
    if (job == "seed" or not re.fullmatch(r"[1-3]-[1-4]", slot)
            or not re.fullmatch(r"[A-C][1-4]", scanner_slot) or result not in ("음성","양성")):
        raise ValueError("Invalid specimen slot or result")
    values = (job, slot, scanner_slot, qr["ID"], name, qr["date_hour_min_sec"], qr["exam_type"], result)
    with database(path) as db:
        db.execute("BEGIN IMMEDIATE")
        old = db.execute("""SELECT job,slot,scanner_slot,patient_id,name,scanned_at,exam_type,result
            FROM patient_scans WHERE job=? AND slot=?""", (job,slot)).fetchone()
        if old:
            if tuple(old) != values:
                raise ValueError("Conflicting specimen for inspection slot")
            return False
        db.execute("""INSERT INTO patient_scans(job,slot,scanner_slot,patient_id,name,scanned_at,
            exam_type,result,received_at) VALUES (?,?,?,?,?,?,?,?,?)""", (*values,now()))
        log_event(db,"exam_completed","ros",f"{slot} · {qr['ID']} · {name} · {result}")
        return True
