CREATE TABLE IF NOT EXISTS rack_runs (
    id INTEGER PRIMARY KEY,
    rack_id TEXT NOT NULL,
    stage INTEGER NOT NULL CHECK (stage BETWEEN 0 AND 5),
    updated_at TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS events (
    id INTEGER PRIMARY KEY,
    run_id INTEGER NOT NULL REFERENCES rack_runs(id),
    kind TEXT NOT NULL,
    source TEXT NOT NULL,
    message TEXT NOT NULL,
    received_at TEXT NOT NULL,
    UNIQUE (run_id, kind)
);

CREATE TABLE IF NOT EXISTS integration_events (
    id INTEGER PRIMARY KEY,
    event_id TEXT UNIQUE,
    kind TEXT NOT NULL,
    source TEXT NOT NULL,
    message TEXT NOT NULL,
    received_at TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS live_process (
    id INTEGER PRIMARY KEY CHECK(id=1),
    stage INTEGER NOT NULL CHECK(stage BETWEEN 0 AND 5)
);

-- QR experiment records. Source and receipt timestamp are internal metadata.
CREATE TABLE IF NOT EXISTS qr_experiments (
    id INTEGER PRIMARY KEY,
    experiment_id TEXT NOT NULL,
    date_hour_min_sec TEXT NOT NULL,
    exam_type TEXT NOT NULL CHECK(exam_type IN ('A','B')),
    exam_result TEXT CHECK((exam_type='A' AND exam_result IN ('A-1','A-2','A-3')) OR (exam_type='B' AND exam_result IN ('B-1','B-2','B-3'))),
    source TEXT NOT NULL CHECK(source IN ('qr','demo_qr')),
    received_at TEXT NOT NULL,
    UNIQUE(source, experiment_id)
);
