import argparse
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
import sqlite3

from flask import Response, Flask, abort, jsonify, redirect, render_template, request, url_for

from specimen_photo import read_recognition
from map_data import FacilityMap
from demo_data import STAGES
from integration_store import initialize, log_event, database, load_scans, reset_specimen_session
from event_views import integration_feeds, merge_feeds, api_fields

BASE = Path(__file__).resolve().parent
def create_app(database=None, *, bridge=None, live_controls=None):
    app = Flask(__name__)
    facility_map = FacilityMap()
    demo = bridge is not None
    db_path = database if database is not None else getattr(bridge, "db", BASE / "instance" / "smart-lab.sqlite3")
    Path(db_path).parent.mkdir(parents=True, exist_ok=True)

    def connect():
        db = sqlite3.connect(db_path)
        db.row_factory = sqlite3.Row
        db.execute("PRAGMA foreign_keys = ON")
        return db

    initialize(db_path)

    def append_event(db, run_id, stage, timestamp):
        kind, _, _, message = STAGES[stage]
        db.execute(
            "INSERT INTO events (run_id, kind, source, message, received_at) VALUES (?, ?, ?, ?, ?)",
            (run_id, kind, "demo", message, timestamp),
        )

    def snapshot(db):
        run = db.execute("SELECT * FROM rack_runs ORDER BY id DESC LIMIT 1").fetchone()
        if run is None:
            return None
        stage = run["stage"]
        kind, label, location, _ = STAGES[stage]
        return {
            **dict(run), "status": kind, "label": label, "location": location,
            "can_advance": stage < len(STAGES) - 1,
        }

    def events(db, run_id=None):
        query = "SELECT * FROM events"
        params = ()
        if run_id is not None:
            query += " WHERE run_id = ?"
            params = (run_id,)
        return [dict(row) for row in db.execute(query + " ORDER BY id DESC LIMIT 50", params)]

    @app.get("/")
    def index():
        state, history, amr, records = dashboard_data()
        return render_template(
            "index.html",
            state=state,
            event_feeds=api_fields(history),
            amr=amr,
            current_specimen=records[0] if records else None,
            specimen_history=records,
            facility_map=facility_map,
            demo=demo, live=live_controls is not None,
        )

    def dashboard_data():
        live_amr = facility_map.live()
        with closing(connect()) as db:
            if demo:
                db.execute("BEGIN")
                state, history, bridge_amr = bridge.snapshot()
                return state, merge_feeds(history, integration_feeds(db, demo=True)), bridge_amr, load_scans(db, demo=True)
            db.execute("BEGIN")
            if live_controls is not None:
                stage = db.execute("SELECT stage FROM live_process WHERE id=1").fetchone()
                state = None
                if stage:
                    i=stage[0]; kind,label,location,_=STAGES[i]
                    state=dict(stage=i,status=kind,label=label,location=location)
                history=integration_feeds(db, demo=False)
                live_amr["service"] = live_controls.status()
            else:
                state = snapshot(db)
                history = merge_feeds(events(db, state["id"]) if state else [], integration_feeds(db, demo=False))
            return state, history, live_amr, load_scans(db)

    @app.get("/api/state")
    def state_api():
        state, history, amr, records = dashboard_data()
        response = jsonify(
            mode="demo" if demo else "live" if live_controls else "monitor",
            run=state,
            amr=amr,
            **api_fields(history),
            current_specimen=records[0] if records else None,
            specimen_history=records,
        )
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.post("/api/demo/amr")
    def demo_amr():
        if bridge is None:
            abort(404)
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict) or payload.get("action") not in ("stop", "resume", "call"):
            return jsonify(error="지원하지 않는 시연 요청입니다."), 400
        code, error, result = bridge.command(payload["action"])
        if error:
            return jsonify(error=error), code
        run, history, amr = result
        with closing(connect()) as db, db:
            log_event(db, 'demo_control','demo', {'stop':'더미 AMR 정지 확인','resume':'더미 AMR 재개 확인','call':'더미 AMR 호출 확인'}[payload['action']])
            history=merge_feeds(history,integration_feeds(db, demo=True))
            records=load_scans(db, demo=True)
        return jsonify(
            mode="demo",
            run=run,
            amr=amr,
            **api_fields(history),
            current_specimen=records[0] if records else None,
            specimen_history=records,
        )

    @app.post("/api/live/amr")
    def live_amr_command():
        if live_controls is None: abort(404)
        # The server is loopback-only. Reject cross-origin browser requests.
        if request.headers.get('Origin') and request.headers['Origin'] != request.host_url.rstrip('/'):
            abort(403)
        payload=request.get_json(silent=True)
        if not isinstance(payload,dict) or payload.get('action') not in ('stop','resume','call','lab_a','lab_b'):
            return jsonify(error='지원하지 않는 요청'),400
        code,error,result=live_controls.command(payload['action'])
        try:
            with database(db_path) as db:
                log_event(db,'amr_command','amr_web',result or error or '명령 결과 미확인')
        except sqlite3.Error:
            app.logger.exception('AMR command event could not be stored')
        return jsonify(error=error,message=result),code

    @app.get("/api/specimen/photo")
    def specimen_photo_api():
        try:
            etag, received_at, content, mime, red, blue = read_recognition(
                db_path, request.if_none_match.contains_weak)
        except FileNotFoundError:
            return jsonify(error="검체 사진 수신 대기"), 404, {"Cache-Control": "no-store"}
        except (OSError, ValueError, sqlite3.Error):
            return jsonify(error="검체 사진 읽기 실패"), 503, {"Cache-Control": "no-store"}
        response = Response(status=304) if content is None else Response(content, mimetype=mime)
        response.set_etag(etag)
        response.headers['X-Photo-Received-At'] = received_at
        response.headers['X-Photo-Red-Count'] = str(red)
        response.headers['X-Photo-Blue-Count'] = str(blue)
        response.headers['Cache-Control'] = 'private, no-cache'
        response.headers['X-Content-Type-Options'] = 'nosniff'
        return response

    @app.get("/api/events")
    def events_api():
        fields = api_fields(dashboard_data()[1])
        return jsonify(events=fields["recent_events"], amr_events=fields["amr_events"], specimen_events=fields["specimen_events"])

    @app.post("/demo/start")
    def start():
        timestamp = datetime.now(timezone.utc).isoformat()
        with closing(connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            active = db.execute("SELECT id FROM rack_runs ORDER BY id DESC LIMIT 1").fetchone()
            if active is None or snapshot(db)["status"] == "completed":
                run_id = db.execute(
                    "INSERT INTO rack_runs (rack_id, stage, updated_at) VALUES (?, 0, ?)",
                    ("R-024", timestamp),
                ).lastrowid
                append_event(db, run_id, 0, timestamp)
        return redirect(url_for("index"), code=303)

    @app.post("/demo/advance")
    def advance():
        run_id = request.form.get("run_id", type=int)
        expected = request.form.get("stage", type=int)
        if run_id is None or expected not in range(len(STAGES) - 1):
            abort(400)
        stage = expected + 1
        timestamp = datetime.now(timezone.utc).isoformat()
        with closing(connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            changed = db.execute(
                "UPDATE rack_runs SET stage = ?, updated_at = ? "
                "WHERE id = ? AND stage = ? AND id = (SELECT MAX(id) FROM rack_runs)",
                (stage, timestamp, run_id, expected),
            ).rowcount
            if changed:
                append_event(db, run_id, stage, timestamp)
        return redirect(url_for("index"), code=303)

    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument("--demo", action="store_true", help="Use the ROS 2 dummy topics")
    modes.add_argument("--live", action="store_true", help="Connect to lab_pkg AMR topics and result services")
    parser.add_argument("--port", type=int, default=5000)
    args = parser.parse_args()
    # One reset per explicit web-server launch, before ROS subscriptions start.
    reset_specimen_session()
    print("[Smart Lab] 검체 사진·검체 DB·검체 정보 이벤트·AMR 토픽 이벤트 초기화 완료", flush=True)
    if args.demo:
        from topic_demo import web_bridge

        with web_bridge() as bridge:
            create_app(bridge=bridge).run(host="127.0.0.1", port=args.port)
    elif args.live:
        from live_controls import live_bridge
        with live_bridge() as controls:
            create_app(live_controls=controls).run(host="127.0.0.1",port=args.port)
    else:
        create_app().run(host="127.0.0.1", port=args.port)
