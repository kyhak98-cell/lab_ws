"""Check startup reset, seed removal, both event feeds, and new reception after reset without ROS."""
import tempfile, unittest, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration_store import (initialize, database, reset_specimen_session, save_scan,
                               save_result, save_patient_scan, save_event, log_event, load_scans)
from specimen_photo import save_recognition, read_recognition
from event_views import integration_feeds
from check_recognition import payload

class SpecimenReset(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.db = Path(self.tmp.name)/'test.sqlite3'
        initialize(self.db)
        self.scan = dict(ID='EXP-001',date_hour_min_sec='2026-12-04 19:00:00',exam_type='A')
        self.patient = dict(self.scan, ID='A-10001', job='job1', name='테스트', slot='1-1',scanner_slot='A1',exam_result='음성')
        self.photo = payload('rack1',4,4,'specimen_photo_test.jpg')
    def populate(self):
        save_scan(self.scan,self.db); save_result(dict(ID='EXP-001',exam_result='A-2'),self.db)
        save_scan(self.scan,self.db,source='demo_qr')
        save_patient_scan(self.patient,self.db)
        save_recognition(self.photo,self.db)
        save_event(dict(event_id='sort1',message='분류 완료',stage=0),self.db)
        save_event(dict(event_id='amr1',message='AMR 운반',stage=2),self.db)
        with database(self.db) as db:
            log_event(db,'amr_command','amr_web','정지')
            log_event(db,'emergency_stop','amr_result','긴급정지 확인')
            log_event(db,'demo_control','demo','더미 정지')
            db.execute("INSERT INTO patient_scans(job,slot,scanner_slot,patient_id,name,scanned_at,exam_type,result,received_at) VALUES ('seed','1','1','A-1','테스트','2026-12-03 09:00:00','A','음성','2026-12-03 09:00:00')")
            db.execute("INSERT INTO rack_runs VALUES(1,'R-1',2,'time')")
            db.execute("INSERT INTO events VALUES(1,1,'sorting','demo','분류','time')")
            db.execute("INSERT INTO events VALUES(2,1,'transporting','demo','운반','time')")
    def assert_empty(self):
        with database(self.db) as db:
            self.assertEqual(load_scans(db),[])
            self.assertEqual(load_scans(db,demo=True),[])
            self.assertEqual(integration_feeds(db,demo=False)['specimen'],[])
            self.assertEqual(integration_feeds(db,demo=True)['specimen'],[])
            self.assertEqual(integration_feeds(db,demo=False)['amr'],[])
            self.assertEqual(integration_feeds(db,demo=True)['amr'],[])
            self.assertEqual(db.execute('SELECT COUNT(*) FROM integration_events').fetchone()[0],0)
            self.assertEqual(db.execute('SELECT COUNT(*) FROM events').fetchone()[0],0)
        with self.assertRaises(FileNotFoundError): read_recognition(self.db)
    def test_no_seed(self):
        initialize(self.db); initialize(self.db); self.assert_empty()
    def test_reset_both_feeds_and_preserve_process_state(self):
        self.populate()
        reset_specimen_session(self.db)
        self.assert_empty()
        with database(self.db) as db:
            self.assertEqual(db.execute('SELECT stage FROM live_process').fetchone()[0],2)
            self.assertEqual(db.execute('SELECT COUNT(*) FROM rack_runs').fetchone()[0],1)
    def test_new_data_and_second_restart(self):
        self.populate(); reset_specimen_session(self.db)
        self.assertTrue(save_scan(self.scan,self.db))
        self.assertTrue(save_patient_scan(self.patient,self.db))
        self.assertTrue(save_recognition(self.photo,self.db))
        self.assertTrue(save_event(dict(event_id='amr2',message='새 AMR 운반',stage=2),self.db))
        with database(self.db) as db:
            log_event(db,'emergency_resume','amr_result','새 재개 확인')
        initialize(self.db) # Receiver or service startup must not erase data.
        with database(self.db) as db:
            self.assertEqual([r['message'] for r in integration_feeds(db,demo=False)['amr']],
                             ['새 재개 확인','새 AMR 운반'])
        self.assertEqual(read_recognition(self.db)[4:],(4,4))
        with database(self.db) as db: self.assertEqual(len(load_scans(db)),2)
        reset_specimen_session(self.db); reset_specimen_session(self.db); self.assert_empty()

if __name__ == '__main__': unittest.main(verbosity=2)
