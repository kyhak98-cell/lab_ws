import sys,tempfile,unittest,sqlite3
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration_store import initialize,database,save_scan,save_result,load_scans,save_event
from qr_demo_data import qr_demo_snapshot,result_demo_snapshot,RESULTS
class TestQR(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.db=Path(self.tmp.name)/'test.db';initialize(self.db)
        self.sample={'ID':'EXP-001','date_hour_min_sec':'2026-12-03 14:30:00','exam_type':'A'}
        self.result={'ID':'EXP-001','exam_result':'A-2'}
    def rows(self,demo=False):
        with database(self.db) as db:return load_scans(db,demo=demo)
    def test_roundtrip(self):
        self.assertTrue(save_scan(self.sample,self.db));before=self.rows()[0];self.assertIsNone(before['exam_result'])
        self.assertTrue(save_result(self.result,self.db));after=self.rows()[0]
        self.assertEqual(after,dict(before,exam_result='A-2'));self.assertEqual(len(self.rows()),1)
        with database(self.db) as db:self.assertEqual([x[0] for x in db.execute('SELECT kind FROM integration_events ORDER BY id')],['qr_saved','exam_completed'])
    def test_duplicate_and_conflict(self):
        save_scan(self.sample,self.db);self.assertFalse(save_scan(self.sample,self.db))
        save_result(self.result,self.db);self.assertFalse(save_result(self.result,self.db));self.assertFalse(save_scan(self.sample,self.db))
        with self.assertRaises(ValueError):save_scan(dict(self.sample,exam_type='B'),self.db)
        with self.assertRaises(ValueError):save_result(dict(self.result,exam_result='A-3'),self.db)
        self.assertEqual(self.rows()[0]['exam_result'],'A-2')
        with database(self.db) as db:self.assertEqual(db.execute('SELECT count(*) FROM integration_events').fetchone()[0],2)
    def test_invalid(self):
        for data in [{},dict(self.sample,exam_result='A-2'),dict(self.sample,exam_type='C'),dict(self.sample,date_hour_min_sec='2026-02-30 00:00:00'),dict(self.sample,date_hour_min_sec='2026-12-03 24:00:00'),dict(self.sample,ID=''),dict(self.sample,other='extra')]:
            with self.subTest(data=data),self.assertRaises(ValueError):save_scan(data,self.db)
        self.assertEqual(self.rows(),[])
        with self.assertRaises(ValueError):save_result(self.result,self.db)
        save_scan(self.sample,self.db)
        for data in [{},dict(self.result,exam_result='B-1'),dict(self.result,exam_result='A-4'),dict(self.result,ID='missing')]:
            with self.subTest(data=data),self.assertRaises(ValueError):save_result(data,self.db)
        self.assertIsNone(self.rows()[0]['exam_result'])
    def test_demo_isolated(self):
        save_scan(self.sample,self.db);save_scan(self.sample,self.db,source='demo_qr')
        save_result(self.result,self.db,source='demo_qr');self.assertIsNone(self.rows()[0]['exam_result']);self.assertEqual(self.rows(True)[0]['exam_result'],'A-2')
    def test_six_results(self):
        for i in range(7):
            reg=qr_demo_snapshot(i,'DEMO-test');save_scan(reg,self.db,source='demo_qr');save_result(result_demo_snapshot(i,reg),self.db,source='demo_qr')
        self.assertEqual([r['exam_result'] for r in reversed(self.rows(True))],list(RESULTS)+['A-1'])
    def test_event_unchanged(self):
        self.assertTrue(save_event({'event_id':'test','message':'운반 시작','stage':2},self.db))
        with database(self.db) as db:self.assertEqual(db.execute('SELECT stage FROM live_process').fetchone()[0],2)
    def test_migration(self):
        old=Path(self.tmp.name)/'old.db'; schema=(Path(__file__).resolve().parents[1]/'schema.sql').read_text().replace('exam_result TEXT CHECK','exam_result TEXT NOT NULL CHECK')
        with sqlite3.connect(old) as c:
            c.executescript(schema);c.execute("INSERT INTO qr_experiments VALUES(7,'old','2026-12-03 14:30:00','A','A-1','qr','old-time')")
        initialize(old);initialize(old);save_scan(self.sample,old)
        with database(old) as db:
            rows=load_scans(db);self.assertEqual(len(rows),2);self.assertEqual(rows[1]['record_id'],7);self.assertEqual(rows[1]['exam_result'],'A-1');self.assertIsNone(rows[0]['exam_result']);self.assertEqual(rows[1]['received_at'],'old-time')
if __name__=='__main__':unittest.main(verbosity=2)
