import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration_store import initialize, database, log_event, save_event, save_scan
from event_views import integration_feeds, merge_feeds, api_fields
from qr_demo_data import qr_demo_snapshot
from demo_data import STAGES, demo_snapshot

class EventFeeds(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.db = Path(self.tmp.name) / 'test.db'
        initialize(self.db)

    def feeds(self, demo=False):
        with database(self.db) as db:
            return integration_feeds(db, demo=demo)

    def test_qr_flood_does_not_displace_amr(self):
        with database(self.db) as db:
            for i in range(12):
                log_event(db, 'demo_control', 'demo', f'AMR {i}')
        for i in range(25):
            save_scan(qr_demo_snapshot(i, 'DEMO-test'), self.db, source='demo_qr')
        feeds = self.feeds(True)
        self.assertEqual(len(feeds['amr']), 10)
        self.assertEqual(feeds['amr'][0]['message'], 'AMR 11')
        self.assertEqual(len(feeds['specimen']), 10)
        self.assertTrue(all(e['kind'] == 'qr_saved' for e in feeds['specimen']))
        self.assertEqual(self.feeds(), {'amr': [], 'specimen': []})

    def test_real_events_group(self):
        with database(self.db) as db:
            log_event(db, 'emergency_stop', 'amr_result', '정지 성공')
            log_event(db, 'amr_command', 'amr_web', '호출 요청')
        for i in range(6):
            save_event({'event_id': str(i), 'stage': i, 'message': str(i)}, self.db)
        save_event({'event_id': 'override', 'stage': 3, 'message': '검사 시작', 'event_group': 'specimen'}, self.db)
        save_event({'event_id': 'explicit', 'message': 'AMR 도착', 'event_group': 'amr'}, self.db)
        save_event({'event_id': 'old', 'message': '기타 공정'}, self.db)
        with self.assertRaises(ValueError):
            save_event({'event_id': 'bad', 'message': 'bad', 'event_group': 'invalid'}, self.db)
        feeds = self.feeds()
        self.assertEqual({e['message'] for e in feeds['amr']}, {'정지 성공','호출 요청','1','2','3','AMR 도착'})
        self.assertEqual({e['message'] for e in feeds['specimen']}, {'0','4','5','검사 시작','기타 공정'})
        self.assertEqual(self.feeds(True), {'amr': [], 'specimen': []})

    def test_demo_stage_group(self):
        _, history, _ = demo_snapshot(STAGES, 43)
        feeds = merge_feeds(history, self.feeds(True))
        self.assertEqual([e['kind'] for e in feeds['amr']], ['inspecting','transporting','loaded'])
        self.assertEqual([e['kind'] for e in feeds['specimen']], ['completed','awaiting_placement'])
        fields = api_fields(feeds)
        self.assertEqual(len(fields['recent_events']),5)
        self.assertEqual(fields['amr_events'], feeds['amr'])
        self.assertEqual(fields['specimen_events'], feeds['specimen'])

if __name__ == '__main__':
    unittest.main(verbosity=2)
