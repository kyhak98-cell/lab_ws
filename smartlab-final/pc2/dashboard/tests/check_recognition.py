"""Snapshot storage and event feed tests, independent of ROS/Flask."""
import base64, json, sys, tempfile, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration_store import initialize, database
from specimen_photo import save_recognition, read_recognition
from event_views import integration_feeds

BASE = Path(__file__).resolve().parents[1]

def payload(token, red, blue, filename):
    return dict(id=token, phase='stopped', slots=['RED']*red+['BLUE']*blue+['EMPTY']*(12-red-blue), red_count=red, blue_count=blue, image_b64=base64.b64encode((BASE/'samples'/filename).read_bytes()).decode())

class RecognitionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.db = Path(self.tmp.name)/'test.db'; initialize(self.db)
        self.a=payload('rack1',4,4,'specimen_photo_test.jpg')
        self.b=payload('rack2',2,5,'specimen_photo_test2.jpg')
    def test_no_photo(self):
        with self.assertRaises(FileNotFoundError): read_recognition(self.db)
    def test_replace_and_history(self):
        self.assertTrue(save_recognition(self.a,self.db)); first=read_recognition(self.db)
        self.assertTrue(save_recognition(self.b,self.db)); second=read_recognition(self.db)
        self.assertEqual(first[4:],(4,4));self.assertEqual(second[4:],(2,5));self.assertNotEqual(first[0],second[0]);self.assertEqual(second[2],base64.b64decode(self.b['image_b64']))
        with database(self.db) as db:
            feeds=integration_feeds(db,demo=False)
            self.assertEqual(len(feeds['amr']),0)
            self.assertEqual([e['message'] for e in feeds['specimen']],['검체 랙 인식 · 빨간색 2개 / 파란색 5개','검체 랙 인식 · 빨간색 4개 / 파란색 4개'])
            self.assertEqual(db.execute('SELECT COUNT(*) FROM latest_vision_recognition').fetchone()[0],1)
    def test_duplicate(self):
        save_recognition(self.a,self.db);save_recognition(self.b,self.db);second=read_recognition(self.db)
        self.assertFalse(save_recognition(self.a,self.db));self.assertEqual(read_recognition(self.db),second)
    def test_invalid_keeps_previous(self):
        save_recognition(self.a,self.db); first=read_recognition(self.db)
        for bad in [dict(self.b,red_count=3),dict(self.b,slots=['UNKNOWN']*12),dict(self.b,phase='table_red'),dict(self.b,image_b64='!!!!'),dict(self.b,slots=[]),dict(self.b,image_b64=base64.b64encode(b'not image').decode())]:
            with self.assertRaises((ValueError,OSError)):save_recognition(bad,self.db)
            self.assertEqual(read_recognition(self.db),first)
    def test_unchanged_not_retransmitted(self):
        save_recognition(self.a,self.db); first=read_recognition(self.db)
        self.assertIsNone(read_recognition(self.db,lambda etag:etag==first[0])[2])
    def test_mock_receiver(self):
        from check_qr_topics import Receiver, Msg, QR_TOPIC
        from specimen_photo import PHOTO_TOPIC
        receiver=Receiver(self.db,QR_TOPIC,'/smart_lab/events')
        receiver.subs[PHOTO_TOPIC](Msg(json.dumps(self.a)))
        self.assertEqual(read_recognition(self.db)[4:],(4,4))
        receiver.subs[PHOTO_TOPIC](Msg(json.dumps(dict(self.b,red_count=9))))
        self.assertTrue(receiver.warnings)
        self.assertEqual(read_recognition(self.db)[4:],(4,4))
    def test_producer_roundtrip(self):
        hospital=BASE.parents[1]/'isaacpjt/hospital'
        if not hospital.is_dir(): self.skipTest('PC1 source not in standalone PC2 package')
        import cv2, numpy as np
        sys.path.insert(0,str(hospital))
        from recognition_snapshot import encode_snapshot, TOPIC
        from specimen_photo import PHOTO_TOPIC
        self.assertEqual(TOPIC, PHOTO_TOPIC)
        # Artificial frame with known final Vision slot states; do not run YOLO here.
        frame=np.full((720,1280,3),80,np.uint8)
        result={'id':'pc1-test','slots':[{'state':s} for s in ['RED']*6+['BLUE']*4+['EMPTY']*2]}
        data=json.loads(encode_snapshot(result,frame)); self.assertEqual((data['red_count'],data['blue_count']),(6,4))
        self.assertTrue(save_recognition(data,self.db));self.assertEqual(read_recognition(self.db)[4:],(6,4));self.assertTrue(np.all(frame==80))
        from app import create_app
        client = create_app(self.db).test_client()
        response = client.get('/api/specimen/photo')
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.headers['X-Photo-Red-Count'], '6')
        self.assertEqual(response.headers['X-Photo-Blue-Count'], '4')
        self.assertEqual(response.data, base64.b64decode(data['image_b64']))

if __name__=='__main__': unittest.main()
