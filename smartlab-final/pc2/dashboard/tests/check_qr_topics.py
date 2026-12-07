import json,sys,types,tempfile,time,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
class Msg:
    def __init__(self,data=None): self.data=data
class Pub:
    def __init__(self):self.messages=[];self.count=1
    def publish(self,msg):self.messages.append(msg)
    def get_subscription_count(self):return self.count
class Node:
    def __init__(self,name):self.pubs={};self.subs={};self.timers={};self.warnings=[]
    def create_publisher(self,typ,name,q):self.pubs[name]=Pub();return self.pubs[name]
    def create_subscription(self,typ,name,cb,q):self.subs[name]=cb;return cb
    def create_timer(self,period,cb):self.timers[period]=cb
    def get_logger(self):return types.SimpleNamespace(warning=self.warnings.append,info=lambda m:None)
for name,attrs in {'rclpy':{},'rclpy.node':{'Node':Node},'rclpy.executors':{'SingleThreadedExecutor':object},'std_msgs':{},'std_msgs.msg':{'String':Msg}}.items():
    module=types.ModuleType(name);module.__dict__.update(attrs);sys.modules[name]=module
from topic_demo import DummyAmr, WebBridge, STATUS, REQUEST
from qr_demo_data import DEMO_QR_TOPIC, DEMO_RESULT_TOPIC, RESULTS
from qr_receiver import Receiver
from integration_store import database,load_scans,QR_TOPIC,RESULT_TOPIC
from demo_data import CYCLE
class TestTopics(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.db=Path(self.tmp.name)/'test.db';self.pub=DummyAmr();self.bridge=WebBridge(self.db);self.start=self.pub.scenario.started
        self.delivered={DEMO_QR_TOPIC:0,DEMO_RESULT_TOPIC:0}
    def tick(self,seconds):
        now=self.start+seconds;state=self.pub.scenario.snapshot(now);self.pub.sync_specimen(state,now)
        for topic in self.delivered:
            msgs=self.pub.pubs[topic].messages
            for msg in msgs[self.delivered[topic]:]:self.bridge.subs[topic](msg)
            self.delivered[topic]=len(msgs)
        return state
    def rows(self,demo=True):
        with database(self.db) as db:return load_scans(db,demo=demo)
    def test_contract(self):
        self.assertEqual(set(self.pub.pubs),{STATUS,DEMO_QR_TOPIC,DEMO_RESULT_TOPIC});self.assertEqual(set(self.bridge.subs),{STATUS,DEMO_QR_TOPIC,DEMO_RESULT_TOPIC});self.assertIn(REQUEST,self.pub.subs)
        self.pub.on_tick();self.bridge.on_status(self.pub.pubs[STATUS].messages[-1]);self.assertIsNotNone(self.bridge.snapshot()[0])
    def test_cycle_and_reject(self):
        for i in range(6):
            t=i*CYCLE;self.tick(t);self.assertIsNone(self.rows()[0]['exam_result']);self.tick(t+28);self.assertIsNone(self.rows()[0]['exam_result']);self.tick(t+35.9);self.assertIsNone(self.rows()[0]['exam_result']);self.tick(t+36);self.assertEqual(self.rows()[0]['exam_result'],RESULTS[i]);self.assertEqual(len(self.rows()),i+1)
        original=self.rows();self.bridge.on_qr(Msg('{bad json'));self.bridge.on_result(Msg('{}'));self.assertEqual(self.rows(),original)
    def test_stop_pauses_result(self):
        self.tick(0);self.tick(20);self.pub.scenario.command('stop',self.start+20);self.tick(60);self.assertIsNone(self.rows()[0]['exam_result']);self.pub.scenario.command('resume',self.start+60);self.tick(75);self.assertIsNone(self.rows()[0]['exam_result']);self.tick(76);self.assertEqual(self.rows()[0]['exam_result'],'A-1')
    def test_call_aborts_result(self):
        self.tick(0);self.tick(20);self.pub.scenario.command('stop',self.start+20);self.pub.scenario.command('call',self.start+20);self.tick(21);self.assertIsNone(self.rows()[0]['exam_result']);self.tick(45);self.assertEqual(len(self.rows()),2);self.assertTrue(all(r['exam_result'] is None for r in self.rows()))
    def test_no_subscriber_and_late_join(self):
        self.pub.qr_publisher.count=0;self.tick(0);self.tick(36);self.assertEqual(self.rows(),[]);self.pub.qr_publisher.count=1;self.tick(37);self.tick(38);self.assertEqual(self.rows()[0]['exam_result'],'A-1')
    def test_b_destination(self):
        state=self.tick(3*CYCLE+20);self.assertEqual(state[2]['destination'],'검사실 B');self.assertEqual(self.rows()[0]['exam_type'],'B');self.tick(3*CYCLE+36);self.assertEqual(self.rows()[0]['exam_result'],'B-1')
    def test_real_receiver(self):
        self.tick(0);msg=self.pub.pubs[DEMO_QR_TOPIC].messages[-1];r=Receiver(self.db,QR_TOPIC,'/smart_lab/events');r.subs[QR_TOPIC](msg);r.subs[QR_TOPIC](msg);self.assertEqual(len(self.rows(False)),1);self.assertIsNone(self.rows(False)[0]['exam_result'])
        self.tick(36);r.subs[RESULT_TOPIC](self.pub.pubs[DEMO_RESULT_TOPIC].messages[-1]);self.assertEqual(self.rows(False)[0]['exam_result'],'A-1')
        r.subs['/smart_lab/events'](Msg(json.dumps({'event_id':'x','message':'완료','stage':5})))
        with database(self.db) as db:self.assertEqual(db.execute('SELECT stage FROM live_process').fetchone()[0],5)
if __name__=='__main__':unittest.main(verbosity=2)
