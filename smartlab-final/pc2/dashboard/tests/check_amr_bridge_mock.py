"""Isolated bridge tests with fake ROS types; not a DDS integration test."""
import sys
import types
import tempfile
from pathlib import Path
import unittest
import json
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

class Msg:
    def __init__(self,data=None): self.data=data
class Response:
    success=False
    message=''
class Trigger:
    Request=Msg
    Response=Response
class SetBool(Trigger): pass
class Bool(Msg): pass
class Int32(Msg): pass
class Future:
    def __init__(self,value): self.value=value
    def done(self): return True
    def result(self): return self.value
    def cancel(self): pass
class Pub:
    def __init__(self): self.messages=[]; self.count=1
    def publish(self,msg): self.messages.append(msg.data)
    def get_subscription_count(self): return self.count
class Client:
    def __init__(self): self.ready=True; self.state=None
    def service_is_ready(self): return self.ready
    def call_async(self,req):
        r=Response(); r.success=True; r.message=json.dumps(self.state); return Future(r)
class Node:
    def __init__(self,name): self.pubs={};self.servers={};self.client=None
    def create_publisher(self,typ,name,q): self.pubs[name]=(typ,Pub());return self.pubs[name][1]
    def create_service(self,typ,name,cb): self.servers[name]=(typ,cb);return cb
    def create_client(self,typ,name): assert typ is Trigger and name=='/amr/web_status';self.client=Client();return self.client
    def create_timer(self,*args): pass
    def get_logger(self): return types.SimpleNamespace(error=lambda msg:None)
for name,attrs in {'rclpy':{},'rclpy.node':{'Node':Node},'rclpy.executors':{'SingleThreadedExecutor':object},'std_msgs':{},'std_msgs.msg':{'Bool':Bool,'Int32':Int32},'std_srvs':{},'std_srvs.srv':{'SetBool':SetBool,'Trigger':Trigger}}.items():
    module=types.ModuleType(name);module.__dict__.update(attrs);sys.modules[name]=module
from live_controls import LiveControls, RESULT_LABELS
from integration_store import initialize, database

class Test(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.db=Path(self.tmp.name)/'test.db';initialize(self.db)
        self.node=LiveControls(self.db)
    def state(self,**kwargs):
        state=dict(emergency_stop=False,stop_confirmed=False,resume_pending=False,uncertain_goal=False,navigation_state='IDLE',active_stop=None,pending_stop=None,paused_stop=None,results={});state.update(kwargs)
        self.node.client.state=state
        # reset pre-existing in-flight sample; issue/read fresh service sample.
        self.node._query=None;self.node._poll_status();self.node._poll_status()
    def test_contract_and_stop_resume(self):
        n=self.node
        self.assertEqual(set(n.pubs),{'/amr/emergency_stop','/call_room','/lab_id'})
        self.assertEqual(set(n.servers),{f'/web/amr/{x}_result' for x in RESULT_LABELS})
        self.assertFalse(n.status()['reset_ready']);self.assertFalse(n.status()['lab_ready'])
        self.state(active_stop='LabA',navigation_state='NAVIGATING')
        self.assertFalse(n.status()['lab_ready'])
        self.assertEqual(n.command('stop')[0],202);self.assertEqual(n._stop_pub.messages,[True]);self.assertFalse(n.status()['reset_ready'])
        self.state(emergency_stop=True,stop_confirmed=False,paused_stop='LabA');self.assertEqual(n.status()['pending'],'stop')
        self.state(emergency_stop=True,stop_confirmed=True,paused_stop='LabA',results={'emergency_stop':{'sequence':1,'success':True}})
        self.assertTrue(n.status()['reset_ready']);self.assertEqual(n.command('resume')[0],202);self.assertEqual(n._stop_pub.messages,[True,False]);self.assertFalse(n.status()['reset_ready'])
        self.state(active_stop='LabA',results={'emergency_resume':{'sequence':2,'success':True}});self.assertIsNone(n.status()['pending']);self.assertFalse(n.status()['reset_ready'])
    def test_destinations(self):
        n=self.node;self.state();self.assertEqual(n.command('lab_a')[0],202);self.assertEqual(n._lab_pub.messages,[1]);self.state(active_stop='LabA');self.assertIsNone(n.status()['pending']);self.assertEqual(n.command('lab_b')[0],409)
        self.state();self.assertEqual(n.command('lab_b')[0],202);self.assertEqual(n._lab_pub.messages,[1,2]);self.state(active_stop='LabB');self.assertEqual(n.command('call')[0],202);self.assertEqual(n._call_pub.messages,[True]);self.state(pending_stop='Room',results={'call_room':{'sequence':1,'success':True}});self.assertIsNone(n.status()['pending'])
    def test_call_while_stopped_no_resume(self):
        self.state(emergency_stop=True,stop_confirmed=True);n=self.node;self.assertEqual(n.command('call')[0],202);self.assertEqual(n._stop_pub.messages,[]);self.state(emergency_stop=True,stop_confirmed=True,paused_stop='Room',results={'call_room':{'sequence':1,'success':True}});self.assertTrue(n.status()['reset_ready'])
    def test_result_failure_is_acknowledged(self):
        n=self.node
        for kind in RESULT_LABELS:
            typ,cb=n.servers[f'/web/amr/{kind}_result'];self.assertIs(typ,SetBool)
            self.assertTrue(cb(Msg(False),Response()).success)
        with database(self.db) as db:
            self.assertEqual(db.execute('SELECT COUNT(*) FROM integration_events WHERE source="amr_result"').fetchone()[0],4)
            self.assertIn('미확인',db.execute('SELECT message FROM integration_events WHERE kind="emergency_stop"').fetchone()[0])
    def test_timeout_and_stop_recovery(self):
        n=self.node;self.state();n.command('lab_a');n._pending['deadline']=time.monotonic()-1;n._poll_status();self.assertFalse(n.status()['lab_ready']);self.assertTrue(n.status()['stop_ready']);self.assertEqual(n.command('stop')[0],202);self.state(emergency_stop=True,stop_confirmed=True);self.assertTrue(n.status()['reset_ready'])
    def test_stale_and_no_subscriber(self):
        n=self.node;self.state();n._received=time.monotonic()-10;self.assertFalse(n.status()['lab_ready']);self.assertTrue(n.status()['stop_ready']);n._stop_pub.count=0;self.assertFalse(n.status()['stop_ready']);self.assertEqual(n.command('stop')[0],409)
    def test_stop_can_interrupt_resume(self):
        n=self.node;self.state(emergency_stop=True,stop_confirmed=True);n.command('resume');self.assertEqual(n.command('stop')[0],202);self.assertEqual(n._stop_pub.messages,[False,True])
if __name__=='__main__': unittest.main(verbosity=2)
