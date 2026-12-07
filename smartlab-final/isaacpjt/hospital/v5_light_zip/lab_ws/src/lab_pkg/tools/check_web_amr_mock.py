import sys, types, importlib.util, unittest
from pathlib import Path
from unittest.mock import patch
class NS(types.SimpleNamespace): pass
class Twist:
    def __init__(self): self.linear=NS(x=0.,y=0.,z=0.); self.angular=NS(x=0.,y=0.,z=0.)
class Future:
    def __init__(self): self.cb=None; self.value=None
    def add_done_callback(self, cb): self.cb=cb
    def result(self): return self.value
    def finish(self,v): self.value=v; self.cb(self)
class Handle:
    accepted=True
    def __init__(self): self.result_future=Future(); self.cancel_future=Future(); self.cancels=0
    def get_result_async(self): return self.result_future
    def cancel_goal_async(self): self.cancels+=1; return self.cancel_future
class GoalStatus:
    STATUS_SUCCEEDED=4; STATUS_CANCELED=5; STATUS_ABORTED=6
class Logger:
    def __getattr__(self,k): return lambda *a:None
class GoalNode:
    def __init__(self,*a): self.sent=[]; self.pub=[]; self.client=NS(server_is_ready=lambda:True)
    def get_logger(self): return Logger()
    def create_client(self,*a): return NS(service_is_ready=lambda:False)
    def create_publisher(self,*a): return NS(publish=self.pub.append)
    def create_subscription(self,*a): pass
    def create_service(self,*a): pass
    def create_timer(self,*a,**kw): pass
    def station_target(self,stop,yaw): return stop,0,0,0
    def submit_goal(self,*args): f=Future(); self.sent.append((args[0],f)); return f
class SetBool:
    class Request: pass
mods={'rclpy':{},'action_msgs.msg':{'GoalStatus':GoalStatus},'geometry_msgs.msg':{'Twist':Twist},'nav_msgs.msg':{'Odometry':object},'rclpy.clock':{'Clock':lambda **kw:None,'ClockType':NS(STEADY_TIME=1)},'rclpy.qos':{'qos_profile_sensor_data':None},'std_msgs.msg':{'Bool':object,'Int32':object},'std_srvs.srv':{'SetBool':SetBool,'Trigger':object},'lab_pkg.send_goal':{'GoalNode':GoalNode}}
with patch.dict(sys.modules,{k:types.ModuleType(k) for k in mods}):
    for k,v in mods.items(): vars(sys.modules[k]).update(v)
    spec=importlib.util.spec_from_file_location('listener',(Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1])/'lab_pkg/sign_goal_listener.py'); mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
class Tests(unittest.TestCase):
    def setUp(self): self.n=mod.SignGoalListener(); self.i=0
    def odom(self,v=0):
        self.i+=1; t=Twist(); t.linear.x=v; self.n.on_odom(NS(header=NS(stamp=NS(sec=self.i,nanosec=0)),twist=NS(twist=t)))
    def cmd(self,b): self.n.on_emergency(NS(data=b))
    def accept(self): h=Handle(); self.n.sent[-1][1].finish(h); return h
    def result(self,h,status): h.result_future.finish(NS(status=status,result=NS(error_code=1,error_msg='fail')))
    def confirm(self): self.odom(); self.odom(); self.n.tick()
    def test_stop_resume(self):
        self.n.request_stop('LabA'); h=self.accept(); self.cmd(True); self.assertTrue(self.n.estop); self.assertEqual(h.cancels,1)
        t=Twist();t.linear.x=.45; self.n.on_velocity(t); self.assertEqual(self.n.pub[-1].linear.x,0)
        self.confirm(); self.assertTrue(self.n.results['emergency_stop']['success']); self.cmd(False); self.n.tick(); self.assertEqual(len(self.n.sent),1)
        self.result(h,5); self.n.tick(); self.assertTrue(self.n.estop); self.assertEqual(self.n.sent[-1][0],'LabA'); self.accept(); self.assertFalse(self.n.estop)
        self.n.on_velocity(t); self.assertEqual(self.n.pub[-1].linear.x,.45)
    def test_room_arrival(self):
        self.n.on_call_room(NS(data=True)); self.assertEqual(self.n.sent[-1][0],'Room'); h=self.accept(); self.assertTrue(self.n.results['call_room']['success']); self.assertNotIn('call_room_arrival',self.n.results); self.result(h,4); self.assertTrue(self.n.results['call_room_arrival']['success'])
    def test_room_cancel_resume(self):
        self.n.request_stop('Room'); h=self.accept(); self.cmd(True); self.result(h,5); self.assertNotIn('call_room_arrival',self.n.results); self.confirm(); self.cmd(False); self.n.tick(); h=self.accept(); self.result(h,4); self.assertTrue(self.n.results['call_room_arrival']['success'])
    def test_stop_before_accept(self):
        self.n.request_stop('LabB'); self.cmd(True); h=self.accept(); self.assertEqual(h.cancels,1); self.result(h,5); self.assertEqual(self.n.paused_stop,'LabB')
    def test_no_odom_no_resume(self):
        self.cmd(True); self.cmd(False); self.n.resume_deadline=0; self.n.tick(); self.assertTrue(self.n.estop); self.assertFalse(self.n.results['emergency_resume']['success'])
    def test_busy_call(self):
        self.n.request_stop('LabA'); h=self.accept(); self.n.request_stop('Room')
        self.assertTrue(self.n.results['call_room']['success']); self.assertNotIn('call_room_arrival',self.n.results)
        self.assertEqual(h.cancels,1); self.assertEqual(len(self.n.sent),1)
        t=Twist(); t.linear.x=.45; self.n.on_velocity(t); self.assertEqual(self.n.pub[-1].linear.x,0)
        self.result(h,5); self.assertEqual(self.n.sent[-1][0],'Room'); self.assertTrue(self.n.switching_room)
        h=self.accept(); self.assertFalse(self.n.switching_room); self.result(h,4)
        self.assertTrue(self.n.results['call_room_arrival']['success'])
    def test_call_before_lab_accept(self):
        self.n.request_stop('LabB'); self.n.request_stop('Room'); h=self.accept(); self.assertEqual(h.cancels,1)
        self.result(h,5); self.assertEqual(self.n.sent[-1][0],'Room'); self.accept()
    def test_call_while_estop(self):
        self.n.request_stop('LabA'); h=self.accept(); self.cmd(True); self.n.request_stop('Room')
        self.result(h,5); self.assertEqual(self.n.paused_stop,'Room'); self.assertTrue(self.n.estop)
        self.confirm(); self.cmd(False); self.n.tick(); self.assertEqual(self.n.sent[-1][0],'Room'); self.accept(); self.assertFalse(self.n.estop)
    def test_stop_during_switch(self):
        self.n.request_stop('LabB'); h=self.accept(); self.n.request_stop('Room'); self.cmd(True); self.result(h,5)
        self.assertEqual(self.n.paused_stop,'Room'); self.confirm(); self.cmd(False); self.n.tick(); self.assertEqual(self.n.sent[-1][0],'Room'); self.accept()
    def test_duplicate_call(self):
        self.n.request_stop('Room'); h=self.accept(); self.n.request_stop('Room'); self.assertEqual(len(self.n.sent),1); self.assertEqual(h.cancels,0)
    def test_room_failure(self):
        self.n.request_stop('Room'); self.n.sent[-1][1].finish(NS(accepted=False)); self.assertTrue(self.n.results['call_room']['success']); self.assertFalse(self.n.results['call_room_arrival']['success'])
    def test_switch_timeout(self):
        self.n.request_stop('LabA'); h=self.accept(); self.n.request_stop('Room'); self.n.pending_deadline=0; self.n.tick()
        self.assertTrue(self.n.estop); self.assertFalse(self.n.results['call_room_arrival']['success']); self.assertEqual(len(self.n.sent),1)
    def test_room_call_during_resume(self):
        self.n.request_stop('LabA'); h=self.accept(); self.cmd(True); self.result(h,5); self.confirm(); self.cmd(False); self.n.tick()
        self.n.request_stop('Room'); h=self.accept(); self.assertTrue(self.n.estop); self.assertEqual(h.cancels,1)
        self.result(h,5); self.n.tick(); self.assertEqual(self.n.sent[-1][0],'Room'); self.accept(); self.assertFalse(self.n.estop)

    def test_stop_during_resume(self):
        self.n.request_stop('LabA'); h=self.accept(); self.cmd(True); self.result(h,5); self.confirm(); self.cmd(False); self.n.tick(); self.cmd(True); h=self.accept(); self.assertTrue(self.n.estop); self.assertEqual(h.cancels,1)
    def test_reject_resume(self):
        self.n.request_stop('Room'); h=self.accept(); self.cmd(True); self.result(h,5); self.confirm(); self.cmd(False); self.n.tick(); self.n.sent[-1][1].finish(NS(accepted=False)); self.assertTrue(self.n.estop); self.assertFalse(self.n.results['emergency_resume']['success'])
    def test_idle_stop_resume(self):
        self.cmd(True); self.confirm(); self.cmd(False); self.n.tick(); self.assertFalse(self.n.estop); self.assertEqual(self.n.sent,[])
    def test_stop_confirmation_timeout(self):
        self.cmd(True); self.n.stop_deadline=0; self.n.tick(); self.assertFalse(self.n.results['emergency_stop']['success']); self.assertTrue(self.n.estop)
    def test_web_absent(self):
        self.cmd(True); self.confirm(); self.n.pump_web(mod.time.monotonic()+11); self.assertEqual(self.n.results['emergency_stop']['delivery'],'web_unavailable'); self.assertTrue(self.n.estop)
    def test_watchdog(self):
        self.n.last_input=0; self.n.tick(); self.assertEqual(self.n.pub[-1].linear.x,0)
    def test_status(self):
        self.cmd(True); self.confirm(); res=self.n.on_status(None,NS()); self.assertTrue(res.success); self.assertTrue(mod.json.loads(res.message)['stop_confirmed'])
if __name__=='__main__': unittest.main(argv=[sys.argv[0]],verbosity=2)
