import copy
import json
from pathlib import Path
import unittest
from openarm_motion.engine import Engine
from openarm_motion.protocol import mit,command
from openarm_motion.trajectory import Trajectory,coefficients,evaluate,certified_within
from openarm_motion.session import Session

CONFIG=json.loads((Path(__file__).resolve().parents[1]/'openarm_motion_pc/log/settings.json').read_text())


class Clock:
    def __init__(self):self.t=100.
    def __call__(self):return self.t


class IO:
    def __init__(self,clock):
        self.clock=clock;self.frames=[];self.fail_enable=None
        self.motors={n:dict(q=.04 if 'finger' not in n else (-.1 if '_right_' in n else .1),v=0.,torque=0.,status=0,time=clock(),confirmed=True,bus_ok=True,external=False,mos_temp=25,rotor_temp=25) for n in CONFIG['joints']}
    def state(self):return copy.deepcopy(self.motors)
    def enable(self,n):
        if n==self.fail_enable:raise RuntimeError('CAN failed')
        self.frames.append(('enable',n));self.motors[n]['status']=1
    def disable(self,n):self.frames.append(('disable',n));self.motors[n]['status']=0
    def command(self,n,q,v,g):self.frames.append(('command',n,q,v,g))
    def fresh(self):
        for m in self.motors.values():m['time']=self.clock()


def data(q=.04,delta=.02,T=2.):
    names=CONFIG['arm_names'][:7]
    return dict(joint_names=names,points=[dict(time=0.,positions=[q]*7),dict(time=T,positions=[q+delta]*7)])


class TrajectoryTests(unittest.TestCase):
    def test_subdivision_certifies_real_curve_without_relaxing_bounds(self):
        # Initial quintic acceleration transition has controls [0,3a,0,a]
        # but a true maximum near 1.374a. Coarse hulls reject valid motion.
        self.assertTrue(certified_within([0.,1.05,0.,.35],-.6,.6))
        self.assertFalse(certified_within([0.,1.8,0.,.6],-.6,.6))
        self.assertFalse(certified_within([0.,2.,2.,0.],-1.,1.))
    def test_subdivision_agrees_with_independent_dense_evaluation(self):
        import math,random
        rng=random.Random(1475)
        for degree in [3,4,5]:
            for _ in range(40):
                control=[rng.uniform(-2,2) for _ in range(degree+1)]
                values=[sum(math.comb(degree,k)*x*(i/1000)**k*(1-i/1000)**(degree-k) for k,x in enumerate(control)) for i in range(1001)]
                lo,hi=min(values),max(values)
                self.assertTrue(certified_within(control,lo-.01,hi+.01))
                self.assertFalse(certified_within(control,lo+.01,hi-.01))
    def test_quintic_endpoint_position_velocity_acceleration(self):
        c=coefficients(.2,.03,.01,.4,-.02,-.03,2.)
        for actual,expected in [(evaluate(c,0,2.),(.2,.03,.01)),(evaluate(c,1,2.),(.4,-.02,-.03))]:
            for a,b in zip(actual,expected):self.assertAlmostEqual(a,b,places=12)
    def test_whole_segment_position_velocity_acceleration_bounds(self):
        Trajectory(data(),CONFIG)
        for payload in [data(delta=4),data(delta=.1,T=.1),data(delta=.1,T=.5)]:
            with self.assertRaises(ValueError):Trajectory(payload,CONFIG)
    def test_nan_duplicate_missing_and_time_rejected(self):
        for mode in ['nan','duplicate','missing','time','end_velocity']:
            d=data()
            if mode=='nan':d['points'][1]['positions'][0]=float('nan')
            if mode=='duplicate':d['joint_names'][1]=d['joint_names'][0]
            if mode=='missing':d['points'][0]['positions'].pop()
            if mode=='time':d['points'][1]['time']=0
            if mode=='end_velocity':d['points'][1]['velocities']=[.1]*7
            with self.subTest(mode=mode),self.assertRaises(ValueError):Trajectory(d,CONFIG)
    def test_changed_start_rejected(self):
        p=Trajectory(data(),CONFIG)
        with self.assertRaises(ValueError):p.check_start({n:.2 for n in p.names})
    def test_zero_margin_allows_inward_recovery_only(self):
        d=data(delta=.02,T=3.);j=3
        d['points'][0]['positions'][j]=-.06;d['points'][1]['positions'][j]=.04
        Trajectory(d,CONFIG)
        d['points'][1]['positions'][j]=-.01
        with self.assertRaises(ValueError):Trajectory(d,CONFIG)
        d['points'][1]['positions'][j]=.04
        middle=copy.deepcopy(d['points'][0]);middle['time']=1.5;middle['positions'][j]=-.07
        d['points'].insert(1,middle)
        with self.assertRaises(ValueError):Trajectory(d,CONFIG)
    def test_start_margin_is_not_an_unbounded_relaxation(self):
        d=data(T=3.);d['points'][0]['positions'][3]=-.11
        with self.assertRaises(ValueError):Trajectory(d,CONFIG)
    def test_after_reentering_nominal_range_cannot_go_back_out(self):
        d=data(T=9.);start=copy.deepcopy(d['points'][0]);start['positions'][3]=-.06
        points=[start]
        for t,q in [(3.,.02),(6.,-.03),(9.,.04)]:
            p=copy.deepcopy(start);p['time']=t;p['positions'][3]=q;points.append(p)
        d['points']=points
        with self.assertRaises(ValueError):Trajectory(d,CONFIG)
    def test_mit_encoder_matches_original_zero_and_gains(self):
        self.assertEqual(mit(1,0,0,0,0,[12.5,45,54])[8:16].hex(),'7fff7ff0000007ff')
        self.assertEqual(mit(1,0,0,70,2.75,[12.5,45,54])[8:16].hex(),'7fff7ff23d8cc7ff')
        self.assertEqual(command(1,True)[8:16],b'\xff'*7+b'\xfc')
        self.assertEqual(command(1,False)[8:16],b'\xff'*7+b'\xfd')
        with self.assertRaises(ValueError):mit(1,20,0,70,2.75,[12.5,45,54])
    def test_canfd_commands_preserve_original_bitrate_switch_flag(self):
        for frame in [mit(1,.1,0,70,2.75,[12.5,45,54],True),command(1,True,True),command(1,False,True)]:
            self.assertEqual(len(frame),72);self.assertEqual(frame[4],8);self.assertEqual(frame[5],1)
        self.assertEqual(len(command(1,False)),16);self.assertEqual(command(1,False)[5],0)


class EngineTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.io=IO(self.clock);self.events=[]
        self.engine=Engine(self.io,CONFIG,lambda kind,**kw:self.events.append((kind,kw)),self.clock)
    def arm(self):
        self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        for _ in range(110):self.advance()
        self.assertEqual(self.engine.mode,'HOLD')
    def advance(self,dt=.01,ping=True):
        self.clock.t+=dt;self.io.fresh()
        if ping:self.engine.last_ping=self.clock()
        self.engine.tick()
    def test_initial_state_never_writes(self):
        for _ in range(30):self.advance()
        self.assertEqual(self.io.frames,[])
    def test_audit_failure_prevents_enable(self):
        def fail(*args,**kw):raise OSError('disk full')
        self.engine.emit=fail
        with self.assertRaises(OSError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        self.assertEqual(self.io.frames,[]);self.assertEqual(self.engine.mode,'DISABLED')
    def test_activation_uses_actual_pose_and_no_return_to_zero(self):
        self.arm();commands=[f for f in self.io.frames if f[0]=='command']
        self.assertTrue(commands)
        for f in commands:self.assertEqual(f[2],self.io.motors[f[1]]['q'])
        self.assertEqual(commands[0][-1],0.)
    def test_zero_side_margin_can_hold_measured_pose(self):
        self.io.motors['openarm_left_joint4']['q']=-.06
        self.io.motors['openarm_left_finger_joint1']['q']=-.03
        self.io.motors['openarm_right_finger_joint1']['q']=.02
        self.arm()
        self.assertEqual(self.engine.hold['openarm_left_joint4'],-.06)
    def test_failed_partial_enable_rolls_back(self):
        self.io.fail_enable=CONFIG['arm_names'][2]
        with self.assertRaises(RuntimeError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        self.assertEqual(self.engine.mode,'FAULT');self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_enabled_or_moving_motor_prevents_arming(self):
        for key,value in [('status',1),('v',.5),('external',True),('bus_ok',False),('mos_temp',75)]:
            self.setUp();self.io.motors[CONFIG['arm_names'][0]][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
            self.assertEqual(self.io.frames,[])
    def test_heartbeat_loss_disables_all(self):
        self.arm();self.advance(.66,ping=False)
        self.assertEqual(self.engine.mode,'FAULT');self.assertIn('heartbeat',self.engine.reason)
        self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_control_stall_disables_all(self):
        self.arm();self.advance(.13)
        self.assertEqual(self.engine.mode,'FAULT');self.assertIn('stalled',self.engine.reason)
    def test_stale_fault_and_tracking_error_disable(self):
        for mode in ['stale','fault','tracking']:
            self.setUp();self.arm();m=self.io.motors[CONFIG['arm_names'][0]]
            if mode=='stale':m['time']-=.5
            elif mode=='fault':m['status']=8
            else:m['q']+=.25
            self.engine.tick()
            with self.subTest(mode=mode):
                self.assertEqual(self.engine.mode,'FAULT');self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_cancel_holds_actual_pose_and_ends_goal(self):
        self.arm();self.engine.start('g',Trajectory(data(),CONFIG));self.advance()
        self.io.motors[CONFIG['arm_names'][0]]['q']=.045;self.engine.stop('g')
        self.assertEqual(self.engine.mode,'HOLD');self.assertEqual(self.engine.hold[CONFIG['arm_names'][0]],.045)
        self.assertTrue(any(k=='result' and v['status']=='canceled' for k,v in self.events))
    def test_no_trajectory_until_explicit_enable(self):
        with self.assertRaises(ValueError):self.engine.start('g',Trajectory(data(),CONFIG))
        self.assertEqual(self.io.frames,[])
    def test_position_only_command_matches_original_moveit_interface(self):
        self.arm();self.engine.start('position-only',Trajectory(data(delta=.08),CONFIG))
        for _ in range(80):self.advance()
        self.assertTrue(any(abs(v)>.01 for v in self.engine.diagnostics['trajectory_velocities'].values()))
        self.assertTrue(all(f[3]==0 for f in self.io.frames if f[0]=='command'))
    def test_goal_accuracy_is_informational_and_does_not_delay_completion(self):
        # Reproduce a static PD load error without pretending the simulated
        # joint perfectly tracks every command (the old simulator did).
        self.arm();self.engine.start('static-error',Trajectory(data(delta=.08),CONFIG))
        for _ in range(201):self.advance()
        self.assertEqual(self.engine.mode,'HOLD');self.assertIsNone(self.engine.goal)
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        self.assertFalse(any(f[0]=='disable' for f in self.io.frames))
        result=self.engine.last_result
        self.assertEqual(result['status'],'succeeded');self.assertEqual(result['mode'],'HOLD')
        self.assertEqual(result['completion_policy'],'command_timeline');self.assertTrue(result['accuracy_warning'])
        self.assertLess(result['diagnostics']['elapsed'],2.02)
        self.assertAlmostEqual(result['diagnostics']['max_error_rad'],.08)
        self.assertTrue(all(v==1 for v in result['diagnostics']['motor_status'].values()))
        self.assertAlmostEqual(self.engine.hold[CONFIG['arm_names'][0]],.12)
        for _ in range(100):self.advance()
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        self.assertAlmostEqual(self.engine.diagnostics['desired_positions'][CONFIG['arm_names'][0]],.12)
        # Informational precision must NOT weaken subsequent hardware protection.
        self.io.motors[CONFIG['arm_names'][0]]['status']=8;self.engine.tick()
        self.assertEqual(self.engine.mode,'FAULT')
        self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_small_residual_is_recorded_without_an_accuracy_warning(self):
        self.arm();self.engine.start('reached',Trajectory(data(delta=.02),CONFIG))
        for _ in range(210):self.advance()
        self.assertEqual(self.engine.last_result['status'],'succeeded')
        self.assertEqual(self.engine.last_result['mode'],'HOLD')
        self.assertFalse(self.engine.last_result['accuracy_warning'])
    def test_terminal_can_send_failure_cannot_report_success(self):
        self.arm();self.engine.start('failed-final-send',Trajectory(data(),CONFIG))
        for _ in range(199):self.advance()
        def fail(*args):raise OSError('CAN send failure at terminal sample')
        self.io.command=fail
        self.advance();self.advance()
        self.assertEqual(self.engine.mode,'FAULT')
        self.assertEqual(self.engine.last_result['status'],'aborted')
        self.assertFalse(any(k=='result' and v['status']=='succeeded' for k,v in self.events))
    def test_observed_velocity_guard_uses_the_configured_profile(self):
        self.arm();n=CONFIG['arm_names'][0]
        self.io.motors[n]['v']=1.2;self.advance()
        self.assertEqual(self.engine.mode,'HOLD')
        self.io.motors[n]['v']=CONFIG['joints'][n]['measured_velocity_limit']+.1;self.advance()
        self.assertEqual(self.engine.mode,'FAULT');self.assertIn('measured velocity',self.engine.reason)
    def test_result_logging_failure_cannot_prevent_disable(self):
        self.arm();self.engine.start('io-error',Trajectory(data(),CONFIG))
        def fail(*args,**kw):raise OSError('result channel failed')
        self.engine.emit=fail;self.engine.disable('test',fault=True)
        self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
        self.assertEqual(self.engine.mode,'FAULT')
    def test_control_capture_disk_failure_does_not_interrupt_motion(self):
        import tempfile
        from openarm_motion.recorder import TraceRecorder
        with tempfile.TemporaryDirectory() as folder:
            blocked=Path(folder)/'not_a_directory';blocked.write_text('blocked')
            recorder=TraceRecorder(blocked,CONFIG,lambda k,**v:self.events.append((k,v)),self.clock)
            self.engine.recorder=recorder
            try:
                self.arm();self.engine.start('log-error',Trajectory(data(),CONFIG))
                for _ in range(310):self.advance()
            finally:recorder.close()
            self.assertEqual(self.engine.mode,'HOLD');self.assertEqual(self.engine.last_result['status'],'succeeded')
            self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
            self.assertTrue(any(k=='trace_ready' and not v['ok'] for k,v in self.events))
    def test_hold_fault_keeps_two_seconds_of_pre_fault_capture(self):
        import gzip,tempfile
        from openarm_motion.recorder import TraceRecorder
        with tempfile.TemporaryDirectory() as folder:
            recorder=TraceRecorder(folder,CONFIG,lambda k,**v:self.events.append((k,v)),self.clock)
            self.engine.recorder=recorder
            try:
                self.arm()
                for _ in range(250):self.advance()
                self.io.motors[CONFIG['arm_names'][5]]['v']=2.1;self.advance()
            finally:recorder.close()
            self.assertEqual(self.engine.mode,'FAULT')
            event=next(v for k,v in self.events if k=='trace_ready' and v['ok'])
            with gzip.open(Path(folder)/event['filename'],'rt') as stream:rows=[json.loads(line) for line in stream]
            self.assertEqual(rows[0]['kind'],'fault');self.assertEqual(rows[-1]['samples'],200)
            self.assertAlmostEqual(rows[-2]['monotonic']-rows[1]['monotonic'],1.99)
            self.assertEqual(rows[-1]['result']['diagnostics']['actual_velocities'][CONFIG['arm_names'][5]],2.1)
    def test_fault_cannot_automatically_rearm(self):
        self.arm();self.advance(.7,ping=False)
        with self.assertRaises(ValueError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        self.engine.reset();self.assertEqual(self.engine.mode,'DISABLED')


class SessionLivenessTests(unittest.TestCase):
    def setUp(self):
        self.session=Session({},'/tmp/not_started.pyz',simulation=True)
        self.session.latest={};self.session.received=100.
    def test_recorded_wifi_gap_does_not_cancel_local_execution(self):
        from unittest.mock import patch
        with patch('openarm_motion.session.time.monotonic',return_value=100.347):
            self.assertFalse(self.session.fresh())  # Do not accept new commands.
            self.assertEqual(self.session.execution_link_error(),'')
    def test_sustained_feedback_loss_and_closed_transport_are_distinct(self):
        self.assertIn('停止',self.session.execution_link_error(now=100.66))
        self.session.error='SSH test disconnected';self.session.stop_event.set()
        self.assertEqual(self.session.execution_link_error(now=100.1),'SSH test disconnected')


if __name__=='__main__':unittest.main()
