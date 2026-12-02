import copy
import unittest
import numpy as np
import pinocchio as pin
from openarm_motion.stream import Stream
from openarm_motion.engine import Engine
from openarm_motion.trajectory import Trajectory
from openarm_vr.control import controllers,relative_pose
from tests.test_openarm_motion import Clock,IO,CONFIG,data


class StreamTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.io=IO(self.clock);self.events=[]
        self.engine=Engine(self.io,CONFIG,lambda k,**v:self.events.append((k,v)),self.clock)
        self.q={n:m['q'] for n,m in self.io.motors.items()}
        self.stream=Stream('test',self.q,CONFIG,self.clock())
    def packet(self,seq=1):
        q=dict(self.q);names=CONFIG['arm_names'][:7]
        for n in names:q[n]+=.1
        return dict(token='test',sequence=seq,reference_monotonic=self.clock(),positions=q,active=names)
    def tick(self,dt=.01):
        self.clock.t+=dt;self.io.fresh();self.engine.last_ping=self.clock();self.engine.tick()
    def arm(self):
        self.engine.arm(self.q)
        for _ in range(110):self.tick()
    def test_wrong_session_replay_stale_and_nan_rejected(self):
        self.stream.update(self.packet(),self.clock())
        bad=[]
        for key,value in [('token','old'),('sequence',1),('reference_monotonic',self.clock()-.31)]:
            p=self.packet(2);p[key]=value;bad.append(p)
        p=self.packet(2);p['positions'][CONFIG['arm_names'][0]]=float('nan');bad.append(p)
        p=self.packet(2);p['active']=CONFIG['arm_names'][:3];bad.append(p)
        for p in bad:
            with self.assertRaises(ValueError):self.stream.update(p,self.clock())
    def test_continuous_position_velocity_and_held_other_arm(self):
        self.stream.update(self.packet(),self.clock());previous=dict(self.stream.q)
        for _ in range(160):
            self.clock.t+=.01;sample=self.stream.sample(self.clock())
            for n,(q,v,a) in sample.items():
                self.assertLessEqual(abs(q-previous[n]),CONFIG['joints'][n]['planning_velocity']*.01+1e-9)
                self.assertLessEqual(abs(v),CONFIG['joints'][n]['planning_velocity']+1e-9)
            for n in CONFIG['arm_names'][7:]:self.assertEqual(sample[n][0],self.q[n])
            previous={n:s[0] for n,s in sample.items()}
        self.assertAlmostEqual(previous[CONFIG['arm_names'][0]],self.q[CONFIG['arm_names'][0]]+.1,places=4)
    def test_release_freezes_last_command_not_measured_pose(self):
        self.stream.update(self.packet(),self.clock());self.clock.t+=.01;self.stream.sample(self.clock())
        held=dict(self.stream.q);p=self.packet(2);p['active']=[];self.stream.update(p,self.clock())
        self.clock.t+=.01;sample=self.stream.sample(self.clock())
        self.assertEqual({n:s[0] for n,s in sample.items()},held)
    def test_source_timeout_keeps_motors_enabled_and_invalidates_stream(self):
        self.arm();self.engine.start_stream('test')
        self.engine.stream.update(self.packet(),self.clock())
        for _ in range(31):self.tick()
        self.assertEqual(self.engine.mode,'HOLD');self.assertIsNone(self.engine.stream)
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        self.assertFalse(any(f[0]=='disable' for f in self.io.frames))
        with self.assertRaises(ValueError):self.engine.start('batch',Trajectory(data(q=.2),CONFIG))
    def test_vr_does_not_bypass_explicit_enable_or_hardware_faults(self):
        with self.assertRaises(ValueError):self.engine.start_stream('test')
        self.assertEqual(self.io.frames,[])
        self.arm();self.engine.start_stream('test')
        self.io.motors[CONFIG['arm_names'][0]]['status']=8;self.tick()
        self.assertEqual(self.engine.mode,'FAULT');self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_zero_side_margin_can_only_recover_inward(self):
        n='openarm_left_joint4';q=dict(self.q);q[n]=-.06
        stream=Stream('test',q,CONFIG,self.clock());p=self.packet();p['positions'][n]=-.03
        stream.update(p,self.clock())
        p['sequence']=2;p['positions'][n]=-.07
        with self.assertRaises(ValueError):stream.update(p,self.clock())


class MappingTests(unittest.TestCase):
    def test_regrip_has_no_pose_jump_in_any_reference_orientation(self):
        ctrl=pin.SE3(pin.exp3(np.array([.2,-.5,.1])),np.array([.2,.5,1.1]))
        robot=pin.SE3(pin.exp3(np.array([.4,.1,-.2])),np.array([.1,.2,.3]))
        out=relative_pose(ctrl,ctrl,robot)
        np.testing.assert_allclose(out.homogeneous,robot.homogeneous,atol=1e-12)
        moved=ctrl.copy();moved.translation+=np.array([.02,0,0]);out=relative_pose(moved,ctrl,robot)
        np.testing.assert_allclose(out.translation,robot.translation+np.array([.02,0,0]),atol=1e-12)
    def test_bad_pose_and_trigger_cannot_become_robot_targets(self):
        d=dict(role='controller',handedness='left',gripPose=dict(position=dict(x=0.,y=0.,z=1.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),gamepad=dict(buttons=[dict(value=0.,pressed=False),dict(value=0.,pressed=False)]))
        self.assertFalse(controllers(dict(devices=[d]))['left']['grip'])
        d['gripPose']['position']['x']=float('nan')
        with self.assertRaises(ValueError):controllers(dict(devices=[d]))


if __name__=='__main__':unittest.main()
