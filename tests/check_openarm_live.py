"""Read-only acceptance against the running domain-192 live viewer.

Requires its environment.sh. Never publishes joint states or sends a motor command.
"""
import collections
import json
from pathlib import Path
import shlex
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.action.graph import get_action_names_and_types
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPositionFK, GetPlanningScene
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from openarm_live_pc.model import JOINT_NAMES, PinocchioModel, map_feedback
from check_openarm_console_live import CAPTURE

ROOT=Path(__file__).resolve().parents[1]


def stamp_key(stamp):return (stamp.sec,stamp.nanosec)


class Check(Node):
    def __init__(self):
        super().__init__('openarm_live_acceptance')
        self.data={key:collections.OrderedDict() for key in ['joint','raw','ee','tf']}
        self.counts=collections.Counter()
        self.create_subscription(JointState,'/joint_states',lambda m:self.save('joint',stamp_key(m.header.stamp),m),20)
        self.create_subscription(PoseArray,'/openarm/pinocchio_end_effectors',lambda m:self.save('ee',stamp_key(m.header.stamp),m),20)
        self.create_subscription(String,'/openarm/raw_motor_states',self.raw,20)
        self.create_subscription(TFMessage,'/tf',self.tf,50)

    def save(self,kind,key,msg):
        self.data[kind][key]=msg;self.counts[kind]+=1
        while len(self.data[kind])>50:self.data[kind].popitem(last=False)

    def raw(self,msg):
        value=json.loads(msg.data)
        self.save('raw',(value['stamp_sec'],value['stamp_nanosec']),value['snapshot'])

    def tf(self,msg):
        if msg.transforms:self.save('tf',stamp_key(msg.transforms[0].header.stamp),msg)

    def call(self,kind,name,request):
        client=self.create_client(kind,name)
        assert client.wait_for_service(timeout_sec=10),name
        future=client.call_async(request)
        rclpy.spin_until_future_complete(self,future,timeout_sec=10)
        assert future.done(),name
        return future.result()


def quaternion_rotation(q):return pin.Quaternion(q.w,q.x,q.y,q.z).matrix()


def main():
    rclpy.init();node=Check()
    log=ROOT/'openarm_live_pc/log'
    engine=PinocchioModel((log/'openarm_v2_live.urdf').read_text())
    args=['ssh','-T','-o','ControlPath=/tmp/openarm_s600_console_control','-o','BatchMode=yes',
          '-o','ConnectTimeout=6','-o','StrictHostKeyChecking=yes','sunrise@192.168.1.135']
    capture=subprocess.Popen(args+['python3 -u -c '+shlex.quote(CAPTURE)],stdout=subprocess.PIPE,text=True)
    report={'ok':False,'mode':'read_only','zero_or_enable_sent':False}
    try:
        assert capture.stdout.readline().strip()=='READY'
        start=time.monotonic()
        while time.monotonic()-start<8:rclpy.spin_once(node,timeout_sec=.1)
        common=set.intersection(*(set(d) for d in node.data.values()))
        assert len(common)>10,[(k,len(d)) for k,d in node.data.items()]
        key=max(common);js=node.data['joint'][key];raw=node.data['raw'][key]
        assert list(js.name)==JOINT_NAMES
        q,_,_,motors=map_feedback(raw)
        assert all(m['status']==0 and not m['enabled'] for m in motors.values()),motors
        np.testing.assert_array_equal(js.position,[q[n] for n in js.name])
        poses=engine.fk(q)
        for transform in node.data['tf'][key].transforms:
            expected=poses[transform.header.frame_id].inverse()*poses[transform.child_frame_id]
            t=transform.transform.translation;r=transform.transform.rotation
            np.testing.assert_allclose([t.x,t.y,t.z],expected.translation,atol=1e-12)
            np.testing.assert_allclose(quaternion_rotation(r),expected.rotation,atol=1e-12)
        for side,pose in zip(['left','right'],node.data['ee'][key].poses):
            expected=poses[f'openarm_{side}_ee_base_link']
            np.testing.assert_allclose([pose.position.x,pose.position.y,pose.position.z],expected.translation,atol=1e-12)
            np.testing.assert_allclose(quaternion_rotation(pose.orientation),expected.rotation,atol=1e-12)
        request=GetPositionFK.Request();request.header.frame_id='world'
        request.fk_link_names=engine.links;request.robot_state.joint_state=js
        fk=node.call(GetPositionFK,'/compute_fk',request)
        assert fk.error_code.val==1,fk.error_code
        max_position=max_rotation=0.
        for name,pose in zip(fk.fk_link_names,fk.pose_stamped):
            expected=poses[name];p=pose.pose.position
            max_position=max(max_position,float(np.max(np.abs(np.array([p.x,p.y,p.z])-expected.translation))))
            max_rotation=max(max_rotation,float(np.max(np.abs(quaternion_rotation(pose.pose.orientation)-expected.rotation))))
        assert max_position<1e-9 and max_rotation<1e-9,(max_position,max_rotation)
        request=GetParameters.Request();request.names=['allow_trajectory_execution','robot_description_semantic','disable_capabilities']
        params=node.call(GetParameters,'/move_group/get_parameters',request).values
        assert params[0].type==1 and params[0].bool_value is False
        semantic=ET.fromstring(params[1].string_value)
        groups={g.get('name'):g for g in semantic.findall('group')}
        assert {'left_arm','right_arm','both_arms'}<=set(groups)
        both=groups['both_arms']
        assert {g.get('name') for g in both.findall('group')}=={'left_arm','right_arm'} or len(both.findall('joint'))==14
        actions=get_action_names_and_types(node)
        assert not any('ExecuteTrajectory' in t or 'FollowJointTrajectory' in t or 'MoveGroup' in t for _,types in actions for t in types),actions
        request=GetPlanningScene.Request();request.components.components=PlanningSceneComponents.ROBOT_STATE
        scene=node.call(GetPlanningScene,'/get_planning_scene',request).scene
        assert set(JOINT_NAMES)<=set(scene.robot_state.joint_state.name)
        status=json.loads((log/'live_status.json').read_text())
        assert status['live'] and status['read_only_agent'] and time.time()-status['time']<2
        while time.monotonic()-start<35:rclpy.spin_once(node,timeout_sec=.1)
        wire=json.loads(capture.communicate(timeout=5)[0].strip().splitlines()[-1])
        assert all(v['queries']>100 and v['feedback']>100 and not v['other'] for v in wire.values()),wire
        report.update(ok=True,pinocchio=pin.__version__,motor_count=len(q),all_motors_disabled=True,
                      feedback_hz=round(node.counts['joint']/(time.monotonic()-start),2),
                      all_link_fk_max_position_error_m=max_position,all_link_fk_max_rotation_matrix_error=max_rotation,
                      moveit_groups=sorted(groups),trajectory_execution=False,action_servers=actions,
                      raw_mapping_exact=True,tf_and_ee_match=True,wire_audit=wire)
        print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
    finally:
        if capture.poll() is None:capture.terminate()
        (log/'live_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
