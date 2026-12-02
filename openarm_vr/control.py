"""Relative-grip teleoperation using MoveIt's existing Pinocchio IK plugin.

The headset supplies poses only. Actual motor enable remains an operator action.
Every output candidate is checked against the independent MoveIt scene.
"""
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from moveit_msgs.msg import DisplayRobotState
from moveit_msgs.srv import GetPositionIK,GetStateValidity
from openarm_live_pc.model import PinocchioModel,JOINT_NAMES
from openarm_live_pc.feedback_node import pose_from_se3

ROOT=Path(__file__).resolve().parent
WORK=ROOT.parent


def controllers(data):
    result={}
    for d in data.get('devices',[]):
        side=d.get('handedness')
        if d.get('role')!='controller' or side not in ('left','right'):continue
        p=d.get('gripPose');buttons=(d.get('gamepad') or {}).get('buttons',[])
        if not p or len(buttons)<2:continue
        xyz=np.array([p['position'][k] for k in ['x','y','z']],dtype=float)
        xyzw=np.array([p['orientation'][k] for k in ['x','y','z','w']],dtype=float)
        if not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(xyzw)) or np.linalg.norm(xyz)>10 or not .5<np.linalg.norm(xyzw)<1.5:raise ValueError('手柄位姿无效')
        trigger=float(buttons[0].get('value',0))
        if not math.isfinite(trigger) or not 0<=trigger<=1:raise ValueError('手柄扳机数据无效')
        rotation=pin.Quaternion(xyzw/np.linalg.norm(xyzw)).matrix()
        result[side]=dict(pose=pin.SE3(rotation,xyz),grip=bool(buttons[1].get('pressed')),trigger=trigger)
    return result


def relative_pose(current,reference,robot_reference,scale=1.):
    return pin.SE3(current.rotation@reference.rotation.T@robot_reference.rotation,
                   robot_reference.translation+scale*(current.translation-reference.translation))


class Controller(Node):
    def __init__(self):
        super().__init__('openarm_vr_control');self.group=ReentrantCallbackGroup()
        self.config=json.loads((WORK/'openarm_motion_pc/log/settings.json').read_text())
        self.model=PinocchioModel((WORK/'openarm_motion_pc/log/robot.urdf').read_text())
        self.robot={};self.robot_received=0.;self.input={};self.input_received=0.
        self.enabled=False;self.refs={};self.seed=None;self.was_live=False;self.pending_release={'left','right'}
        self.message='等待 VR 手柄';self.error='';self.iterations=0;self.ik_ms=0.;self.check_ms=0.
        self.output_sequence=0
        self.generation=0;self.lock=threading.RLock();self.running=True;self.last_log=0.
        self.ik=self.create_client(GetPositionIK,'/compute_ik',callback_group=self.group)
        self.validity=self.create_client(GetStateValidity,'/openarm/check_state_validity',callback_group=self.group)
        self.output=self.create_client(SetBool,'/openarm/vr/output',callback_group=self.group)
        self.target=self.create_publisher(String,'/openarm/vr/target',1)
        self.preview=self.create_publisher(String,'/openarm/vr/preview',1)
        self.ghost=self.create_publisher(DisplayRobotState,'/openarm/vr/robot_state',1)
        self.status=self.create_publisher(String,'/openarm/vr/status',10)
        self.create_subscription(String,'/openarm/vr/input',self.on_input,1,callback_group=self.group)
        self.create_subscription(String,'/openarm/motion_status',self.on_robot,10,callback_group=self.group)
        self.create_service(SetBool,'/openarm/vr/enable',self.enable,callback_group=self.group)
        self.create_timer(.1,self.publish_status,callback_group=self.group)
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()

    def on_input(self,msg):
        try:
            data=json.loads(msg.data);age=time.monotonic()-data['received_monotonic']
            if not 0<=age<.2:return
            controllers(data)
            self.input=data;self.input_received=data['received_monotonic']
        except Exception as exc:self.error=str(exc)

    def on_robot(self,msg):self.robot=json.loads(msg.data);self.robot_received=time.monotonic()

    def call(self,client,request,timeout=.15):
        if not client.service_is_ready():raise RuntimeError('等待 MoveIt / S600 服务')
        future=client.call_async(request);done=threading.Event();future.add_done_callback(lambda _:done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future);raise TimeoutError('运动学或场景检查响应超时，保持')
        return future.result()

    def enable(self,request,response):
        try:
            with self.lock:
                self.generation+=1;self.enabled=False;self.refs={};self.seed=None;self.pending_release={'left','right'}
            if request.data:
                hands=controllers(self.input)
                if time.monotonic()-self.input_received>.2 or len(hands)!=2:raise ValueError('先进入 VR，确认左右手柄均有反馈')
                if any(d['grip'] or d['trigger']>.05 for d in hands.values()):raise ValueError('先松开两侧握持键和扳机，再开启 VR')
                if not self.robot.get('live') or self.robot.get('mode')!='HOLD':raise ValueError('先点击使能并等待 HOLD')
            reply=self.call(self.output,SetBool.Request(data=request.data),timeout=4.)
            if not reply.success:raise ValueError(reply.message)
            with self.lock:self.enabled=request.data
            response.success=True;response.message=reply.message
        except Exception as exc:response.success=False;response.message=str(exc)
        return response

    def valid(self,positions):
        req=GetStateValidity.Request();req.robot_state.joint_state.name=list(positions)
        req.robot_state.joint_state.position=list(positions.values())
        reply=self.call(self.validity,req)
        if not reply.valid:
            pairs=sorted({c.contact_body_1+' / '+c.contact_body_2 for c in reply.contacts})
            raise ValueError('碰撞或限位，保持：'+('；'.join(pairs) if pairs else '当前目标未通过场景检查'))

    def solve(self,side,pose,seed):
        req=GetPositionIK.Request();ik=req.ik_request;ik.group_name=side+'_arm'
        ik.ik_link_name=f'openarm_{side}_ee_base_link';ik.pose_stamped.header.frame_id='world'
        ik.pose_stamped.pose=pose_from_se3(pose);ik.timeout.nanosec=20_000_000
        ik.robot_state.joint_state.name=list(seed);ik.robot_state.joint_state.position=list(seed.values())
        ik.avoid_collisions=False
        reply=self.call(self.ik,req)
        if reply.error_code.val!=1:raise ValueError(('左' if side=='left' else '右')+'臂目标暂不可达，保持')
        q=dict(zip(reply.solution.joint_state.name,reply.solution.joint_state.position))
        return {f'openarm_{side}_joint{i}':q[f'openarm_{side}_joint{i}'] for i in range(1,8)}

    def step(self):
        now=time.monotonic();robot=self.robot;data=self.input
        if not robot.get('live') or now-self.robot_received>.3:raise RuntimeError('等待机械臂实时反馈')
        actual=robot['positions'];live=self.enabled and robot.get('mode')=='VR'
        if self.enabled and robot.get('mode') not in ('VR','HOLD'):
            self.enabled=False;live=False
        if now-self.input_received>.2:
            self.refs={};self.pending_release={'left','right'};self.message='手柄输入过期；VR 输出将自动保持';return
        hands=controllers(data);generation=self.generation
        command=(robot.get('diagnostics') or {}).get('desired_positions') or actual
        base=dict(command if live else actual)
        if self.seed is None or live!=self.was_live:
            self.seed=dict(base);self.refs={};self.was_live=live
        candidate=dict(base);active=[];errors=[];poses=self.model.fk(base)
        for side in ['left','right']:
            hand=hands.get(side)
            if hand is None or not hand['grip']:
                self.refs.pop(side,None)
                if hand is not None and not hand['grip']:self.pending_release.discard(side)
                continue
            if side in self.pending_release:continue
            if side not in self.refs:
                self.refs[side]=(hand['pose'],poses[f'openarm_{side}_ee_base_link'])
                for i in range(1,8):self.seed[f'openarm_{side}_joint{i}']=base[f'openarm_{side}_joint{i}']
            desired=relative_pose(hand['pose'],*self.refs[side])
            try:
                solved=self.solve(side,desired,self.seed)
                delta=max(abs(v-base[n]) for n,v in solved.items())
                fraction=min(1.,.12/max(delta,1e-9))
                for n,v in solved.items():candidate[n]=base[n]+fraction*(v-base[n])
                active.extend(solved)
                finger=f'openarm_{side}_finger_joint1'
                # Same V2 meaning as the original PC: 0 closed, +/-pi/4 open.
                goal=(1-hand['trigger'])*(.7854 if side=='left' else -.7854)
                candidate[finger]=base[finger]+max(-.12,min(.12,goal-base[finger]));active.append(finger)
                self.seed.update(solved)
            except Exception as exc:errors.append(str(exc))
        self.ik_ms=(time.monotonic()-now)*1000;check_started=time.monotonic()
        if active:
            # Sample both measured-to-target and last-command-to-target paths.
            # This is a sampled scene guard, not continuous swept-volume proof.
            self.valid(candidate)
            for origin in [actual,base]:self.valid({n:(origin[n]+candidate[n])/2 for n in candidate})
        self.check_ms=(time.monotonic()-check_started)*1000
        if generation!=self.generation or time.monotonic()-data['received_monotonic']>.2:return
        if not active and not live:candidate=dict(actual)
        self.preview.publish(String(data=json.dumps(dict(monotonic=time.monotonic(),positions=candidate))))
        ghost=DisplayRobotState();ghost.state.joint_state.name=list(candidate);ghost.state.joint_state.position=list(candidate.values());self.ghost.publish(ghost)
        if live:
            self.output_sequence+=1
            self.target.publish(String(data=json.dumps(dict(monotonic=time.monotonic(),token=robot.get('vr_token'),
                sequence=self.output_sequence,positions=candidate,active=active))))
        self.message='；'.join(errors) if errors else ('真机 VR 跟随' if live else '仅预览：握持手柄查看目标')
        self.error='';self.iterations+=1
        if time.monotonic()-self.last_log>.05:
            with (ROOT/'log/targets.jsonl').open('a') as f:
                f.write(json.dumps(dict(time=time.time(),live=live,sequence=data['sequence'],active=active,
                    positions=candidate,ik_ms=self.ik_ms,check_ms=self.check_ms,message=self.message),ensure_ascii=False)+'\n')
            self.last_log=time.monotonic()

    def loop(self):
        while self.running:
            start=time.monotonic()
            try:
                with self.lock:self.step()
            except Exception as exc:self.error=str(exc)
            time.sleep(max(.002,.025-(time.monotonic()-start)))

    def publish_status(self):
        try:hands=controllers(self.input)
        except Exception:hands={}
        now=time.monotonic();connected=now-self.input_received<.2
        if self.enabled and self.was_live and self.robot.get('mode')!='VR':self.enabled=False
        report=dict(time=time.time(),connected=connected,age_ms=(now-self.input_received)*1000 if self.input_received else None,
            enabled=self.enabled,robot_mode=self.robot.get('mode','DISCONNECTED'),simulation=self.robot.get('simulation'),
            message=self.error or self.message,grips={s:d['grip'] for s,d in hands.items()},
            triggers={s:d['trigger'] for s,d in hands.items()},frames=self.input.get('sequence',0),iterations=self.iterations,
            ik_ms=self.ik_ms,check_ms=self.check_ms,
            ready=connected and len(hands)==2 and not any(d['grip'] or d['trigger']>.05 for d in hands.values()) and self.robot.get('mode')=='HOLD')
        self.status.publish(String(data=json.dumps(report,ensure_ascii=False)))
        p=ROOT/'log/control.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));tmp.replace(p)


def main():
    rclpy.init();node=Controller();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.running=False;node.thread.join(timeout=1.)
        # S600's independent stream watchdog freezes the last command if this
        # process disappears. The existing SSH motor watchdog is unchanged.
        executor.shutdown(timeout_sec=1.);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
