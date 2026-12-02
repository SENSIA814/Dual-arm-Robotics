"""ROS 2 action/service bridge to the S600 local trajectory supervisor."""
import json
import math
from pathlib import Path
import threading
import time
import uuid

import rclpy
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor,ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker,MarkerArray
from moveit_msgs.srv import GetStateValidity

from openarm_live_pc.model import PinocchioModel,JOINT_NAMES,map_feedback
from openarm_live_pc.feedback_node import pose_from_se3
from .session import Session
from .trajectory import Trajectory
from .feedback import motor_table


def trajectory_data(msg):
    return dict(joint_names=list(msg.joint_names),points=[dict(positions=list(p.positions),velocities=list(p.velocities),
         accelerations=list(p.accelerations),time=p.time_from_start.sec+p.time_from_start.nanosec*1e-9) for p in msg.points])


class Bridge(Node):
    def __init__(self):
        super().__init__('openarm_motion_bridge')
        for n,v in [('host','192.168.1.135'),('user','sunrise'),('simulation',False),('root','')]:self.declare_parameter(n,v)
        root=Path(self.get_parameter('root').value);self.config=json.loads((root/'log/settings.json').read_text())
        urdf=(root/'log/robot.urdf').read_text();self.engine=PinocchioModel(urdf)
        self.session=Session(dict(host=self.get_parameter('host').value,user=self.get_parameter('user').value,port=22),
                             root/'log/motion.pyz',self.get_parameter('simulation').value)
        self.js=self.create_publisher(JointState,'/joint_states',20);self.tf=TransformBroadcaster(self)
        self.status_pub=self.create_publisher(String,'/openarm/motion_status',10)
        self.marker=self.create_publisher(MarkerArray,'/openarm/motion_marker',10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.desc=self.create_publisher(String,'/robot_description',qos);self.desc.publish(String(data=urdf))
        self.group=ReentrantCallbackGroup();self.busy=threading.Lock();self.active_id=None;self.stop_generation=0
        self.create_service(SetBool,'/openarm/enable',self.enable,callback_group=self.group)
        self.create_service(Trigger,'/openarm/stop',self.stop,callback_group=self.group)
        self.create_service(Trigger,'/openarm/reset_fault',self.reset,callback_group=self.group)
        self.create_service(SetBool,'/openarm/vr/output',self.vr_output,callback_group=self.group)
        self.create_subscription(String,'/openarm/vr/target',self.vr_target,1,callback_group=self.group)
        self.validity=self.create_client(GetStateValidity,'/openarm/check_state_validity',callback_group=self.group)
        self.servers=[]
        for controller in ['both_arms_joint_trajectory_controller','left_gripper_controller','right_gripper_controller']:
            self.servers.append(ActionServer(self,FollowJointTrajectory,'/'+controller+'/follow_joint_trajectory',
                execute_callback=self.execute,goal_callback=lambda request,c=controller:self.goal(request,c),cancel_callback=self.cancel,callback_group=self.group))
        self.last_seen=0.;self.last_status_log=0.;self.last_connection_error='';self.root=root;self.session.start()
        self.create_timer(.02,self.publish)

    def publish(self):
        snap=self.session.latest;valid=False;error=self.session.error;connected=self.session.fresh()
        if self.session.stop_event.is_set() and error and error!=self.last_connection_error:
            self.get_logger().error('S600 连接/驱动启动失败：'+error);self.last_connection_error=error
        if connected:
            try:
                q,v,t,raw=map_feedback(snap);valid=True
                if self.session.received!=self.last_seen:
                    stamp=self.get_clock().now().to_msg();msg=JointState();msg.header.stamp=stamp
                    msg.name=JOINT_NAMES;msg.position=[q[n] for n in JOINT_NAMES];msg.velocity=[v[n] for n in JOINT_NAMES];msg.effort=[t[n] for n in JOINT_NAMES];self.js.publish(msg)
                    poses=self.engine.fk(q);transforms=[]
                    for parent,child in self.engine.edges:
                        pose=pose_from_se3(poses[parent].inverse()*poses[child]);tf=TransformStamped()
                        tf.header.frame_id=parent;tf.header.stamp=stamp;tf.child_frame_id=child
                        tf.transform.translation.x=pose.position.x;tf.transform.translation.y=pose.position.y;tf.transform.translation.z=pose.position.z
                        tf.transform.rotation=pose.orientation;transforms.append(tf)
                    self.tf.sendTransform(transforms);self.last_seen=self.session.received
            except Exception as exc:error=str(exc)
        table=motor_table(snap,connected)
        feedback_count=sum(m['available'] for m in table.values())
        if connected and not valid:
            missing=[('左' if '_left_' in n else '右')+('夹爪' if 'finger' in n else 'J'+n[-1]) for n,m in table.items() if not m['available']]
            error=f'反馈 {feedback_count}/16，暂不能使能。\n'+('缺失或异常：'+', '.join(missing)+'\n' if missing else '')+error
        status=dict(live=valid,connected=connected,feedback_count=feedback_count,simulation=self.session.simulation,mode=snap['mode'] if connected else 'DISCONNECTED',
                    reason=snap['reason'] if valid else error or '反馈过期',motors=table,
                    positions=q if valid else {},goal=snap.get('goal') if valid else None,time=time.time(),
                    diagnostics=snap.get('diagnostics',{}) if valid else {},last_result=snap.get('last_result') if valid else None,
                    control_log=self.session.downloads.latest if self.session.downloads else {},
                    recorder=(snap or {}).get('recorder',{}),
                    executor_revision=(self.session.hello or {}).get('executor_revision','unknown'))
        status['vr_token']=(snap or {}).get('vr_token')
        status['can_configuration']=(self.session.hello or {}).get('can_configuration')
        violations=[];start_margin=[]
        if valid:
            for name,value in q.items():
                limit=self.config['joints'][name]
                if not limit['lower']-.002<=value<=limit['upper']+.002:
                    label=('左' if '_left_' in name else '右')+('夹爪' if 'finger' in name else 'J'+name[-1])
                    violations.append(f'{label} {math.degrees(value):+.2f}°（允许 {math.degrees(limit["lower"]):.1f}～{math.degrees(limit["upper"]):.1f}°）')
                elif not limit['nominal_lower']-.002<=value<=limit['nominal_upper']+.002:
                    label=('左' if '_left_' in name else '右')+('夹爪' if 'finger' in name else 'J'+name[-1])
                    start_margin.append(f'{label} {math.degrees(value):+.2f}°')
            if status['mode']=='DISABLED':
                if violations:status['reason']='未使能；当前超出允许起点范围：\n'+'\n'.join(violations)
                elif snap.get('preflight_error'):status['reason']='未使能；检查未通过：'+snap['preflight_error']
                elif start_margin:status['reason']='未使能；处于 5° 起点容差内，可使能保持。\n'+', '.join(start_margin)+'\n后续目标仍在原运动范围内。'
        status['limit_violations']=violations
        status['can_arm']=bool(valid and snap.get('can_arm') and not violations)
        self.status_pub.publish(String(data=json.dumps(status,ensure_ascii=False)))
        if time.monotonic()-self.last_status_log>.5:
            path=self.root/'log/motion_status.json';tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(status,ensure_ascii=False,indent=2));tmp.replace(path);self.last_status_log=time.monotonic()
        marker=Marker();marker.header.frame_id='world';marker.header.stamp=self.get_clock().now().to_msg()
        marker.ns='motion_mode';marker.id=0;marker.type=Marker.TEXT_VIEW_FACING;marker.pose.position.z=.86;marker.pose.orientation.w=1.;marker.scale.z=.03
        marker.color.a=1.;marker.color.r=1. if status['mode'] in ['FAULT','DISCONNECTED'] else .3;marker.color.g=.3 if status['mode'] in ['FAULT','DISCONNECTED'] else .95;marker.color.b=.7
        marker.text=('SIMULATION' if self.session.simulation else 'S600-LIVE')+'\n'+('OUT-OF-LIMITS' if violations else status['mode'])+'\nPINOCCHIO-IK';marker.lifetime.sec=1
        if violations:marker.color.r=1.;marker.color.g=.7;marker.color.b=.25
        self.marker.publish(MarkerArray(markers=[marker]))

    def enable(self,request,response):
        try:
            if request.data:
                if not self.session.fresh():raise ValueError('没有实时反馈')
                q,_,_,_=map_feedback(self.session.latest)
                self.session.rpc('arm',expected_positions=q)
            else:self.stop_generation+=1;self.session.rpc('disable')
            response.success=True;response.message='使能已请求，等待 HOLD' if request.data else '失能已发送，请检查反馈'
        except Exception as exc:response.success=False;response.message=str(exc)
        return response

    def stop(self,request,response):
        self.stop_generation+=1
        try:self.session.rpc('stop');response.success=True;response.message='已停止轨迹并保持当前位置'
        except Exception as exc:response.success=False;response.message=str(exc)
        return response

    def reset(self,request,response):
        try:self.session.rpc('reset');response.success=True;response.message='已复位，电机仍未使能'
        except Exception as exc:response.success=False;response.message=str(exc)
        return response

    def vr_output(self,request,response):
        try:
            if request.data:
                if not self.session.fresh() or self.session.mode!='HOLD':raise ValueError('先使能并等待 HOLD')
                if not self.busy.acquire(blocking=False):raise ValueError('规划轨迹正在执行')
                try:self.session.rpc('vr_start')
                finally:self.busy.release()
            else:self.session.rpc('vr_stop')
            response.success=True;response.message='VR 输出已开启' if request.data else 'VR 输出已关闭，保持最后指令'
        except Exception as exc:response.success=False;response.message=str(exc)
        return response

    def vr_target(self,msg):
        if not self.session.fresh() or self.session.mode!='VR':return
        try:
            packet=json.loads(msg.data)
            if not 0<=time.monotonic()-packet.pop('monotonic')<.15:return
            if packet.get('token')!=(self.session.latest or {}).get('vr_token'):return
            packet['reference_monotonic']=self.session.latest['monotonic']
            self.session.stream_target(packet)
        except (ValueError,KeyError,TypeError):return

    def goal(self,request,controller):
        if not self.session.fresh() or self.session.mode!='HOLD':
            self.get_logger().warn('Execution rejected: enable explicitly and wait for HOLD first');return GoalResponse.REJECT
        if not self.busy.acquire(blocking=False):return GoalResponse.REJECT
        try:
            # Nonzero ROS header timestamps are not silently changed to now.
            if request.trajectory.header.stamp.sec or request.trajectory.header.stamp.nanosec:raise ValueError('Only immediate-start trajectories are supported')
            if request.path_tolerance or request.goal_tolerance or request.goal_time_tolerance.sec or request.goal_time_tolerance.nanosec:
                raise ValueError('Custom tolerances are unsupported; completion uses the command timeline, goal accuracy is observation only; path protection is 0.2 rad')
            path=Trajectory(trajectory_data(request.trajectory),self.config)
            if controller!='both_arms_joint_trajectory_controller':
                side='left' if controller.startswith('left') else 'right'
                if path.names!=[f'openarm_{side}_finger_joint1']:raise ValueError('Wrong joint for gripper controller')
            elif any(n not in self.config['arm_names'] for n in path.names):raise ValueError('Wrong joint for arm controller')
            q,_,_,_=map_feedback(self.session.latest);path.check_start(q)
            return GoalResponse.ACCEPT
        except Exception as exc:self.get_logger().warn(str(exc));self.busy.release();return GoalResponse.REJECT

    def cancel(self,goal_handle):
        try:
            if self.active_id:self.session.rpc('stop',goal=self.active_id,timeout=2.)
            return CancelResponse.ACCEPT
        except Exception:return CancelResponse.REJECT

    def check_collisions(self,path,goal,generation):
        if not self.validity.wait_for_service(timeout_sec=3):raise ValueError('MoveIt state validity service unavailable')
        q,_,_,_=map_feedback(self.session.latest)
        samples=max(2,int(path.duration/.12)+1)
        if samples>1000:raise ValueError('Trajectory too long to validate')
        for i in range(samples):
            if goal.is_cancel_requested or self.stop_generation!=generation:raise InterruptedError('Stopped before execution')
            q.update({n:state[0] for n,state in path.sample(path.duration*i/(samples-1)).items()})
            req=GetStateValidity.Request();req.robot_state.joint_state.name=list(q);req.robot_state.joint_state.position=list(q.values())
            req.group_name=''
            future=self.validity.call_async(req);deadline=time.monotonic()+2
            while not future.done() and time.monotonic()<deadline:time.sleep(.005)
            if not future.done():
                self.validity.remove_pending_request(future)
                raise TimeoutError(f'独立碰撞检查服务响应超时（采样 {i+1}/{samples}），轨迹尚未发送给 S600')
            response=future.result()
            if not response.valid:
                pairs=sorted({c.contact_body_1+' / '+c.contact_body_2 for c in response.contacts})
                detail='；'.join(pairs) if pairs else '状态限位或约束检查未通过'
                raise ValueError(f'轨迹在 {path.duration*i/(samples-1):.3f} s 处未通过检查：{detail}')

    def execute(self,goal):
        result=FollowJointTrajectory.Result();rid=uuid.uuid4().hex;self.active_id=rid
        generation=self.stop_generation;epoch=self.session.epoch
        folder=self.root/'log/experiments'
        record=dict(id=rid,time=time.time(),simulation=self.session.simulation,
                    start=self.session.latest,trajectory=trajectory_data(goal.request.trajectory),
                    config=self.config,control_trace='control_traces/'+rid+'.jsonl.gz')
        record_path=folder/(rid+'.json')
        try:
            folder.mkdir(exist_ok=True);record_path.write_text(json.dumps(record,ensure_ascii=False,indent=2))
            data=trajectory_data(goal.request.trajectory);path=Trajectory(data,self.config)
            self.check_collisions(path,goal,generation)
            if goal.is_cancel_requested or self.stop_generation!=generation:raise InterruptedError('Stopped before execution')
            self.session.rpc('trajectory',request_id=rid,trajectory=data,epoch=epoch,timeout=6.)
            deadline=time.monotonic()+path.duration+5
            while rclpy.ok() and time.monotonic()<deadline:
                if rid in self.session.results:
                    event=self.session.results.pop(rid);result.error_string=event['message']
                    record['terminal_result']=event
                    if event['status']=='succeeded':result.error_code=0;goal.succeed()
                    elif event['status']=='goal_tolerance':
                        result.error_code=FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED;goal.abort()
                    elif event['status']=='canceled':
                        result.error_code=0
                        if goal.is_cancel_requested:goal.canceled()
                        else:goal.abort()
                    else:result.error_code=FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED;goal.abort()
                    return result
                link_error=self.session.execution_link_error()
                if link_error:raise RuntimeError(link_error)
                if not self.session.fresh():
                    # A short telemetry delay does not interrupt the S600's
                    # local trajectory, and old data must not get a fresh ROS stamp.
                    time.sleep(.02);continue
                feedback=FollowJointTrajectory.Feedback();feedback.header.stamp=self.get_clock().now().to_msg();feedback.joint_names=path.names
                q,_,_,_=map_feedback(self.session.latest);feedback.actual.positions=[q[n] for n in path.names]
                goal.publish_feedback(feedback);time.sleep(.05)
            raise TimeoutError('Trajectory result timeout')
        except InterruptedError as exc:
            result.error_string=str(exc);result.error_code=0
            if goal.is_cancel_requested:goal.canceled()
            else:goal.abort()
        except Exception as exc:
            try:self.session.rpc('stop',goal=rid,timeout=1.)
            except Exception:pass
            result.error_code=FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED;result.error_string=str(exc);goal.abort()
        finally:
            record.update(finished=time.time(),error_code=result.error_code,message=result.error_string,end=self.session.latest,
                          feedback_trace=self.session.take_trace(rid),executor=self.session.hello)
            try:record_path.write_text(json.dumps(record,ensure_ascii=False,indent=2))
            except OSError as exc:self.get_logger().error(f'Experiment log write failed: {exc}')
            self.active_id=None;self.busy.release()
        return result


def main():
    rclpy.init();node=Bridge();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.session.close();executor.shutdown(timeout_sec=2);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
