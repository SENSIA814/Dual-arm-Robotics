"""Simulator-only action cancellation, stop-before-start and gripper checks."""
import json
from pathlib import Path
import time
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger


def main():
 rclpy.init();node=rclpy.create_node('openarm_action_cancel_acceptance');states=[]
 node.create_subscription(String,'/openarm/motion_status',lambda m:states.append(json.loads(m.data)),20)
 def wait(fn,timeout=15):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   rclpy.spin_once(node,timeout_sec=.02)
   if fn():return
  raise AssertionError('timeout')
 def call(kind,name,req):
  c=node.create_client(kind,name);assert c.wait_for_service(timeout_sec=5)
  f=c.call_async(req);wait(f.done);r=f.result();assert r.success,r.message;return r
 wait(lambda:states and states[-1]['live']);assert states[-1]['simulation'] is True,'This test must never activate hardware'
 assert states[-1]['mode']=='DISABLED'
 call(SetBool,'/openarm/enable',SetBool.Request(data=True));wait(lambda:states[-1]['mode']=='HOLD')
 def send(controller,names,delta,duration=3):
  q=states[-1]['positions'];g=FollowJointTrajectory.Goal();g.trajectory.joint_names=names
  g.trajectory.points=[JointTrajectoryPoint(positions=[q[n] for n in names],time_from_start=Duration()),
    JointTrajectoryPoint(positions=[q[n]+delta for n in names],time_from_start=Duration(sec=duration))]
  a=ActionClient(node,FollowJointTrajectory,'/'+controller+'/follow_joint_trajectory');assert a.wait_for_server(timeout_sec=5)
  f=a.send_goal_async(g);wait(f.done);h=f.result();assert h.accepted;return h
 names=[f'openarm_left_joint{i}' for i in range(1,8)]
 h=send('both_arms_joint_trajectory_controller',names,.06)
 wait(lambda:states[-1]['mode']=='EXECUTING');f=h.cancel_goal_async();wait(f.done);assert f.result().goals_canceling
 f=h.get_result_async();wait(f.done);assert f.result().status==5,f.result()
 wait(lambda:states[-1]['mode']=='HOLD');print('ROS cancel -> current-pose hold OK',flush=True)
 h=send('both_arms_joint_trajectory_controller',names,.04)
 call(Trigger,'/openarm/stop',Trigger.Request());f=h.get_result_async();wait(f.done);assert f.result().status in (5,6),f.result()
 wait(lambda:states[-1]['mode']=='HOLD');print('Operator stop invalidates pending trajectory OK',flush=True)
 for side,delta in [('left',.10),('right',-.10)]:
  h=send(side+'_gripper_controller',[f'openarm_{side}_finger_joint1'],delta,2)
  f=h.get_result_async();wait(f.done);assert f.result().result.error_code==0,f.result()
  print(side,'gripper trajectory OK',flush=True)
 call(SetBool,'/openarm/enable',SetBool.Request(data=False));wait(lambda:states[-1]['mode']=='DISABLED' and all(m['status']==0 for m in states[-1]['motors'].values()))
 root=Path(__file__).resolve().parents[1]/'openarm_motion_pc/log'
 (root/'cancel_acceptance.json').write_text(json.dumps(dict(ok=True,simulation=True,action_cancel=True,operator_stop=True,both_grippers=True,disabled=True),indent=2))
 node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
