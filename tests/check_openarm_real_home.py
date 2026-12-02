"""Read-only real feedback -> home plan -> independent collision preflight.

This file intentionally imports no action clients or motor enable services.
"""
import json
from pathlib import Path
import time
import rclpy
from std_msgs.msg import String
from moveit_msgs.msg import Constraints,JointConstraint,RobotState
from moveit_msgs.srv import GetMotionPlan,GetStateValidity
from openarm_motion.trajectory import Trajectory
from openarm_motion.bridge import trajectory_data

ROOT=Path(__file__).resolve().parents[1]/'openarm_motion_pc'


def main():
    rclpy.init();node=rclpy.create_node('openarm_real_home_readonly');states=[]
    node.create_subscription(String,'/openarm/motion_status',lambda m:states.append(json.loads(m.data)),10)
    def wait(fn,timeout=15):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if fn():return
        raise AssertionError('Timed out')
    def call(kind,name,req):
        client=node.create_client(kind,name);assert client.wait_for_service(timeout_sec=5),name
        f=client.call_async(req);wait(f.done);return f.result()
    def robot(q):
        r=RobotState();r.joint_state.name=list(q);r.joint_state.position=list(q.values());return r
    wait(lambda:states and states[-1]['live'])
    s=states[-1];assert s['simulation'] is False and s['mode']=='DISABLED'
    assert len(s['motors'])==16 and all(m['status']==0 for m in s['motors'].values())
    config=json.loads((ROOT/'log/settings.json').read_text());q=s['positions']
    req=GetMotionPlan.Request();motion=req.motion_plan_request;motion.group_name='both_arms';motion.start_state=robot(q)
    motion.allowed_planning_time=5.;motion.num_planning_attempts=3
    motion.max_velocity_scaling_factor=motion.max_acceleration_scaling_factor=1.
    motion.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=0.,tolerance_above=1e-5,tolerance_below=1e-5,weight=1.) for n in config['arm_names']])]
    response=call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response;assert response.error_code.val==1,response.error_code
    data=trajectory_data(response.trajectory.joint_trajectory);path=Trajectory(data,config)
    count=max(41,int(path.duration/.08)+1)
    for i in range(count):
        current=dict(q);current.update({n:v[0] for n,v in path.sample(path.duration*i/(count-1)).items()})
        request=GetStateValidity.Request();request.robot_state=robot(current)
        checked=call(GetStateValidity,'/openarm/check_state_validity',request)
        assert checked.valid,(i,[(c.contact_body_1,c.contact_body_2) for c in checked.contacts])
    assert states[-1]['mode']=='DISABLED' and all(m['status']==0 for m in states[-1]['motors'].values())
    report=dict(ok=True,mode='real_readonly',executor_revision=s['executor_revision'],duration_seconds=path.duration,
                trajectory_points=len(path.points),collision_samples=count,all_16_motors_disabled=True,executed=False)
    (ROOT/'log/real_home_preflight.json').write_text(json.dumps(report,indent=2))
    (ROOT/'log/real_home_plan.json').write_text(json.dumps(data,indent=2))
    print(json.dumps(report,indent=2));node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
