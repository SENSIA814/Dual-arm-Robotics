"""MoveIt/IK acceptance. Motor activation/execution is simulator-only."""
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np
import pinocchio as pin
import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import Constraints,RobotState,JointConstraint
from moveit_msgs.srv import GetPositionIK,GetMotionPlan,GetStateValidity
from moveit_msgs.action import ExecuteTrajectory
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from sensor_msgs.msg import JointState
from openarm_live_pc.model import PinocchioModel,JOINT_NAMES
from openarm_live_pc.feedback_node import pose_from_se3
from openarm_motion.trajectory import Trajectory
from openarm_motion.bridge import trajectory_data

ROOT=Path(__file__).resolve().parents[1]/'openarm_motion_pc'


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--real-readonly',action='store_true');args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('openarm_motion_acceptance');latest=[]
    node.create_subscription(String,'/openarm/motion_status',lambda m:latest.append(json.loads(m.data)),10)
    def wait(predicate,seconds=15):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.03)
            if predicate():return
        raise AssertionError('Timed out waiting')
    def call(kind,name,req):
        client=node.create_client(kind,name);assert client.wait_for_service(timeout_sec=10),name
        future=client.call_async(req);wait(future.done,30);return future.result()
    def get_state(q):
        state=RobotState();state.joint_state.name=list(q);state.joint_state.position=list(q.values());return state
    engine=PinocchioModel((ROOT/'log/robot.urdf').read_text());config=json.loads((ROOT/'log/settings.json').read_text())
    wait(lambda:latest and latest[-1]['live']);initial=latest[-1]
    assert initial['mode']=='DISABLED',initial['mode']
    assert initial['simulation'] is (not args.real_readonly),'Wrong endpoint: never enable a real robot in this test'
    q0=initial['positions'];results={'mode':'real_readonly' if args.real_readonly else 'simulation','ik':[],'plans':[]}
    trajectories=[]
    for group,sides in [('left_arm',['left']),('right_arm',['right']),('both_arms',['left','right'])]:
        target=dict(q0)
        for side in sides:
            for j,delta in enumerate([.04,.06,-.035,.10,.02,.025,-.02],1):target[f'openarm_{side}_joint{j}']+=delta
        poses=engine.fk(target);tips=[f'openarm_{s}_ee_base_link' for s in sides]
        req=GetPositionIK.Request();ik=req.ik_request;ik.group_name=group;ik.robot_state=get_state(q0);ik.timeout.sec=2;ik.avoid_collisions=True
        goal_poses=[]
        for tip in tips:
            ps=PoseStamped();ps.header.frame_id='world';ps.pose=pose_from_se3(poses[tip]);goal_poses.append(ps)
        if len(tips)==1:ik.ik_link_name=tips[0];ik.pose_stamped=goal_poses[0]
        else:ik.ik_link_names=tips;ik.pose_stamped_vector=goal_poses
        solved=call(GetPositionIK,'/compute_ik',req);assert solved.error_code.val==1,(group,solved.error_code.val)
        solution=dict(zip(solved.solution.joint_state.name,solved.solution.joint_state.position));actual=engine.fk({n:solution[n] for n in JOINT_NAMES})
        group_names=[n for n in config['arm_names'] if any('_'+side+'_' in n for side in sides)]
        for name in group_names:
            limit=config['joints'][name]
            assert limit['nominal_lower']-1e-7<=solution[name]<=limit['nominal_upper']+1e-7,(name,solution[name])
        max_p=max(float(np.linalg.norm(actual[t].translation-poses[t].translation)) for t in tips)
        max_r=max(float(np.linalg.norm(pin.log3(actual[t].rotation.T@poses[t].rotation))) for t in tips)
        assert max_p<.0002 and max_r<.001,(group,max_p,max_r)
        results['ik'].append(dict(group=group,position_error_m=max_p,rotation_error_rad=max_r,nominal_bounds_respected=True))
        request=GetMotionPlan.Request();motion=request.motion_plan_request;motion.group_name=group;motion.start_state=get_state(q0)
        motion.allowed_planning_time=5.;motion.num_planning_attempts=3;motion.max_velocity_scaling_factor=1.;motion.max_acceleration_scaling_factor=1.
        # RViz sends the IK-resolved goal RobotState as joint constraints.
        # Humble's dual-pose UnionConstraintSampler has dirty-state failures.
        constraint=Constraints(joint_constraints=[JointConstraint(joint_name=n,position=solution[n],tolerance_above=1e-4,tolerance_below=1e-4,weight=1.) for n in group_names])
        motion.goal_constraints=[constraint]
        plan=call(GetMotionPlan,'/plan_kinematic_path',request).motion_plan_response
        assert plan.error_code.val==1,(group,plan.error_code.val)
        data=trajectory_data(plan.trajectory.joint_trajectory)
        (ROOT/'log'/f'planned_{group}.json').write_text(json.dumps(data,indent=2))
        path=Trajectory(data,config)
        results['plans'].append(dict(group=group,goal_form='joint_state_from_pinocchio_ik',points=len(path.points),duration=path.duration));trajectories.append(plan.trajectory)
        print(group,'IK and plan OK',len(path.points),flush=True)
    if not args.real_readonly:
        assert latest[-1]['simulation'] is True
        action=ActionClient(node,ExecuteTrajectory,'/execute_trajectory');assert action.wait_for_server(timeout_sec=5)
        # Explicitly verify disabled mode cannot execute even a valid plan.
        goal=ExecuteTrajectory.Goal();goal.trajectory=trajectories[-1]
        future=action.send_goal_async(goal);wait(future.done);handle=future.result();future=handle.get_result_async();wait(future.done)
        assert future.result().result.error_code.val!=1,'Disabled execution must fail'
        results['disabled_execution_rejected']=True
        armed=call(SetBool,'/openarm/enable',SetBool.Request(data=True));assert armed.success,armed.message
        wait(lambda:latest[-1]['mode']=='HOLD')
        future=action.send_goal_async(goal);wait(future.done);handle=future.result();assert handle.accepted
        future=handle.get_result_async();wait(future.done,90)
        response=future.result();assert response.result.error_code.val==1,response.result
        results['simulated_execution_success']=True
        disabled=call(SetBool,'/openarm/enable',SetBool.Request(data=False));assert disabled.success
        wait(lambda:latest[-1]['mode']=='DISABLED' and all(m['status']==0 for m in latest[-1]['motors'].values()))
    if args.real_readonly:
        assert latest[-1]['mode']=='DISABLED' and all(m['status']==0 for m in latest[-1]['motors'].values())
        results['all_16_motors_disabled']=len(latest[-1]['motors'])==16
        results['start_margin_deg']=config['zero_start_margin_deg']
    results['ok']=True;(ROOT/'log'/('real_acceptance.json' if args.real_readonly else 'simulation_acceptance.json')).write_text(json.dumps(results,ensure_ascii=False,indent=2))
    print(json.dumps(results,ensure_ascii=False,indent=2));node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
