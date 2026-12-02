"""Simulation scene synchronization and same real target's new planning time.

No enable or execution requests. The temporary obstacle is added only after
checking the running endpoint is a simulator, and removed in finally.
"""
import json
from pathlib import Path
import time
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints,JointConstraint,RobotState,CollisionObject
from moveit_msgs.srv import GetMotionPlan,GetStateValidity,ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from openarm_motion.trajectory import Trajectory
from openarm_motion.bridge import trajectory_data

ROOT=Path(__file__).resolve().parents[1]/'openarm_motion_pc'


def main():
    rclpy.init();node=rclpy.create_node('openarm_preflight_test');states=[]
    node.create_subscription(String,'/openarm/motion_status',lambda m:states.append(json.loads(m.data)),10)
    def wait(fn,timeout=10):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if fn():return
        raise AssertionError('Timeout')
    def call(kind,name,req):
        c=node.create_client(kind,name);assert c.wait_for_service(timeout_sec=5),name
        f=c.call_async(req);wait(f.done);return f.result()
    def robot(q):
        state=RobotState();state.joint_state.name=list(q);state.joint_state.position=list(q.values());return state
    def check(q):
        req=GetStateValidity.Request();req.robot_state=robot(q)
        return call(GetStateValidity,'/openarm/check_state_validity',req)
    wait(lambda:states and states[-1]['live']);assert states[-1]['simulation'] is True and states[-1]['mode']=='DISABLED'
    config=json.loads((ROOT/'log/settings.json').read_text())
    old=json.loads((ROOT/'log/experiments/666a6c9542424629ad452929dd72e48e.json').read_text())
    q={f'openarm_{"left" if b["channel"]==1 else "right"}_{"joint"+str(m["id"]) if m["id"]<=7 else "finger_joint1"}':m['position_rad'] for b in old['start']['buses'] for m in b['motors']}
    req=GetMotionPlan.Request();motion=req.motion_plan_request;motion.group_name='both_arms';motion.start_state=robot(q)
    motion.allowed_planning_time=5.;motion.num_planning_attempts=3
    motion.max_velocity_scaling_factor=motion.max_acceleration_scaling_factor=1.
    motion.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=value,tolerance_above=1e-5,tolerance_below=1e-5,weight=1.) for n,value in zip(old['trajectory']['joint_names'],old['trajectory']['points'][-1]['positions'])])]
    plan=call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response;assert plan.error_code.val==1,plan.error_code
    path=Trajectory(trajectory_data(plan.trajectory.joint_trajectory),config)
    assert path.duration<old['trajectory']['points'][-1]['time']/2,path.duration
    for i in range(41):
        sample=dict(q);sample.update({n:v[0] for n,v in path.sample(path.duration*i/40).items()});assert check(sample).valid,i
    current=states[-1]['positions'];assert check(current).valid
    def obstacle(operation):
        req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
        obj=CollisionObject();obj.id='openarm_preflight_regression_box';obj.header.frame_id='world';obj.operation=operation
        if operation==CollisionObject.ADD:
            obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[2.,2.,2.])]
            pose=Pose();pose.orientation.w=1.;pose.position.z=.5;obj.primitive_poses=[pose]
        req.scene.world.collision_objects=[obj]
        assert call(ApplyPlanningScene,'/apply_planning_scene',req).success
    try:
        obstacle(CollisionObject.ADD)
        end=time.monotonic()+4;collision=None
        while time.monotonic()<end:
            collision=check(current)
            if not collision.valid and any('openarm_preflight_regression_box' in (c.contact_body_1,c.contact_body_2) for c in collision.contacts):break
            time.sleep(.05)
        else:raise AssertionError('Independent scene did not receive obstacle update')
    finally:obstacle(CollisionObject.REMOVE)
    end=time.monotonic()+4
    while time.monotonic()<end:
        if check(current).valid:break
        time.sleep(.05)
    else:raise AssertionError('Independent scene did not receive obstacle removal')
    report=dict(ok=True,simulation=True,source_experiment=old['id'],old_duration_seconds=old['trajectory']['points'][-1]['time'],
                new_duration_seconds=path.duration,same_start_and_goal=True,interpolation_bounds_checked=True,
                independently_checked_states=41,obstacle_addition_and_removal_detected=True)
    (ROOT/'log/preflight_acceptance.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
