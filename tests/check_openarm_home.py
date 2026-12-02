"""Simulator-only regression for RViz's combined Plan & Execute, including home."""
import argparse
import json
from pathlib import Path
import time
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints,JointConstraint
from std_msgs.msg import String
from std_srvs.srv import SetBool

ROOT=Path(__file__).resolve().parents[1]/'openarm_motion_pc'


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--expect-old-failure',action='store_true');args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('openarm_combined_home_test');states=[]
    node.create_subscription(String,'/openarm/motion_status',lambda m:states.append(json.loads(m.data)),10)
    def wait(predicate,timeout=20):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if predicate():return
        raise AssertionError('Timeout')
    def enable(value):
        assert states and states[-1]['simulation'] is True,'Never activate hardware'
        client=node.create_client(SetBool,'/openarm/enable');assert client.wait_for_service(timeout_sec=5)
        f=client.call_async(SetBool.Request(data=value));wait(f.done);assert f.result().success,f.result().message
    wait(lambda:states and states[-1]['live']);assert states[-1]['simulation'] is True
    assert states[-1]['mode']=='DISABLED'
    action=ActionClient(node,MoveGroup,'/move_action');assert action.wait_for_server(timeout_sec=10)
    config=json.loads((ROOT/'log/settings.json').read_text());names=config['arm_names'];report=[]
    try:
        enable(True);wait(lambda:states[-1]['mode']=='HOLD')
        for label,values in [('offset',[.04,.06,-.035,.12,.02,.025,-.02]*2),('home',[0.]*14)]:
            goal=MoveGroup.Goal();req=goal.request;req.group_name='both_arms'
            req.num_planning_attempts=3;req.allowed_planning_time=5.
            req.max_velocity_scaling_factor=req.max_acceleration_scaling_factor=.15 if args.expect_old_failure else 1.
            req.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=q,tolerance_above=1e-4,tolerance_below=1e-4,weight=1.) for n,q in zip(names,values)])]
            goal.planning_options.plan_only=False
            start=time.monotonic();f=action.send_goal_async(goal);wait(f.done);handle=f.result();assert handle.accepted
            f=handle.get_result_async();wait(f.done,40);result=f.result().result
            report.append(dict(target=label,error_code=result.error_code.val,elapsed=time.monotonic()-start))
            print(report[-1],flush=True)
            if args.expect_old_failure:
                assert result.error_code.val!=1,'Expected to reproduce the existing combined-execution failure'
                break
            assert result.error_code.val==1,result.error_code
            wait(lambda:states[-1]['mode']=='HOLD')
        if not args.expect_old_failure:
            assert max(abs(states[-1]['positions'][n]) for n in names)<.04
            (ROOT/'log/home_acceptance.json').write_text(json.dumps(dict(ok=True,simulation=True,combined_plan_execute=report),indent=2))
    finally:
        enable(False);wait(lambda:states[-1]['mode']=='DISABLED')
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
