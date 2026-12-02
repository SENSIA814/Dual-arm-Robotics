"""Headset HTTPS receiver only; no motor control or IK in this process."""
import argparse
import asyncio
import json
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from fastapi import HTTPException
from fastapi.responses import FileResponse,Response
from fastapi.routing import APIRoute
from teleop_xr import Teleop
from teleop_xr.config import TeleopSettings,RobotVisConfig
import uvicorn

ROOT=Path(__file__).resolve().parent
WORK=ROOT.parent


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--host',default='192.168.1.160');parser.add_argument('--port',type=int,default=4443)
    args=parser.parse_args();(ROOT/'log').mkdir(exist_ok=True)
    model=ET.fromstring((WORK/'openarm_motion_pc/log/robot.urdf').read_text())
    for mesh in model.findall('.//mesh'):
        mesh.set('filename',mesh.get('filename').replace('package://openarm_description/','/robot_assets/'))
    urdf=ET.tostring(model,encoding='unicode');(ROOT/'log/robot.urdf').write_text(urdf)
    assets=(WORK/'openarm_live_pc/src/openarm_description').resolve()
    settings=TeleopSettings(host=args.host,port=args.port,input_mode='controller',camera_views={},
        robot_vis=RobotVisConfig(urdf_path=str(ROOT/'log/robot.urdf'),mesh_path=str(assets)))
    teleop=Teleop(settings)
    # Only serve this robot's public meshes; do not expose arbitrary paths
    # through the upstream asset endpoint on the LAN.
    async def asset(file_path:str):
        if file_path=='robot.urdf':return Response(urdf,media_type='application/xml')
        path=(assets/file_path).resolve()
        if not path.is_relative_to(assets) or path.suffix.lower() not in ('.stl','.dae','.glb','.png','.jpg','.jpeg') or not path.is_file():
            raise HTTPException(404)
        return FileResponse(path)
    for index,route in enumerate(teleop.app.router.routes):
        if getattr(route,'path',None)=='/robot_assets/{file_path:path}':
            teleop.app.router.routes[index]=APIRoute('/robot_assets/{file_path:path}',asset,methods=['GET'])
    rclpy.init();node=rclpy.create_node('openarm_vr_receiver')
    publisher=node.create_publisher(String,'/openarm/vr/input',1)
    preview={};actual={};state={'frames':0,'received':0.,'devices':[]};last_log=0.
    def joints(msg):actual.update(zip(msg.name,msg.position))
    def ghost(msg):
        nonlocal preview
        preview=json.loads(msg.data)
    node.create_subscription(JointState,'/joint_states',joints,10)
    node.create_subscription(String,'/openarm/vr/preview',ghost,1)
    def incoming(_pose,data):
        nonlocal last_log
        now=time.monotonic();state.update(frames=state['frames']+1,received=now,devices=data.get('devices',[]))
        publisher.publish(String(data=json.dumps(dict(received_monotonic=now,sequence=state['frames'],**data))))
        if now-last_log>.25:
            report=dict(time=time.time(),frames=state['frames'],received_monotonic=now,
                controllers=[dict(side=d.get('handedness'),pose=d.get('gripPose'),buttons=(d.get('gamepad') or {}).get('buttons',[])) for d in state['devices'] if d.get('role')=='controller'])
            p=ROOT/'log/receiver.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));tmp.replace(p);last_log=now
    teleop.subscribe(incoming)
    async def model_updates():
        while True:
            q=preview.get('positions') if time.monotonic()-preview.get('monotonic',0)<.3 else actual
            if q:await teleop.publish_joint_state(q)
            await asyncio.sleep(.05)
    @teleop.app.on_event('startup')
    async def started():asyncio.create_task(model_updates())
    threading.Thread(target=lambda:rclpy.spin(node),daemon=True).start()
    print(f'VR 接收页面：https://{args.host}:{args.port}；此进程不使能、不输出电机命令。',flush=True)
    try:uvicorn.run(teleop.app,host=args.host,port=args.port,ssl_certfile=str(ROOT/'certs/cert.pem'),ssl_keyfile=str(ROOT/'certs/key.pem'),log_level='info')
    finally:
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
