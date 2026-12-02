"""Generate one model/limits configuration and a stdlib S600 zipapp."""
import io
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile
import yaml
from openarm_live_pc.model import build_description,build_semantics,JOINT_NAMES
from openarm_motion.gripper import GRIPPERS

ROOT=Path(__file__).resolve().parent
WORK=ROOT.parent


def prepare():
    log=ROOT/'log';log.mkdir(exist_ok=True)
    source_urdf=build_description();srdf,_=build_semantics(source_urdf)
    (log/'source_robot.urdf').write_text(source_urdf)
    xml=ET.fromstring(source_urdf);margin=math.radians(5.)
    relaxed_lower={'openarm_left_joint4','openarm_right_joint4','openarm_left_finger_joint1'}
    relaxed_upper={'openarm_right_finger_joint1'}
    config=dict(version=6,executor_revision='position-v6-calibrated-grippers',command_interface='position',
                completion_policy='command_timeline',accuracy_warning_rad=.04,control_hz=100,
                zero_start_margin_deg=5.,arm_names=[n for n in JOINT_NAMES if '_joint' in n and 'finger' not in n],
                gripper_names=[n for n in JOINT_NAMES if 'finger' in n],joints={})
    gains=yaml.safe_load((WORK/'openarm_live_pc/src/openarm_description/assets/robot/openarm_v2.0/config/arm/control/control_gains.yaml').read_text())
    for n in JOINT_NAMES:
        j=xml.find(f"joint[@name='{n}']");lim=j.find('limit');gripper='finger' in n
        g=dict(kp=5.,kd=.1) if gripper else gains['joint'+n[-1]]
        nominal_lower,nominal_upper=float(lim.get('lower')),float(lim.get('upper'))
        lower=nominal_lower-margin if n in relaxed_lower else nominal_lower
        upper=nominal_upper+margin if n in relaxed_upper else nominal_upper
        stroke=GRIPPERS.get(n)
        ratio=abs(stroke.ratio) if stroke else 1.
        if stroke:
            if (nominal_lower,nominal_upper)!=tuple(sorted((0.,stroke.model_open))):
                raise ValueError(f'{n}: gripper calibration does not match URDF travel')
            nominal_lower,nominal_upper=sorted((0.,stroke.working_open))
        # Retain the full measured stroke for feedback bounds. The planner
        # gets the shorter commanded stroke on the opening side.
        lim.set('lower',str(stroke.limit_open(lower) if stroke else lower))
        lim.set('upper',str(stroke.limit_open(upper) if stroke else upper))
        config['joints'][n]=dict(lower=lower,upper=upper,nominal_lower=nominal_lower,nominal_upper=nominal_upper,
                                velocity=.5/ratio if gripper else 1.,acceleration=1.4/ratio if gripper else 2.,
                                planning_velocity=.4/ratio if gripper else .8,planning_acceleration=.8/ratio if gripper else 1.2,
                                measured_velocity_limit=1./ratio if gripper else 2.,**g)
        if stroke:
            config['joints'][n].update(motor_closed=stroke.motor_closed,motor_open=stroke.motor_open,
                motor_working_open=stroke.motor_position(stroke.working_open),motor_per_model_rad=stroke.ratio)
    for joint in xml.findall('joint'):
        mimic=joint.find('mimic');limit=joint.find('limit')
        if mimic is not None and limit is not None:
            source=xml.find(f"joint[@name='{mimic.get('joint')}']/limit")
            multiplier=float(mimic.get('multiplier','1'));offset=float(mimic.get('offset','0'))
            ends=[float(source.get(k))*multiplier+offset for k in ['lower','upper']]
            limit.set('lower',str(min(ends)));limit.set('upper',str(max(ends)))
    urdf=ET.tostring(xml,encoding='unicode');(log/'robot.urdf').write_text(urdf)
    # The panel and MoveIt presets share the nominal stroke. The 5° allowance
    # for a measured start pose must never become a slider target.
    semantics = ET.fromstring(srdf)
    for name in config['gripper_names']:
        group = name.removeprefix('openarm_').split('_')[0] + '_gripper'
        # Include the following finger in MoveIt's group visualization. Its
        # URDF mimic joint adds no independently commanded degree of freedom.
        members = semantics.find(f"group[@name='{group}']")
        for finger in xml.findall("joint[mimic]"):
            if finger.find('mimic').get('joint') == name and members.find(f"joint[@name='{finger.get('name')}']") is None:
                ET.SubElement(members, 'joint', name=finger.get('name'))
        joint = config['joints'][name]
        closed, opened = sorted((joint['nominal_lower'], joint['nominal_upper']), key=abs)
        for label, angle in [('closed', closed), ('open', opened)]:
            preset = ET.SubElement(semantics, 'group_state', name=label, group=group)
            ET.SubElement(preset, 'joint', name=name, value=str(angle))
    srdf = ET.tostring(semantics, encoding='unicode')
    (log/'robot.srdf').write_text(srdf)
    data=json.dumps(config,ensure_ascii=False,indent=2)
    (log/'settings.json').write_text(data)
    with zipfile.ZipFile(log/'motion.pyz','w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('__main__.py','from openarm_motion.remote_agent import main\nmain()\n')
        z.writestr('settings.json',data)
        for path in (WORK/'openarm_motion').glob('*.py'):z.write(path,'openarm_motion/'+path.name)
        for name in ['LICENSE','NOTICE']:z.write(WORK/'openarm_motion'/name,'openarm_motion/'+name)
        z.writestr('openarm_console/__init__.py','')
        z.write(WORK/'openarm_console/agent.py','openarm_console/agent.py')
        z.writestr('openarm_s600/__init__.py','')
        z.write(WORK/'openarm_s600/configure_can.py','openarm_s600/configure_can.py')
    return urdf,srdf,config


if __name__=='__main__':prepare()
