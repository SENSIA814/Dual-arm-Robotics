"""Real remote zipapp process with CAN-free simulator: heartbeat loss test."""
import json
from pathlib import Path
import time
from openarm_motion.session import LocalTransport

root=Path(__file__).resolve().parents[1]/'openarm_motion_pc'
t=LocalTransport(dict(program=str(root/'log/motion.pyz')));t.connect()
last=None;start=time.monotonic();next_ping=0.;armed=False;cut=None;hello=None;report={}
try:
 while time.monotonic()-start<10:
  now=time.monotonic()
  if cut is None and now>=next_ping:t.send({'op':'ping'});next_ping=now+.08
  for event in t.poll():
   if event['type']=='hello':hello=event;assert event['simulation'] is True
   if event['type']=='fatal':raise RuntimeError(event['error'])
   if event['type']=='snapshot':
    last=event
    if not armed:
     assert hello and hello['simulation'] is True
     expected={f'openarm_{"left" if b["channel"]==1 else "right"}_{"joint"+str(m["id"]) if m["id"]<=7 else "finger_joint1"}':m['position_rad'] for b in event['buses'] for m in b['motors']}
     t.send(dict(op='arm',id='watchdog-test-simulation-only',expected_positions=expected));armed=True
    if event['mode']=='HOLD' and cut is None:cut=now
    if cut and event['mode']=='FAULT':
     assert all(m['status']==0 for b in event['buses'] for m in b['motors'])
     report=dict(ok=True,simulation=True,reason=event['reason'],observed_disable_after_seconds=round(now-cut,3));break
  if report:break
 assert report,last
 (root/'log/watchdog_acceptance.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
finally:t.close()
