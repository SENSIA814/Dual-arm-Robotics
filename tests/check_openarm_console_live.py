"""Read-only end-to-end check + passive wire audit; never commits a zero ticket."""
import json
import hashlib
from pathlib import Path
import shlex
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from openarm_console.transport import SSHTransport

CAPTURE=r'''
import socket,select,struct,time,json
socks={}
for name in ['can0','can1']:
 s=socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
 s.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1)
 s.bind((name,));s.setblocking(False);socks[s]=name
counts={n:dict(queries=0,feedback=0,other=[]) for n in socks.values()}
print('READY',flush=True)
end=time.monotonic()+35
while time.monotonic()<end:
 ready,_,_=select.select(list(socks),[],[],.2)
 for s in ready:
  packet=s.recv(72);can_id,length=struct.unpack_from('=IB',packet);data=packet[8:8+length]
  r=counts[socks[s]]
  if can_id==0x7ff and len(data)==8 and data[2] in (0xcc,0x33):r['queries']+=1
  elif 0x11<=can_id<=0x18 and len(data)==8:r['feedback']+=1
  elif len(r['other'])<20:r['other'].append(dict(id=can_id,data=data.hex()))
print(json.dumps(counts),flush=True)
'''


def main():
    log=ROOT/'openarm_console/log';log.mkdir(exist_ok=True)
    args=['ssh','-T','-o','ControlPath=/tmp/openarm_s600_console_control','-o','BatchMode=yes',
          '-o','ConnectTimeout=6','-o','StrictHostKeyChecking=yes','sunrise@192.168.1.135']
    capture=subprocess.Popen(args+['python3 -u -c '+shlex.quote(CAPTURE)],stdout=subprocess.PIPE,text=True)
    if capture.stdout.readline().strip()!='READY':raise RuntimeError('Capture failed')
    transport=SSHTransport(dict(host='192.168.1.135',user='sunrise',port=22))
    report={'ok':False,'zero_committed':False}
    try:
        transport.connect()
        start=time.monotonic();last_ping=0;prepared=None;last=None
        while time.monotonic()-start<29:
            now=time.monotonic()
            if now-last_ping>2:transport.send({'op':'ping'});last_ping=now
            for event in transport.poll():
                if event['type']=='fatal':raise RuntimeError(event['error'])
                if event['type']=='snapshot':last=event
                if event['type']=='reply' and event['op']=='prepare_zero':
                    prepared=event
                    print('read-only zero preflight',event['ok'],flush=True)
            if now-start>5 and prepared is None:
                transport.send(dict(op='prepare_zero',id='verification-prepare-only',
                                    targets=[dict(bus=b,id=i) for b in ['can0','can1'] for i in range(1,8)]))
                prepared='waiting'
        assert last and all(m['fresh'] and m['confirmed'] and m['status']==0 for b in last['buses'] for m in b['motors'])
        assert isinstance(prepared,dict) and prepared['ok'],prepared
        assert sum(len(b['motors']) for b in last['buses'])==16
        report.update(snapshot_count_motors=16,preflight_targets=14,preflight_ok=True,
                      buses=[dict(name=b['name'],scan_progress=b['scan_progress'],error=b['error']) for b in last['buses']])
        (log/'live_snapshot.json').write_text(json.dumps(last,ensure_ascii=False,indent=2)+'\n')
    finally:transport.close()
    output=capture.communicate(timeout=12)[0].strip()
    audit=json.loads(output.splitlines()[-1])
    assert all(r['queries']>100 and r['feedback']>100 and not r['other'] for r in audit.values()),audit
    report.update(ok=True,wire_audit=audit,
                  source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                                 for p in (ROOT/'openarm_console').glob('*.py')})
    (log/'live_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
