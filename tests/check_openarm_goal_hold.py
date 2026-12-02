"""Exercise the shipped stdio agent with a CAN-free static-load fixture.

The temporary zip overrides ONLY SimBackend. Session explicitly selects
--simulate and checks the server identity before any enable request.
"""
import json
from pathlib import Path
import tempfile
import time
import zipfile

from openarm_motion.session import Session

ROOT=Path(__file__).resolve().parents[1]/'openarm_motion_pc'
FIXTURE='''from openarm_motion import remote_agent
import time
class LoadedSimulation(remote_agent.SimBackend):
    def poll(self):
        now=time.monotonic();dt=now-self.last;self.last=now
        for n,m in self.motors.items():
            old=m['q']
            if m['status']==1:
                target=self.commands.get(n,(old,0))[0]
                if n=='openarm_left_joint1':target-=.06
                m['q']+=max(-dt*.7,min(dt*.7,target-old))
            m['v']=(m['q']-old)/dt if dt>0 else 0.;m['time']=now
remote_agent.SimBackend=LoadedSimulation
remote_agent.main()
'''


def main():
    def wait(predicate,seconds=10):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if predicate():return
            time.sleep(.02)
        raise AssertionError('Timed out: '+session.error)
    def positions():
        return {f'openarm_{"left" if b["channel"]==1 else "right"}_{"joint"+str(m["id"]) if m["id"]<=7 else "finger_joint1"}':m['position_rad']
                for b in session.latest['buses'] for m in b['motors']}
    with tempfile.TemporaryDirectory(prefix='openarm_load_test_') as folder:
        fixture=Path(folder)/'simulated_load.pyz'
        with zipfile.ZipFile(ROOT/'log/motion.pyz') as source,zipfile.ZipFile(fixture,'w',zipfile.ZIP_DEFLATED) as target:
            for name in source.namelist():target.writestr(name,FIXTURE if name=='__main__.py' else source.read(name))
        session=Session({},fixture,simulation=True);session.start()
        try:
            wait(lambda:session.fresh() and session.hello is not None)
            assert session.hello['simulation'] is True and session.latest['mode']=='DISABLED'
            assert session.hello['executor_revision']==json.loads((ROOT/'log/settings.json').read_text())['executor_revision']
            session.rpc('arm',expected_positions=positions());wait(lambda:session.latest['mode']=='HOLD')
            names=[f'openarm_left_joint{j}' for j in range(1,8)];q=positions()
            trajectory=dict(joint_names=names,points=[dict(time=0.,positions=[q[n] for n in names]),
                dict(time=3.,positions=[q[n]+.1 for n in names])])
            rid,_=session.rpc('trajectory',trajectory=trajectory,epoch=session.epoch)
            wait(lambda:rid in session.results)
            result=session.results.pop(rid)
            assert result['status']=='succeeded' and result['mode']=='HOLD',result
            assert result['completion_policy']=='command_timeline' and result['accuracy_warning'],result
            diagnostic=result['diagnostics']
            assert 3.<=diagnostic['elapsed']<3.05,diagnostic['elapsed']
            assert .059<diagnostic['max_error_rad']<.061,diagnostic
            assert all(v==1 for v in diagnostic['motor_status'].values())
            wait(lambda:session.latest['mode']=='HOLD' and session.latest.get('last_result',{}).get('goal')==rid)
            until=time.monotonic()+.5
            while time.monotonic()<until:
                assert session.mode=='HOLD' and all(m['status']==1 for b in session.latest['buses'] for m in b['motors'])
                time.sleep(.02)
            trace=session.take_trace(rid);assert len(trace)>45,len(trace)
            assert all(v==0 for point in trace for v in point['commanded_velocities'].values())
            wait(lambda:session.downloads.records.get(rid,{}).get('path'))
            capture=session.downloads.records[rid]
            assert capture['ok'] and capture['samples']>390 and capture['dropped']==0,capture
            import gzip
            with gzip.open(capture['path'],'rt') as stream:rows=[json.loads(line) for line in stream]
            assert rows[0]['type']=='header' and rows[0]['goal']==rid
            assert rows[-1]['result']['status']=='succeeded'
            samples=[r for r in rows if r['type']=='sample']
            assert any(r['mode']=='EXECUTING' for r in samples) and samples[-1]['mode']=='HOLD'
            session.rpc('disable');wait(lambda:session.latest['mode']=='DISABLED' and all(m['status']==0 for b in session.latest['buses'] for m in b['motors']))
            report=dict(ok=True,simulation=True,static_error_rad=diagnostic['max_error_rad'],
                        accuracy_observation_only=True,kept_enabled=True,terminal_status=result['status'],terminal_mode=result['mode'],
                        position_only_commands=True,feedback_samples=len(trace),control_samples=capture['samples'],
                        control_samples_dropped=capture['dropped'],loop_max_ms=diagnostic['loop_max_ms'])
            (ROOT/'log/goal_hold_acceptance.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            print(json.dumps(report,ensure_ascii=False,indent=2))
        finally:session.close()


if __name__=='__main__':main()
