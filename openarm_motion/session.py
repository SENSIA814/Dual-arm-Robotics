"""One SSH owner, heartbeats, request/result correlation; no automatic re-arm."""
import collections
import queue
from pathlib import Path
import subprocess
import threading
import time
import uuid

from openarm_console.transport import SSHTransport
from .trace_download import TraceDownloads


class LocalTransport(SSHTransport):
    def connect(self):
        self.proc=subprocess.Popen(['/usr/bin/python3',self.config['program'],'--simulate'],stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)


class Session(threading.Thread):
    def __init__(self,config,program,simulation=False):
        super().__init__(daemon=True);self.config=config;self.program=Path(program);self.simulation=simulation
        self.stop_event=threading.Event();self.outgoing=queue.Queue();self.latest=None;self.received=0.
        self.hello=None;self.error='等待连接';self.replies={};self.results={};self.condition=threading.Condition();self.epoch=0;self.mode='DISCONNECTED'
        self.traces={};self.downloads=None;self.stream_mailbox=queue.Queue(maxsize=1)

    def run(self):
        transport=(LocalTransport(dict(program=str(self.program))) if self.simulation else
                   SSHTransport(self.config,payload=self.program.read_bytes(),cache_name='motion.pyz'))
        try:
            transport.connect();next_ping=0.
            self.downloads=TraceDownloads(self.config,self.program.parent/'experiments/control_traces',self.simulation)
            while not self.stop_event.is_set():
                now=time.monotonic()
                if now>=next_ping:transport.send({'op':'ping'});next_ping=now+.1
                for _ in range(10):
                    try:transport.send(self.outgoing.get_nowait())
                    except queue.Empty:break
                try:
                    packet=self.stream_mailbox.get_nowait()
                    if now-packet.pop('_pc_queued')<.15:transport.send(packet)
                except queue.Empty:pass
                for event in transport.poll():
                    kind=event['type']
                    if 'epoch' in event:self.epoch=max(self.epoch,event['epoch'])
                    if 'mode' in event:self.mode=event['mode']
                    if kind=='result' and 'mode' not in event:self.mode='HOLD' if event['status'] in ('succeeded','canceled','goal_tolerance') else 'FAULT'
                    if kind=='fatal':raise RuntimeError(event['error'])
                    if kind=='trace_ready':self.downloads.submit(event)
                    if kind=='hello':
                        if event.get('simulation')!=self.simulation or event.get('protocol')!=1:raise RuntimeError('Remote mode/protocol mismatch')
                        self.hello=event;self.error=''
                    if kind=='snapshot':
                        self.latest=event;self.received=time.monotonic()
                        diagnostic=event.get('diagnostics',{});goal=diagnostic.get('goal')
                        with self.condition:
                            if goal in self.traces:self.traces[goal].append(dict(received=time.time(),mode=event['mode'],**diagnostic))
                    if kind in ('reply','result'):
                        with self.condition:
                            (self.replies if kind=='reply' else self.results)[event['id'] if kind=='reply' else event['goal']]=event
                            self.condition.notify_all()
        except Exception as exc:
            self.error=str(exc)
            with self.condition:self.condition.notify_all()
        finally:
            transport.close();self.stop_event.set()

    def rpc(self,op,timeout=4.,request_id=None,**values):
        if self.stop_event.is_set() or not self.hello:raise RuntimeError(self.error or 'Session disconnected')
        rid=request_id or uuid.uuid4().hex
        if op=='trajectory':
            with self.condition:
                # Controller permits one active trajectory; retain a bounded
                # 20 Hz record for the complete maximum 120 s trajectory.
                self.traces.clear();self.traces[rid]=collections.deque(maxlen=2600)
        self.outgoing.put(dict(op=op,id=rid,**values))
        end=time.monotonic()+timeout
        with self.condition:
            while rid not in self.replies:
                if self.stop_event.is_set():raise RuntimeError(self.error or 'Disconnected')
                remaining=end-time.monotonic()
                if remaining<=0:raise TimeoutError(f'{op}: response timeout; inspect state before retrying')
                self.condition.wait(min(.2,remaining))
            reply=self.replies.pop(rid)
        if not reply['ok']:raise ValueError(reply.get('error','Remote request rejected'))
        return rid,reply

    def fresh(self):return self.latest is not None and time.monotonic()-self.received<.3 and not self.stop_event.is_set()
    def execution_link_error(self,now=None):
        if self.stop_event.is_set():return self.error or 'SSH 会话已关闭；S600 本地保护将失能'
        age=(time.monotonic() if now is None else now)-self.received
        # 300 ms is suitable for accepting a NEW command, but was too short
        # for active execution over Wi-Fi (a recorded gap was 347 ms). Keep
        # the S600's independent 650 ms heartbeat watchdog unchanged.
        if self.latest is None or age>.65:return f'PC 反馈已延迟 {age:.2f} s，已请求停止并保持；请检查连接'
        return ''
    def take_trace(self,rid):
        with self.condition:return list(self.traces.pop(rid,[]))
    def stream_target(self,packet):
        try:self.stream_mailbox.get_nowait()
        except queue.Empty:pass
        self.stream_mailbox.put_nowait(dict(op='vr_update',_pc_queued=time.monotonic(),**packet))
    def close(self):self.stop_event.set();self.join(timeout=5)
