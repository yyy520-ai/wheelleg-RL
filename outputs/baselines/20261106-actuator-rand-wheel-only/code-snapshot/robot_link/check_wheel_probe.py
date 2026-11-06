"""Offline checks for the fixed wheel probe; no UART, socket or motor access."""
from collections import deque
from contextlib import redirect_stdout
import io
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from .check_full_v2 import status
from .check_run_v2 import FakeRuntime, payload
from .full_v2 import COMMAND, COMMAND_PAYLOAD, FULL, FULL_STATE, FullMonitor, serve_full
from .protocol_v2 import CONTROL_STATUS, HELLO, HELLO_ACK, Frame, Parser, hello
from .wheel_probe import WheelProbe, service_seconds


def observation(*, speed=(0., 0.), flags=0x37, epoch=7):
    values=list(FULL.unpack(payload(mode_epoch=epoch, flags=flags)))
    values[48:50]=speed
    return FULL.pack(*values)


class Clock:
    def __init__(self): self.now=0.
    def perf_counter(self): return self.now
    def perf_counter_ns(self): return int(self.now*1e9)


class Peer:
    """Synthetic MCU with a virtual clock and explicit STOP acknowledgement."""
    def __init__(self, clock, *, hello_delay=.8, stop_speed=None, fail_write=False, corrupt=False):
        self.clock=clock; self.hello_delay=hello_delay; self.stop_speed=stop_speed
        self.fail_write=fail_write; self.corrupt=corrupt; self.corrupted=False
        self.queue=deque(); self.sequence=0; self.hello_sent=False; self.connected=False
        self.stopped=False; self.closed=False; self.next_full=self.next_status=0.
        self.commands=[]; self.first_run_at=None

    def enqueue(self, kind, value, *, corrupt=False):
        self.sequence+=1
        raw=Frame(kind,1,self.sequence,int(self.clock.now*1e6),value).encode()
        if corrupt:
            raw=bytearray(raw);raw[-1]^=1
        self.queue.append(raw)

    def full(self):
        velocity=self.stop_speed if self.stop_speed is not None and (
            self.stop_speed[0]=='before' or
            (self.first_run_at is not None and self.clock.now-self.first_run_at>=.25)) else None
        self.enqueue(FULL_STATE,observation(speed=(velocity[1],0.) if velocity else (0.,0.)),
                     corrupt=self.corrupt and self.first_run_at is not None and
                     self.clock.now-self.first_run_at>=.2 and not self.corrupted)
        if self.corrupt and self.first_run_at is not None and self.clock.now-self.first_run_at>=.2:
            self.corrupted=True

    def send(self, raw):
        frames=Parser().feed(raw);assert len(frames)==1
        frame=frames[0]
        if frame.kind==HELLO_ACK:
            self.connected=True
            self.enqueue(CONTROL_STATUS,status());self.full()
            self.next_full=self.clock.now+.01;self.next_status=self.clock.now+.1
        elif frame.kind==COMMAND:
            values=COMMAND_PAYLOAD.unpack(frame.payload)
            self.commands.append((self.clock.now,values))
            if values[3]==2:
                if self.first_run_at is None:self.first_run_at=self.clock.now
                if self.fail_write:
                    self.fail_write=False;raise OSError('probe partial write')
            elif values[3]==0:
                self.stopped=True
                off=bytearray(status(event=2));off[0]=8
                off[16]=off[18]=off[19]=0
                self.enqueue(CONTROL_STATUS,bytes(off))
                self.enqueue(FULL_STATE,observation(flags=0x13,epoch=8))

    def receive(self, timeout=0):
        if self.queue:return self.queue.popleft()
        self.clock.now+=max(0.,timeout)
        if not self.hello_sent and self.clock.now>=self.hello_delay:
            self.hello_sent=True;self.enqueue(HELLO,hello(1))
        if self.connected and not self.stopped:
            if self.clock.now>=self.next_status:
                self.enqueue(CONTROL_STATUS,status());self.next_status=self.clock.now+.1
            if self.clock.now>=self.next_full:
                self.full();self.next_full=self.clock.now+.01
        return self.queue.popleft() if self.queue else b''

    def close(self):self.closed=True


def configuration_and_waveform():
    assert service_seconds(0)==5
    for invalid in (-1,.4,5.001,float('nan'),float('inf')):
        try:service_seconds(invalid)
        except ValueError:pass
        else:raise AssertionError('Invalid probe duration accepted')
    for wrong in ({'profile':3},{'baud':230400},{'runtime':FakeRuntime()}):
        args=dict(profile=5,baud=460800,mode='wheel-probe');args.update(wrong)
        try:FullMonitor(**args)
        except ValueError:pass
        else:raise AssertionError('Invalid probe configuration accepted')
    for wheel,peak in (('invalid',.4),('right',0),('both',-.1),('left',.80001),
                       ('right',float('nan')),('right',float('inf'))):
        try:WheelProbe(wheel,peak)
        except ValueError:pass
        else:raise AssertionError('Invalid wheel/peak accepted')
    for mode in ('monitor','shadow','test','stop','run'):
        for option in ({'probe_wheel':'both'},{'probe_peak_nm':.4}):
            try:FullMonitor(5,460800,mode,FakeRuntime() if mode=='run' else None,**option)
            except ValueError:pass
            else:raise AssertionError('Probe options leaked into '+mode)
    # CLI rejects explicit options outside the diagnostic before opening I/O.
    from .upper_v2 import main as cli_main
    from contextlib import redirect_stderr
    for args in (['--mode','monitor','--probe-wheel','right'],
                 ['--mode','run','--probe-peak-nm','.4'],
                 ['--mode','wheel-probe','--probe-peak-nm','nan'],
                 ['--mode','wheel-probe','--probe-peak-nm','.80001']):
        with patch.object(sys,'argv',['upper_v2',*args]),redirect_stderr(io.StringIO()), \
             patch('robot_link.upper_v2.Channel.uart') as uart,patch('robot_link.upper_v2.socket.socket') as sock:
            try:cli_main()
            except SystemExit as exc:assert exc.code==2
            else:raise AssertionError('CLI accepted invalid probe options')
            uart.assert_not_called();sock.assert_not_called()
    left=WheelProbe('left',.4);left.mark_sent([0.,0.],0)
    assert left.torque(.5)==[0.,.2]
    assert WheelProbe('right',.8).speed_limit_reached([0.,2.])
    probe=WheelProbe()
    assert probe.torque(100)==[0.,0.] and probe.started_at is None
    probe.mark_sent([0.,0.],100)
    assert probe.torque(100)==[0.,0.]
    assert all(abs(v-.2)<1e-9 for v in probe.torque(100.5))
    assert probe.torque(101)==probe.torque(101.2)==[.4,.4]
    assert probe.torque(101.301)==[0.,0.] and not probe.complete
    probe.mark_sent([0.,0.],101.301)
    assert probe.complete and probe.torque(200)==[0.,0.]
    for speed in (2.,-2.):assert probe.speed_limit_reached([speed,0.])
    assert not probe.speed_limit_reached([1.999,-1.999])
    print('PASS probe configuration, bounded service, first-write clock and fixed ramp/hold/zero')


def monitor_gates():
    clock=Clock()
    with patch('robot_link.full_v2.time',clock):
        def ready(data=None):
            m=FullMonitor(5,460800,'wheel-probe')
            m.receive(Frame(HELLO,1,1,0,hello(1)),0)
            m.receive(Frame(CONTROL_STATUS,1,2,0,status()),0)
            m.receive(Frame(FULL_STATE,1,3,100000,observation() if data is None else data),0)
            return m
        bad_reference=list(FULL.unpack(observation()));bad_reference[6]=0
        for data in (FULL.pack(*bad_reference),observation(flags=0x33)):
            m=ready(data);assert m.prepare(.001) is None and not m.run_started
        m=ready();request=m.prepare(.001)
        assert COMMAND_PAYLOAD.unpack(request)==(3,100000,30,2,0,0.,0.,7,99)
        assert m.probe.started_at is None and m.last_inference is None and m.counts['inferences']==0
        m.begin_send(request);m.mark_sent(request,.01)
        assert m.probe.started_at==.01
        # The exact threshold in either sign latches even if a safe frame follows
        # before prepare() gets another turn.
        for speed in (2.,-2.):
            m=ready();request=m.prepare(.001);m.begin_send(request);m.mark_sent(request,.002)
            m.receive(Frame(FULL_STATE,1,4,110000,observation(speed=(0.,speed))),.01)
            m.receive(Frame(FULL_STATE,1,5,120000,observation()),.02)
            assert m.prepare(.021) is None and m.run_abort_reason=='wheel_probe_speed_limit'
            assert not m.pending_is_current(request,.021)
        # A valid overspeed wheel still stops the probe when another sensor
        # makes aggregate FULL invalid, including before any RUN is sent.
        m=ready()
        mixed=list(FULL.unpack(observation(speed=(2.,0.),flags=0x35)))
        mixed[7]=mixed[8]=1
        m.receive(Frame(FULL_STATE,1,4,110000,FULL.pack(*mixed)),.01)
        m.receive(Frame(FULL_STATE,1,5,120000,observation()),.02)
        assert m.prepare(.021) is None and m.run_abort_reason=='wheel_probe_speed_limit'
        assert not m.run_started
        m=ready();request=m.prepare(.001);m.begin_send(request);m.mark_sent(request,.002)
        m.receive(Frame(FULL_STATE,1,4,110000,observation(flags=0x33)),.01)
        m.receive(Frame(FULL_STATE,1,5,120000,observation()),.02)
        assert m.prepare(.021) is None and 'hip_output_not_enabled' in m.run_abort_reason
        for change in ('epoch','session','crc','late','disabled'):
            m=ready();request=m.prepare(.001);m.begin_send(request);m.mark_sent(request,.002)
            if change=='epoch':
                altered=bytearray(status(event=2));altered[0]=8
                m.receive(Frame(CONTROL_STATUS,1,4,110000,bytes(altered)),.01)
            elif change=='session':m.receive(Frame(HELLO,2,1,0,hello(1)),.01)
            elif change=='crc':m.clear_full('parser_error')
            elif change=='late':m.prepare(.03)
            else:
                m.receive(Frame(FULL_STATE,1,4,110000,observation(flags=0x33)),.01)
                m.prepare(.011)
            assert m.run_abort_reason and m.prepare(.012) is None
        print('PASS probe reuses hip/reference gates, TTL/source identity, epoch/session/CRC/age abort latch and speed interlock')


def lifecycles():
    with TemporaryDirectory(prefix='wheel-probe-check-') as folder:
        def execute(name, *, probe_wheel=None, probe_peak_nm=None, **options):
            clock=Clock();peer=Peer(clock,**options)
            path=Path(folder)/(name+'.jsonl')
            args=SimpleNamespace(mode='wheel-probe',profile=5,baud=460800,
                                 seconds=0,policy_dir=None,log=path,
                                 probe_wheel=probe_wheel,probe_peak_nm=probe_peak_nm)
            with patch('robot_link.full_v2.time',clock),redirect_stdout(io.StringIO()):
                result=serve_full(peer,args)
            records=[json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
            assert peer.closed and clock.now<=5
            assert result['counts']['inferences']==0
            assert all(r['source']=='wheel_probe' for r in records)
            return peer,result,records

        peer,result,records=execute('complete')
        assert result['exit_reason']=='wheel_probe_complete'
        assert result['stop_result']['outputs_disabled_observed']
        run=[(t,v) for t,v in peer.commands if v[3]==2]
        assert .8<=run[0][0]<.82 and run[0][1][5:7]==(0.,0.)
        assert 1.3<=run[-1][0]-run[0][0]<1.32 and run[-1][1][5:7]==(0.,0.)
        assert [v[3] for _,v in peer.commands][-1]==0
        assert all(v[2]==30 and v[-2:]==(7,99) and 0<=v[5]<=.40000001 and v[5]==v[6] for _,v in run)
        assert len({v[0] for _,v in run})==len(run)
        assert any(abs(v[5]-.4)<1e-7 for _,v in run)
        assert len([r for r in records if r['kind']=='probe_started'])==1
        assert len([r for r in records if r['kind']=='full_state' and r['processing_status']=='accepted'])==result['counts']['full']

        peer,result,records=execute('right-max',probe_wheel='right',probe_peak_nm=.8)
        run=[(t,v) for t,v in peer.commands if v[3]==2]
        assert result['exit_reason']=='wheel_probe_complete' and result['stop_result']['outputs_disabled_observed']
        assert run[0][1][5:7]==run[-1][1][5:7]==(0.,0.)
        assert 2.3<=run[-1][0]-run[0][0]<2.32
        assert all(v[6]==0. and 0<=v[5]<=.80000002 for _,v in run)
        assert any(abs(v[5]-.8)<1e-7 for _,v in run)
        for at,values in run[:-1]:
            assert abs(values[5]-min(.8,.4*(at-run[0][0])))<1e-6
        assert peer.commands[-1][1][3]==0
        spec=next(r['probe'] for r in records if r['kind']=='start')
        assert spec['wheel']=='right' and spec['ramp_seconds']==2 and spec['peak_torque_nm']==.8

        for name,speed in (('fast-positive',2.),('fast-negative',-2.)):
            peer,result,records=execute(name,stop_speed=('after',speed))
            assert result['exit_reason']=='wheel_probe_speed_limit' and result['stop_result']['packet_written']
            assert any(r['kind']=='full_state' and r['full']['wheel_velocity_rad_s'][0]==speed for r in records)
            assert peer.commands[-1][1][3]==0
        peer,result,records=execute('fast-before',stop_speed=('before',2.))
        assert result['exit_reason']=='wheel_probe_speed_limit' and peer.commands==[]
        assert result['stop_result'] is None and result['counts']['run_write_attempts']==0
        peer,result,_=execute('crc',corrupt=True)
        assert result['exit_reason']=='parser_error' and result['stop_result']['packet_written']
        peer,result,_=execute('partial-write',fail_write=True)
        assert 'probe partial write' in result['exit_reason']
        assert [v[3] for _,v in peer.commands]==[2,0]
        peer,result,_=execute('handshake-timeout',hello_delay=10)
        assert result['exit_reason']=='wheel_probe_service_timeout' and not peer.commands
        peer,result,_=execute('late-handshake',hello_delay=4.4)
        assert peer.commands[0][1][5:7]==(0.,0.) and peer.commands[-1][1][3]==0
        assert result['exit_reason']=='wheel_probe_service_timeout'
    print('PASS real probe service: delayed handshake, full waveform/zero/STOP, trigger-frame logging, startup speed refusal, CRC/partial-write STOP, bounded timeout')


if __name__=='__main__':
    configuration_and_waveform()
    monitor_gates()
    lifecycles()
