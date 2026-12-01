"""Runs the actual ARM64 robotd through a PTY, never a physical serial device.

ROBOTD_TEST_BINARY=/path/to/robotd python3 -m unittest discover -s tests -p test_native_startup.py -v
The policy runner is a recording stub: these tests verify bus/init/gating, not balance.
"""
import errno
import json
import os
from pathlib import Path
import pty
import select
import shlex
import shutil
import signal
import struct
import subprocess
import tempfile
import threading
import time
import tty
import unittest

BOARD = Path(__file__).resolve().parents[1]
IDS = [20,21,22,23,24,30,31,32,33,10,11,12,13,14]
QEMU = shutil.which('qemu-aarch64-static')
BINARY = os.environ.get('ROBOTD_TEST_BINARY')
PREFIX = os.environ.get('ROBOTD_TEST_SYSROOT', '/usr/aarch64-linux-gnu')


def packet(sid, code, data=b''):
    b=bytes((sid,len(data)+2,code))+data
    return b'\xff\xff'+b+bytes((~sum(b)&255,))


class Bus:
    def __init__(self, mode):
        self.master,self.slave=pty.openpty();tty.setraw(self.slave)
        self.path=os.ttyname(self.slave);self.mode=mode;self.stop=threading.Event()
        self.requests=[];self.count=0;self.injected=0;self.error=None
        self.reg={sid:bytearray(256) for sid in IDS}
        for r in self.reg.values():
            r[3:5]=(7946).to_bytes(2,'little');r[33]=4
            r[42:44]=r[56:58]=(2048).to_bytes(2,'little');r[62]=80;r[63]=30
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()
    def read(self,sid,addr,n):
        if sid==200:
            # Fresh, near-upright IMU data: changing gyro sample, non-zero packed quaternion.
            self.count+=1
            return (struct.pack('<hhh',self.count%2,0,0)+struct.pack('<eee',0,0,.001))[:n]
        return bytes(self.reg[sid][addr:addr+n])
    def write(self,sid,addr,data):
        self.reg[sid][addr:addr+len(data)]=data
        if addr==42:
            self.reg[sid][56:58]=data[:2];self.reg[sid][40]=1
    def reply(self,req,frames):
        if self.mode=='silent':return
        raw=b''.join(frames)
        if self.mode=='noise':
            self.injected+=1
            # Recorded noise shape; full echo; bad checksum; reversed sync response order.
            bad=bytearray(frames[0]);bad[-1]^=1
            raw=b'\xff\xff\xf7\xbf\x6f'+req+bytes(bad)+b'\xff'+b''.join(reversed(frames))
            for cut in range(0,len(raw),7):
                os.write(self.master,raw[cut:cut+7]);time.sleep(.00003)
        elif self.mode=='corrupt':
            broken=bytearray(raw);broken[-1]^=1;os.write(self.master,broken)
        else:os.write(self.master,raw)
    def loop(self):
        buf=bytearray()
        try:
            while not self.stop.is_set():
                if not select.select([self.master],[],[],.05)[0]:continue
                try:data=os.read(self.master,4096)
                except OSError as e:
                    if e.errno==errno.EIO:time.sleep(.01);continue
                    raise
                buf.extend(data)
                while len(buf)>=4:
                    if buf[:2]!=b'\xff\xff':del buf[0];continue
                    size=buf[3]+4
                    if len(buf)<size:break
                    req=bytes(buf[:size]);del buf[:size]
                    if sum(req[2:])&255!=255:continue
                    sid,_,op=req[2:5];args=req[5:-1];self.requests.append((sid,op,bytes(args)))
                    if op==2:
                        self.reply(req,[packet(sid,0,self.read(sid,*args))])
                    elif op==3:
                        self.write(sid,args[0],args[1:]);self.reply(req,[packet(sid,0)])
                    elif op==0x82:
                        addr,n=args[:2]
                        self.reply(req,[packet(i,0,self.read(i,addr,n)) for i in args[2:]])
                    elif op==0x83:
                        addr,n=args[:2]
                        for at in range(2,len(args),n+1):self.write(args[at],addr,args[at+1:at+1+n])
                    elif op==1:self.reply(req,[packet(sid,0)])
                    else:raise RuntimeError(f'unexpected instruction {op}')
        except BaseException as e:self.error=e
    def close(self):
        self.stop.set();self.thread.join(2);os.close(self.master);os.close(self.slave)


@unittest.skipUnless(BINARY and QEMU,'set ROBOTD_TEST_BINARY and install qemu-aarch64-static for native startup tests')
class NativeStartup(unittest.TestCase):
    def run_case(self,mode,watcher_failure=False):
        with tempfile.TemporaryDirectory(prefix='robotd-startup-') as td:
            base=Path(td);robot=base/'robot';robot.mkdir();binpath=base/'bin';binpath.mkdir()
            bus=Bus(mode)
            for name in ('run.sh','stand_test.sh','robot_ready.py'):
                shutil.copy2(BOARD/name,robot/name)
                if name.endswith('.sh'):
                    q=robot/name;q.write_text(q.read_text().replace('/tmp/robotd.sock',str(base/'robot.sock')))
            def script(path,text):path.write_text('#!/bin/sh\n'+text+'\n');path.chmod(0o755)
            native=shlex.quote(str(Path(BINARY).resolve()))
            runner=shlex.quote(QEMU)+' -L '+shlex.quote(PREFIX)
            script(robot/'robotd',f'exec {runner} {native} --no-policy "$@"')
            script(robot/'robotctl',f'exec {runner} {shlex.quote(str(BOARD/"robotctl"))} "$@"')
            script(robot/'guard.sh','exit 0')
            # Do not let test cleanup commands affect unrelated real processes on this host.
            script(binpath/'pgrep','exit 1');script(binpath/'pkill','exit 1')
            (robot/'stand_run.py').write_text('from pathlib import Path\nPath("policy_called").write_text("yes")\nraise SystemExit('+('7' if watcher_failure else '0')+')\n')
            (robot/'cal.toml').write_text((BOARD/'calibration.toml').read_text().split('[imu]')[0]+'[imu]\nmount = [1.0,0.0,0.0,0.0]\n')
            (robot/'robotd-walk-p3.toml').write_text(f'[bus]\nport = "{bus.path}"\nprotocol = "sts"\npresent = {IDS}\ncalibration = "{robot}/cal.toml"\n[policy]\nenabled = false\n[safety]\nbattery_empty_shutdown = false\n')
            env={**os.environ,'HOME':td,'PATH':str(binpath)+':'+os.environ['PATH'],'ROBOT_SOCKET':str(base/'robot.sock'),'ROBOT_START_TIMEOUT':'4','ROBOT_INIT_TIMEOUT':'8'}
            try:
                result=subprocess.run(['sh',str(robot/'stand_test.sh'),'walk-p3','S1','10'],env=env,capture_output=True,text=True,timeout=20)
                log=(robot/'robotd.log').read_text() if (robot/'robotd.log').exists() else ''
                called=(robot/'policy_called').exists()
                if os.environ.get('ROBOTD_TEST_REPORT_DIR'):
                    dest=Path(os.environ['ROBOTD_TEST_REPORT_DIR']);dest.mkdir(parents=True,exist_ok=True)
                    name=mode+('-watcher-failure' if watcher_failure else '')
                    (dest/(name+'.log')).write_text(result.stdout+result.stderr+'\n--- robotd ---\n'+log)
                return result,log,called,list(bus.requests),bus.injected,bus.error
            finally:
                pidfile=robot/'robotd.pid'
                if pidfile.exists():
                    pid=int(pidfile.read_text())
                    try:os.kill(pid,signal.SIGTERM)
                    except ProcessLookupError:pass
                    for _ in range(50):
                        if not Path(f'/proc/{pid}').exists():break
                        time.sleep(.02)
                    try:os.kill(pid,signal.SIGKILL)
                    except ProcessLookupError:pass
                bus.close()
    def test_clean_init_then_policy(self):
        r,log,called,requests,n,error=self.run_case('clean')
        self.assertIsNone(error);self.assertEqual(r.returncode,0,r.stdout+r.stderr+log[-3000:])
        self.assertTrue(called);self.assertIn('home reached',r.stdout)
        self.assertEqual(r.stdout.count('standing up'),1)
    def test_noise_echo_fragments_and_reordered_replies(self):
        r,log,called,requests,n,error=self.run_case('noise')
        self.assertIsNone(error);self.assertEqual(r.returncode,0,r.stdout+r.stderr+log[-3000:])
        self.assertTrue(called);self.assertGreater(n,100)
        self.assertNotIn('Parsing error',log);self.assertNotIn('Checksum error',log)
        self.assertTrue(any(op==3 and data[0]==40 and data[1]==1 for _,op,data in requests))
    def test_no_response_never_sends_init_or_policy(self):
        r,log,called,requests,n,error=self.run_case('silent')
        self.assertIsNone(error);self.assertNotEqual(r.returncode,0);self.assertFalse(called)
        self.assertNotIn('standing up',r.stdout)
        self.assertIn('read model on 20',r.stderr)
        self.assertFalse(any(op in (3,0x83) for _,op,_ in requests))
    def test_corrupt_packets_are_not_accepted(self):
        r,log,called,requests,n,error=self.run_case('corrupt')
        self.assertIsNone(error);self.assertNotEqual(r.returncode,0);self.assertFalse(called)
        self.assertFalse(any(op in (3,0x83) for _,op,_ in requests))
    def test_policy_failure_is_not_reported_as_pass(self):
        r,log,called,requests,n,error=self.run_case('clean',True)
        self.assertIsNone(error);self.assertEqual(r.returncode,7,r.stdout+r.stderr);self.assertTrue(called)

if __name__=='__main__':unittest.main()
