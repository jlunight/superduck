"""Zero-pose tests. All writes go to a PTY simulator, never a physical UART."""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

BOARD = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BOARD))
import zero_pose as z
from test_native_startup import Bus as BaseBus, IDS


def cal_text(mouth=False):
    return '[joints]\n' + '\n'.join(
        f'{name} = {{ zero = {2040+sid%10}, sign = -1 }}' for sid,name in z.NAMES.items() if sid!=34 or mouth)


class ZeroBus(BaseBus):
    def __init__(self, mode='clean'):
        self.goal_seen=False;self.drop=False;self.goal_history=[];self.writes=[]
        super().__init__(mode)
        for sid,r in self.reg.items():
            r[9:11]=(200).to_bytes(2,'little');r[11:13]=(3900).to_bytes(2,'little')
            r[18]=4 if sid%2 else 0
            r[41]=7;r[44:48]=bytes((0,0,88,2));r[50:53]=bytes((32,40,0))
        # The simulator owns only the PTY master, so the real exclusive-open check runs.
        os.close(self.slave);self.slave=None
    def write(self,sid,addr,data):
        self.writes.append((sid,addr,bytes(data)))
        super().write(sid,addr,data)
        if addr==41 and len(data)==7:
            self.goal_seen=True
            self.goal_history.append((sid,int.from_bytes(data[1:3],'little')))
            self.reg[sid][56:58]=data[1:3];self.reg[sid][40]=1
    def reply(self,req,frames):
        if self.drop and self.goal_seen and req[4]==0x82:
            frames=[f for f in frames if f[2]!=20]
        super().reply(req,frames)
    def close(self):
        self.stop.set();self.thread.join(2);os.close(self.master)


class PureChecks(unittest.TestCase):
    def test_calibration_optional_mouth_and_real_zero(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'cal.toml';p.write_text(cal_text())
            rows,digest=z.calibration(p)
            self.assertEqual(set(rows),set(IDS));self.assertNotIn(34,rows)
            self.assertEqual(rows[12]['zero'],2042);self.assertEqual(len(digest),64)
            p.write_text(cal_text(True));self.assertIn(34,z.calibration(p)[0])
    def test_invalid_or_incomplete_calibration_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'cal.toml'
            for text in (cal_text().replace('zero = 2040','zero = 5000',1),
                         cal_text().replace('sign = -1','sign = 0',1),
                         cal_text().replace('left_knee','unknown_joint'),
                         cal_text()+'\nleft_knee = {zero=2048,sign=-1}',
                         '[joints]\nleft_knee={zero=2048,sign=-1}'):
                p.write_text(text)
                with self.assertRaises(ValueError):z.calibration(p)
    def test_limit_failure_and_missing_feedback_block_plan(self):
        with self.assertRaises(ValueError):z.plan({10:{'limits':[100,200]}},{10:{'raw':150}},{10:{'zero':201}},10)
        with self.assertRaises(RuntimeError):z.plan({10:{'limits':[0,4095]}},{},{10:{'zero':2048}},10)
    def test_ramp_monotonic_and_speed_bounded_both_directions(self):
        start={10:1000,20:3000};end={10:2500,20:2500};speed=20
        dur=1.5*1500/z.COUNTS_PER_DEG/speed
        previous=start
        for i in range(1,int(dur/.02)+2):
            r=z.ramp(start,end,i*.02,dur)
            self.assertGreaterEqual(r[10],previous[10]);self.assertLessEqual(r[20],previous[20])
            for sid in r:self.assertLessEqual(abs(r[sid]-previous[sid]),speed*z.COUNTS_PER_DEG*.02+1)
            previous=r
        self.assertEqual(previous,end)
    def test_one_low_voltage_sample_tolerated_but_sustained_faults(self):
        r={'raw':2048,'torque':1,'status':0,'temp':30,'current_ma':100,'volts':5.7}
        m=z.Monitor([10]);m.check({10:r},now=0)
        r['volts']=7.8;m.check({10:r},now=.1)
        r['volts']=5.7;m.check({10:r},now=.2);m.check({10:r},now=.4)
        with self.assertRaises(RuntimeError):m.check({10:r},now=.6)
    def test_missing_samples_fault_after_three(self):
        m=z.Monitor([10]);m.check({});m.check({})
        with self.assertRaises(RuntimeError):m.check({})


class RealCliOnPty(unittest.TestCase):
    def run_case(self,execute=False,noise=False,interrupt=False,drop=False,bad_limit=False):
        with tempfile.TemporaryDirectory(prefix='zero-pose-test-') as td:
            root=Path(td)
            for name in ('zero_pose.py','scan_bus.py'):
                (root/name).write_bytes((BOARD/name).read_bytes())
            (root/'calibration.toml').write_text(cal_text())
            bus=ZeroBus('noise' if noise else 'clean');bus.drop=drop
            if bad_limit:bus.reg[20][11:13]=(2000).to_bytes(2,'little')
            command=[sys.executable,'-B',str(root/'zero_pose.py'),'--port',bus.path,'--speed','60']
            if execute:command+=['--execute','--hold-seconds','0' if interrupt else '.2']
            child=None
            try:
                if interrupt:
                    child=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
                    lines=[]
                    deadline=time.monotonic()+12
                    while time.monotonic()<deadline:
                        line=child.stdout.readline();lines.append(line)
                        if '已回读确认到达模型零位' in line:
                            child.send_signal(signal.SIGTERM);break
                        if child.poll() is not None:break
                    tail,_=child.communicate(timeout=8);output=''.join(lines)+tail;code=child.returncode
                else:
                    result=subprocess.run(command,capture_output=True,text=True,timeout=15)
                    output=result.stdout+result.stderr;code=result.returncode
                self.assertIsNone(bus.error)
                return code,output,list(bus.requests),list(bus.writes),{i:bytes(r) for i,r in bus.reg.items()},list(bus.goal_history)
            finally:
                if child and child.poll() is None:child.kill();child.wait()
                bus.close()
    def test_preview_never_writes_and_never_reads_imu_or_unconfigured_mouth(self):
        code,out,requests,writes,regs,goals=self.run_case()
        self.assertEqual(code,0,out);self.assertFalse(writes);self.assertIn('只读预览完成',out)
        for sid,op,args in requests:
            self.assertIn(op,(2,0x82))
            if op==0x82:self.assertNotIn(200,args[2:]);self.assertNotIn(34,args[2:])
            else:self.assertIn(sid,IDS)
    def assert_released_profiles_unchanged(self,regs):
        for sid,r in regs.items():
            self.assertEqual(r[40],0)
            self.assertEqual(r[41],7);self.assertEqual(r[44:48],bytes((0,0,88,2)))
            self.assertEqual(r[50:53],bytes((32,40,0)))
    def test_noise_motion_reaches_zero_and_restores_without_eeprom_or_gains(self):
        code,out,requests,writes,regs,goals=self.run_case(execute=True,noise=True)
        self.assertEqual(code,0,out);self.assertIn('已回读确认到达模型零位',out)
        self.assert_released_profiles_unchanged(regs)
        for sid in IDS:
            self.assertEqual(int.from_bytes(regs[sid][42:44],'little'),2040+sid%10)
            self.assertEqual(next(goal for i,goal in goals if i==sid),2048)
        for sid,addr,data in writes:self.assertIn((addr,len(data)),((40,1),(41,7),(41,1),(44,4)))
        # No goal writes may follow torque-off, even during parameter restoration.
        first_off=next(i for i,w in enumerate(writes) if w[1:]==(40,b'\0'))
        self.assertFalse(any(addr==41 and len(d)==7 for _,addr,d in writes[first_off:]))
    def test_sigterm_during_hold_releases_and_restores(self):
        code,out,requests,writes,regs,goals=self.run_case(execute=True,interrupt=True)
        self.assertEqual(code,130,out);self.assertIn('关节卸力',out)
        self.assert_released_profiles_unchanged(regs)
    def test_feedback_failure_after_enable_releases_all_claimed_servos(self):
        code,out,requests,writes,regs,goals=self.run_case(execute=True,drop=True)
        self.assertEqual(code,1,out);self.assertIn('未应答',out)
        self.assert_released_profiles_unchanged(regs)
    def test_limit_failure_performs_no_writes(self):
        code,out,requests,writes,regs,goals=self.run_case(execute=True,bad_limit=True)
        self.assertEqual(code,1,out);self.assertFalse(writes);self.assertIn('超出舵机实际限位',out)


if __name__=='__main__':unittest.main()
