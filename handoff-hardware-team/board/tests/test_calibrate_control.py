"""Interactive calibration on simulated UARTs; no physical robot is actuated."""
import copy
import json
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

BOARD = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BOARD))
from test_zero_pose import ZeroBus
from test_calibrate_zero import original
from zero_pose import calibration


class ControlBus(ZeroBus):
    def __init__(self, mode='clean'):
        self.lose = None
        super().__init__(mode)
        self.reg[34] = copy.copy(self.reg[30])
        for sid,r in self.reg.items():
            r[40]=0
            r[42:44]=r[56:58]=(2048+sid).to_bytes(2,'little')
    def reply(self,req,frames):
        if self.lose is not None and req[4]==0x82:
            frames=[f for f in frames if f[2]!=self.lose]
        super().reply(req,frames)


class InteractiveTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='cal-control-test-')
        self.root=Path(self.tmp.name)
        for name in ('calibrate_zero.py','calibrate_control.py','zero_pose.py','scan_bus.py'):
            (self.root/name).write_bytes((BOARD/name).read_bytes())
        self.active=self.root/'calibration.toml';self.source=original()
        self.active.write_bytes(self.source)
        self.bus=ControlBus()
        self.proc=None;self.output=[];self.queue=queue.Queue()
    def tearDown(self):
        if self.proc:
            if self.proc.poll() is None:
                self.proc.terminate()
                try:self.proc.wait(5)
                except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
            if self.proc.stdin:self.proc.stdin.close()
            if self.proc.stdout:self.proc.stdout.close()
        self.assertIsNone(self.bus.error)
        self.bus.close();self.tmp.cleanup()
    def start(self, mode='--interactive'):
        self.proc=subprocess.Popen([sys.executable,'-u','-B',str(self.root/'calibrate_zero.py'),
            '--port',self.bus.path,mode],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,text=True)
        def reader():
            for line in self.proc.stdout:
                self.output.append(line);self.queue.put(line)
        self.reader=threading.Thread(target=reader);self.reader.start()
        if mode=='--interactive':self.wait_for('选中 ID10')
    def wait_for(self,text,timeout=8):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            try:line=self.queue.get(timeout=min(.2,max(.001,end-time.monotonic())))
            except queue.Empty:continue
            if text in line:return line
        self.fail(f'waiting for {text!r}: '+''.join(self.output))
    def send(self,line,expect=None):
        self.proc.stdin.write(line+'\n');self.proc.stdin.flush()
        if expect:self.wait_for(expect)
    def finish(self,expected=0):
        self.assertEqual(self.proc.wait(timeout=8),expected,''.join(self.output))
        self.reader.join(2)
        self.assertTrue(all(r[40]==0 for r in self.bus.reg.values()))
        self.assertTrue(all(addr in (40,42) for sid,addr,data in self.bus.writes),self.bus.writes)
        self.assertFalse(any(sid==200 or op==0x82 and 200 in args[2:] for sid,op,args in self.bus.requests))
    def test_lock_current_single_jog_partial_save_release(self):
        originals={sid:int.from_bytes(r[56:58],'little') for sid,r in self.bus.reg.items()}
        profiles={sid:bytes(r[41:42]+r[44:56]) for sid,r in self.bus.reg.items()}
        self.start()
        self.send('lock','已锁定当前位置')
        # The first positions equal actual feedback, not old calibrated zeros.
        goals=[(sid,int.from_bytes(data,'little')) for sid,addr,data in self.bus.writes if addr==42]
        self.assertEqual(dict(goals),originals)
        self.send('13','选中 ID13')
        cut=len(self.bus.writes)
        self.send('+','目标发送完成')
        changed={sid for sid,addr,data in self.bus.writes[cut:] if addr==42}
        self.assertEqual(changed,{13})
        expected=round(originals[13]-4096/360) # sign=-1 inherited for ID13
        self.assertEqual(int.from_bytes(self.bus.reg[13][56:58],'little'),expected)
        self.send('record','已记录零位草稿')
        self.send('save','已启用')
        old,_=calibration(self.root/'calibration.toml')
        self.assertEqual(old[13]['zero'],expected)
        for sid,row in old.items():
            if sid!=13:self.assertEqual(row['zero'],2100+sid)
        self.assertEqual(self.active.read_bytes().split(b'[imu]')[1],self.source.split(b'[imu]')[1])
        saved=[p for p in (self.root/'calibration-captures').glob('*') if p.name[0].isdigit()]
        self.assertEqual(len(saved),1)
        self.assertEqual((saved[0]/'previous.toml').read_bytes(),self.source)
        self.assertEqual(json.loads((saved[0]/'capture.json').read_text())['updated_ids'],[13])
        self.send('release 13','已回读确认卸力：13')
        self.assertEqual(self.bus.reg[13][40],0);self.assertEqual(self.bus.reg[23][40],1)
        # Simulate hand placement while that servo is released, then capture just it.
        self.bus.reg[13][56:58]=(2050).to_bytes(2,'little')
        self.send('lock 13','已锁定当前位置：13')
        self.assertEqual(int.from_bytes(self.bus.reg[13][42:44],'little'),2050)
        self.send('quit');self.finish()
        self.assertEqual(profiles,{sid:bytes(r[41:42]+r[44:56]) for sid,r in self.bus.reg.items()})
    def test_record_all_supports_locked_servos_and_multiple_backups(self):
        self.start();self.send('lock','已锁定当前位置')
        for _ in range(2):
            self.send('record all','已记录零位草稿');self.send('save','已启用')
        self.send('quit');self.finish()
        saved=[p for p in (self.root/'calibration-captures').glob('*') if p.name[0].isdigit()]
        self.assertEqual(len(saved),2)
        for sid,row in calibration(self.active)[0].items():self.assertEqual(row['zero'],2048+sid)
    def test_limits_and_unlocked_move_do_not_send_goals(self):
        self.start();self.send('13','选中 ID13');self.send('+','尚未锁定')
        self.assertFalse(self.bus.writes)
        self.send('lock 13','已锁定当前位置：13');n=len(self.bus.writes)
        self.send('raw 4095','超出舵机自身限位')
        self.assertEqual(len(self.bus.writes),n)
        self.send('quit');self.finish()
    def test_zero_selected_and_explicit_id_leave_other_joints_alone(self):
        self.start();self.send('lock','已锁定当前位置')
        self.send('13','选中 ID13');cut=len(self.bus.writes)
        self.send('zero','目标发送完成')
        self.assertEqual({sid for sid,addr,_ in self.bus.writes[cut:] if addr==42},{13})
        self.assertEqual(int.from_bytes(self.bus.reg[13][56:58],'little'),2113)
        self.assertEqual(int.from_bytes(self.bus.reg[23][56:58],'little'),2071)
        cut=len(self.bus.writes);self.send('zero 23','目标发送完成')
        self.assertEqual({sid for sid,addr,_ in self.bus.writes[cut:] if addr==42},{23})
        self.assertEqual(int.from_bytes(self.bus.reg[23][56:58],'little'),2123)
        self.send('quit');self.finish()

    def test_zero_all_arms_current_then_ramps_to_saved_zeros_with_noise(self):
        self.bus.mode='noise'
        self.bus.reg[20][56:58]=(2199).to_bytes(2,'little')
        starts={sid:int.from_bytes(r[56:58],'little') for sid,r in self.bus.reg.items()}
        profiles={sid:bytes(r[41:42]+r[44:56]) for sid,r in self.bus.reg.items()}
        self.start();self.send('zero all','目标发送完成')
        for sid,r in self.bus.reg.items():
            goals=[int.from_bytes(data,'little') for i,addr,data in self.bus.writes if i==sid and addr==42]
            self.assertEqual(goals[0],starts[sid])
            self.assertEqual(goals[-1],2100+sid)
            self.assertEqual(r[40],1)
            for a,b in zip(goals,goals[1:]):
                self.assertLessEqual(abs(b-a),6) # <=40ms trajectory step at 10deg/s + rounding
                self.assertGreaterEqual((b-a)*(2100+sid-starts[sid]),0)
        self.assertEqual(self.active.read_bytes(),self.source)
        self.assertEqual(profiles,{sid:bytes(r[41:42]+r[44:56]) for sid,r in self.bus.reg.items()})
        self.send('quit');self.finish()

    def test_zero_ignores_draft_then_uses_saved_new_zero(self):
        self.start();self.send('record','已记录零位草稿')
        self.send('zero','目标发送完成')
        self.assertEqual(int.from_bytes(self.bus.reg[10][56:58],'little'),2110)
        self.send('save','已启用')
        self.send('zero','目标发送完成')
        self.assertEqual(int.from_bytes(self.bus.reg[10][56:58],'little'),2058)
        self.assertEqual(calibration(self.active)[0][10]['zero'],2058)
        self.send('quit');self.finish()

    def test_zero_all_checks_every_limit_before_arming(self):
        self.bus.reg[34][11:13]=(2100).to_bytes(2,'little')
        self.start();self.send('zero all','超出舵机自身限位')
        self.assertFalse(self.bus.writes)
        self.send('quit');self.finish()

    def test_zero_rejects_external_file_change_before_arming(self):
        self.start()
        external=self.source+b'\n# external update\n';self.active.write_bytes(external)
        self.send('zero all');self.finish(1)
        self.assertFalse(self.bus.writes)
        self.assertEqual(self.active.read_bytes(),external)

    def test_release_during_zero_all_stops_future_goals(self):
        self.start();self.send('speed 1','speed = 1')
        self.send('zero all','归已保存零位')
        self.send('release','已回读确认卸力')
        count=len(self.bus.writes);time.sleep(.3)
        self.assertFalse(any(addr==42 for _,addr,_ in self.bus.writes[count:]))
        self.send('quit');self.finish()

    def test_release_only_never_sends_goal(self):
        for r in self.bus.reg.values():r[40]=1
        self.start('--release-all');self.finish()
        self.assertTrue(self.bus.writes)
        self.assertTrue(all(addr==40 and data==b'\0' for sid,addr,data in self.bus.writes))
    def test_ctrl_c_during_motion_releases_without_goal_after_off(self):
        self.start();self.send('lock','已锁定当前位置')
        self.send('13','选中 ID13');self.send('raw 2600','仅该舵机目标变化')
        time.sleep(.12);self.proc.send_signal(signal.SIGINT);self.finish(130)
        cut=next(i for i,(_,addr,data) in enumerate(self.bus.writes) if addr==40 and data==b'\0')
        self.assertFalse(any(addr==42 for _,addr,_ in self.bus.writes[cut:]))
    def test_feedback_loss_releases_all(self):
        self.start();self.send('lock','已锁定当前位置')
        self.bus.lose=13
        self.finish(1)
        self.assertIn('连续未应答',''.join(self.output))
    def test_external_calibration_change_is_preserved_and_releases(self):
        self.start();self.send('lock','已锁定当前位置');self.send('record','已记录零位草稿')
        external=self.source+b'\n# external update\n';self.active.write_bytes(external)
        self.send('save');self.finish(1)
        self.assertEqual(self.active.read_bytes(),external)
    def test_noise_echo_fragmented_replies_keep_single_joint_control(self):
        self.bus.mode='noise'
        self.start();self.send('lock','已锁定当前位置')
        self.send('13','选中 ID13');self.send('move -2','目标发送完成')
        self.send('record','已记录零位草稿');self.send('save','已启用')
        self.send('quit');self.finish()
        self.assertGreater(self.bus.injected,20)
    def test_release_command_interrupts_long_motion_promptly(self):
        self.start();self.send('lock','已锁定当前位置')
        self.send('13','选中 ID13');self.send('raw 2600','仅该舵机目标变化')
        self.send('release','已回读确认卸力')
        self.assertTrue(all(r[40]==0 for r in self.bus.reg.values()))
        count=len(self.bus.writes);time.sleep(.3)
        self.assertFalse(any(addr==42 for _,addr,_ in self.bus.writes[count:]))
        self.send('quit');self.finish()
    def test_eof_releases_and_draft_is_durable_without_applying(self):
        self.start();self.send('lock','已锁定当前位置');self.send('record','已记录零位草稿')
        self.proc.stdin.close();self.proc.stdin=None;self.finish()
        self.assertEqual(self.active.read_bytes(),self.source)
        self.assertTrue(list((self.root/'calibration-captures').glob('control-*/draft-*.json')))


if __name__=='__main__':unittest.main()
