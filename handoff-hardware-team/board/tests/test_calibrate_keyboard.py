"""Real terminal keystrokes against a virtual motor UART; no physical motion."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import termios
import threading
import time
import unittest

BOARD = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BOARD))
from calibrate_control import KeyDecoder
from test_calibrate_control import ControlBus
from test_calibrate_zero import original
from zero_pose import calibration


class DecoderTest(unittest.TestCase):
    def test_fragmented_escape_sequences_and_bracketed_paste_are_ignored(self):
        decoder=KeyDecoder()
        chunks=[b'\x1b',b'[',b'A',b'\x1bOD',b'\x1b[20',b'0~l+++Zr s',b'\x1b[201',b'~ad+-']
        self.assertEqual([k for chunk in chunks for k in decoder.feed(chunk)],list('ad+-'))
        self.assertEqual(decoder.feed(b'\x1b[200~l\x03'),['\x03'])


class KeyboardTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='cal-keys-test-');self.root=Path(self.tmp.name)
        for name in ('calibrate_zero.py','calibrate_control.py','zero_pose.py','scan_bus.py'):
            (self.root/name).write_bytes((BOARD/name).read_bytes())
        self.active=self.root/'calibration.toml';self.source=original();self.active.write_bytes(self.source)
        self.bus=ControlBus();self.master,self.slave=os.openpty()
        self.attrs=termios.tcgetattr(self.slave)
        self.output=[]
        self.proc=subprocess.Popen([sys.executable,'-u','-B',str(self.root/'calibrate_zero.py'),
            '--port',self.bus.path,'--interactive'],stdin=self.slave,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        def reader():
            while True:
                data=os.read(self.proc.stdout.fileno(),4096)
                if not data:return
                self.output.append(data)
        self.reader=threading.Thread(target=reader);self.reader.start()
        self.wait(lambda:'即时按键调零 v4' in self.text())
    def text(self):return b''.join(self.output).decode(errors='replace')
    def wait(self,predicate,timeout=6):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate():return
            if self.proc.poll() is not None:self.fail(self.text())
            time.sleep(.01)
        self.fail(self.text())
    def press(self,keys):os.write(self.master,keys.encode())
    def position(self,sid):return int.from_bytes(self.bus.reg[sid][56:58],'little')
    def locked(self):return all(r[40] for r in self.bus.reg.values())
    def released(self):return all(r[40]==0 for r in self.bus.reg.values())
    def finish(self,code=0):
        self.assertEqual(self.proc.wait(6),code,self.text());self.reader.join(2)
        self.assertTrue(self.released())
        self.assertEqual(termios.tcgetattr(self.slave),self.attrs)
        self.assertTrue(all(addr in (40,42) for _,addr,_ in self.bus.writes))
    def tearDown(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:self.proc.wait(5)
            except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        self.reader.join(2);self.proc.stdout.close()
        os.close(self.master);os.close(self.slave)
        self.assertIsNone(self.bus.error);self.bus.close();self.tmp.cleanup()
    def test_ad_selection_immediate_accumulated_jog_and_save_without_enter(self):
        self.assertFalse(termios.tcgetattr(self.slave)[3] & (termios.ICANON|termios.ECHO|termios.ISIG))
        self.press('a');self.wait(lambda:'选中 ID34' in self.text())
        self.press('d');self.wait(lambda:'选中 ID10 mouth' in self.text() or self.text().count('选中 ID10')>=2)
        self.assertFalse(self.bus.writes)
        self.press('l');self.wait(self.locked)
        self.press('ddd');self.wait(lambda:'选中 ID13' in self.text())
        cut=len(self.bus.writes)
        self.press('+++');self.wait(lambda:self.position(13)==2028)
        self.assertEqual({sid for sid,addr,_ in self.bus.writes[cut:] if addr==42},{13})
        goals=[int.from_bytes(data,'little') for sid,addr,data in self.bus.writes[cut:] if addr==42]
        self.assertTrue(all(abs(b-a)<=6 for a,b in zip(goals,goals[1:])))
        self.wait(lambda:'目标发送完成' in self.text())
        self.press('r');self.wait(lambda:'已记录零位草稿' in self.text())
        self.press('s');self.wait(lambda:calibration(self.active)[0][13]['zero']==2028)
        self.assertTrue(list((self.root/'calibration-captures').glob('*/previous.toml')))
        self.press('q');self.finish()
        self.assertEqual(self.active.read_bytes().split(b'[imu]')[1],self.source.split(b'[imu]')[1])
    def test_space_preempts_queued_lock_and_jog_and_stops_future_goals(self):
        self.press('l');self.wait(self.locked)
        self.press('3++++++++++');self.wait(lambda:self.position(10)>2060)
        self.press(' l++');self.wait(self.released)
        cut=next(i for i,(_,addr,data) in enumerate(self.bus.writes) if addr==40 and data==b'\0')
        time.sleep(.25)
        self.assertFalse(any(addr==42 for _,addr,_ in self.bus.writes[cut:]))
        self.press('q');self.finish()
    def test_space_interrupts_record_before_a_draft_is_saved(self):
        self.press('l');self.wait(self.locked)
        self.press('r');time.sleep(.15);self.press(' ')
        self.wait(self.released)
        self.assertFalse(list((self.root/'calibration-captures').glob('control-*/draft-*.json')))
        self.assertEqual(self.active.read_bytes(),self.source)
        self.press('q');self.finish()
    def test_x_current_z_all_and_shift_r_record_all(self):
        self.press('x');self.wait(lambda:self.position(10)==2110)
        self.assertTrue(all(r[40]==0 for sid,r in self.bus.reg.items() if sid!=10))
        self.wait(lambda:'目标发送完成' in self.text());self.press('z')
        self.wait(lambda:all(self.position(sid)==2100+sid for sid in self.bus.reg))
        time.sleep(.1);self.press('R');self.wait(lambda:'已记录零位草稿' in self.text())
        self.press('s');self.wait(lambda:self.active.read_bytes()!=self.source)
        self.assertEqual(calibration(self.active)[0],calibration_from(self.source,self.root))
        self.press('q');self.finish()
    def test_escape_paste_no_actions_and_sigterm_restores_terminal(self):
        self.press('\x1b[A\x1b[D\x1bOP\x1b[200~l+++Zrs \x1b[201~')
        time.sleep(.2);self.assertFalse(self.bus.writes)
        self.press('l');self.wait(self.locked)
        self.proc.send_signal(signal.SIGTERM);self.finish(130)
    def test_ctrl_c_byte_cancels_motion_restores_terminal_and_unloads(self):
        self.press('l');self.wait(self.locked)
        self.press('3++++');self.wait(lambda:self.position(10)>2060)
        self.press('\x03');self.finish(130)
        cut=next(i for i,(_,addr,data) in enumerate(self.bus.writes) if addr==40 and data==b'\0')
        self.assertFalse(any(addr==42 for _,addr,_ in self.bus.writes[cut:]))


def calibration_from(data,root):
    p=root/'original.toml';p.write_bytes(data);return calibration(p)[0]


if __name__=='__main__':unittest.main()
