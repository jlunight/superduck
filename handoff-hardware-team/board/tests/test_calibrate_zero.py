"""Capture tests: fake inputs and actual CLI on a simulated UART, no hardware."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

BOARD = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BOARD))
import calibrate_zero as c
from zero_pose import NAMES, calibration
from test_zero_pose import ZeroBus


def original(mouth=True):
    rows = [f'{name:22} = {{ sign = {(-1 if sid%2 else 1):+d}, zero = {2100+sid} }} # ID {sid}'
            for sid, name in NAMES.items() if sid != 34 or mouth]
    return ('# OLD exported zeros\n[joints]\n'+'\n'.join(rows)+
            '\n\n[imu]\n# preserve mount exactly\nmount = [0.683488, 0.001937, 0.011706, 0.729866]\n').encode()


class FakeBus:
    ids = (10, 20)
    def __init__(self, mode='stable'):
        self.mode = mode
        self.n = 0
    def feedback(self):
        self.n += 1
        rows = {sid:{'raw':2000+sid, 'torque':0, 'status':0} for sid in self.ids}
        if self.mode == 'one_miss' and self.n == 1:
            del rows[10]
        if self.mode == 'missing':
            del rows[10]
        if self.mode == 'drifting':
            rows[10]['raw'] += self.n*2
        if self.mode == 'powered':
            rows[10]['torque'] = 1
        if self.mode == 'error':
            rows[10]['status'] = 8
        if self.mode == 'outside':
            rows[10]['raw'] = 4095
        return rows


class CaptureChecks(unittest.TestCase):
    def collect(self, mode):
        cfg = {sid:{'limits':[100,3900]} for sid in FakeBus.ids}
        with patch.object(c.time, 'sleep'):
            return c.capture(FakeBus(mode), cfg, 1.)
    def test_recovers_single_miss_and_uses_20_complete_frames(self):
        measured, frames, attempts = self.collect('one_miss')
        self.assertEqual(attempts, 21)
        self.assertEqual(len(frames), 20)
        self.assertEqual(measured[10]['zero'], 2010)
    def test_rejects_missing_drifting_powered_faulty_and_outside(self):
        for mode in ('missing','drifting','powered','error','outside'):
            with self.subTest(mode=mode), self.assertRaises(RuntimeError):
                self.collect(mode)
    def test_render_preserves_signs_imu_and_original(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td)/'original.toml'
            data = original();p.write_bytes(data)
            rows, sha = calibration(p)
            measured = {sid:{'zero':1000+sid} for sid in rows}
            new = c.render_candidate(data, measured, p, sha, '2026-10-15')
            n = Path(td)/'new.toml';n.write_bytes(new)
            actual, _ = calibration(n)
            for sid in rows:
                self.assertEqual(actual[sid], {'zero':1000+sid,'sign':rows[sid]['sign']})
            self.assertEqual(new.split(b'[imu]')[1], data.split(b'[imu]')[1])
            self.assertNotIn(b'OLD exported', new)
            self.assertEqual(p.read_bytes(), data)
    def test_apply_refuses_changed_source_or_damaged_backup(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td);active=root/'cal.toml';backup=root/'previous.toml';candidate=root/'new.toml'
            old=original();active.write_bytes(old);backup.write_bytes(old);candidate.write_bytes(b'new')
            sha=c.digest(old)
            active.write_bytes(old+b'\n# user update\n')
            changed=active.read_bytes()
            with self.assertRaises(RuntimeError):c.install_candidate(active,candidate,sha,backup)
            self.assertEqual(active.read_bytes(),changed)
            active.write_bytes(old);backup.write_bytes(b'broken')
            with self.assertRaises(RuntimeError):c.install_candidate(active,candidate,sha,backup)
            self.assertEqual(active.read_bytes(),old)
    def test_failed_replace_keeps_source_and_backup(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);active=root/'active';backup=root/'backup';candidate=root/'new'
            active.write_bytes(b'old');backup.write_bytes(b'old');candidate.write_bytes(b'new')
            with patch.object(c.os,'replace',side_effect=OSError('disk failure')):
                with self.assertRaises(OSError):c.install_candidate(active,candidate,c.digest(b'old'),backup)
            self.assertEqual(active.read_bytes(),b'old');self.assertEqual(backup.read_bytes(),b'old')
            self.assertFalse(list(root.glob('*.tmp')))
    def test_write_new_never_clobbers_existing_file(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'file';p.write_bytes(b'old')
            with self.assertRaises(FileExistsError):c.write_new(p,b'new')
            self.assertEqual(p.read_bytes(),b'old')


class RealCaptureCli(unittest.TestCase):
    def run_case(self, mouth=True, mode='clean', apply=False, preview=False, powered=False, repeat=False):
        with tempfile.TemporaryDirectory(prefix='zero-capture-test-') as td:
            root=Path(td)
            for name in ('calibrate_zero.py','zero_pose.py','scan_bus.py'):
                (root/name).write_bytes((BOARD/name).read_bytes())
            source=original(mouth);active=root/'calibration.toml';active.write_bytes(source)
            bus=ZeroBus(mode)
            if mouth:bus.reg[34]=copy.copy(bus.reg[30])
            for sid,r in bus.reg.items():
                r[56:58]=(2000+sid).to_bytes(2,'little')
                r[40]=int(powered)
            command=[sys.executable,'-B',str(root/'calibrate_zero.py'),'--port',bus.path,'--ready']
            if apply:command+=['--apply']
            if preview:command+=['--preview']
            try:
                for _ in range(2 if repeat else 1):
                    result=subprocess.run(command,capture_output=True,text=True,timeout=10)
                    if result.returncode:break
                folders=sorted((root/'calibration-captures').glob('*'))
                saved=[]
                for folder in folders:
                    rows,sha=calibration(folder/'calibration.toml')
                    saved.append((rows,(folder/'previous.toml').read_bytes(),json.loads((folder/'capture.json').read_text()),(folder/'calibration.toml').read_bytes()))
                self.assertIsNone(bus.error)
                self.assertFalse(bus.writes)
                self.assertTrue(all(op in (2,0x82) for _,op,_ in bus.requests))
                self.assertFalse(any(sid==200 or (op==0x82 and 200 in args[2:]) for sid,op,args in bus.requests))
                if not mouth:self.assertFalse(any(sid==34 or (op==0x82 and 34 in args[2:]) for sid,op,args in bus.requests))
                return result,source,active.read_bytes(),saved
            finally:
                bus.close()
    def test_15_joints_with_noise_and_repeated_capture_keep_old_files(self):
        result,source,active,saved=self.run_case(mode='noise',repeat=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertEqual(active,source)
        self.assertEqual(len(saved),2)
        for rows,backup,report,data in saved:
            self.assertEqual(len(rows),15);self.assertEqual(backup,source)
            for sid,row in rows.items():
                self.assertEqual(row['zero'],2000+sid)
                self.assertEqual(row['sign'],-1 if sid%2 else 1)
            self.assertEqual(data.split(b'[imu]')[1],source.split(b'[imu]')[1])
            self.assertEqual(report['sample_count'],20)
            self.assertEqual(report['direction'],'inherited, not verified')
    def test_apply_with_14_joints_backs_up_old_and_installs_new(self):
        result,source,active,saved=self.run_case(mouth=False,apply=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertEqual(len(saved),1)
        self.assertEqual(len(saved[0][0]),14)
        self.assertEqual(saved[0][1],source)
        self.assertEqual(active,saved[0][3]);self.assertNotEqual(active,source)
    def test_preview_never_creates_calibration(self):
        result,source,active,saved=self.run_case(preview=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertEqual(active,source);self.assertEqual(saved,[])
    def test_powered_servo_is_refused_without_writes_or_files(self):
        result,source,active,saved=self.run_case(powered=True,apply=True)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('仍在上力',result.stderr)
        self.assertEqual(active,source);self.assertEqual(saved,[])


if __name__=='__main__':unittest.main()
