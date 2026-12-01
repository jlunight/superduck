import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
spec=importlib.util.spec_from_file_location('ready',Path(__file__).resolve().parents[1]/'robot_ready.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Ready(unittest.TestCase):
    def good(self):return {'healthy':True,'bus':{'startup_failures':0,'consecutive_errors':0},'control_loop':{'ticks':10,'last_tick_age_ms':0},'imu':{'ready':True,'consecutive_stale_blocks':0}}
    def test_degraded_and_no_ticks_block(self):
        h=self.good();h.update(healthy=False,reason='read model on 20: Parsing error')
        self.assertIn('Parsing error',m.readiness(h))
        h=self.good();h['control_loop']['ticks']=0;self.assertIsNotNone(m.readiness(h))
    def test_imu_required_for_home(self):
        h=self.good();h['imu']['ready']=False
        self.assertIsNone(m.readiness(h));self.assertIsNotNone(m.readiness(h,True))
    def test_fresh_log_offset_excludes_old_home(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'log';p.write_text('at the home pose; the policy has the robot\n')
            offset=p.stat().st_size
            with p.open('a') as f:f.write('new init still waiting\n')
            self.assertNotIn('at the home pose;',m.log_text(p,offset))
    def test_tick_counter_must_advance(self):
        with tempfile.TemporaryDirectory() as td,patch.object(m,'health',return_value=self.good()):
            self.assertFalse(m.wait_ready('unused','bus',Path(td)/'log',0,.35))
if __name__=='__main__':unittest.main()
