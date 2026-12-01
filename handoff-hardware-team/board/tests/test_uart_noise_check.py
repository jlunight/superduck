import importlib.util
from pathlib import Path
import unittest
p=Path(__file__).resolve().parents[1]/'uart_noise_check.py'
spec=importlib.util.spec_from_file_location('noise',p)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def status(sid,data):
    return m.packet(sid,0,data)

class Frames(unittest.TestCase):
    def test_clean_bursts_do_not_count_data_as_noise(self):
        tx=m.packet(254,130,bytes((56,15,20,21)))
        raw=status(21,b'\xff'*15)+status(20,bytes(range(15)))
        r=m.analyze(raw,tx,{20:15,21:15})
        self.assertEqual(r['missing'],[])
        self.assertEqual(r['noise_bytes'],0)
        self.assertEqual(r['incomplete_bytes'],0)
    def test_noise_and_request_echo_separate(self):
        tx=m.packet(20,2,bytes((3,2)))
        raw=b'\xff\xff\xf7\xbf\x6f'+tx+b'\xff'+status(20,bytes((10,31)))
        r=m.analyze(raw,tx,{20:2})
        self.assertEqual(r['missing'],[])
        self.assertEqual(r['noise_bytes'],6)
        self.assertEqual(r['echo_bytes'],len(tx))
    def test_disconnected_is_missing_not_noise(self):
        r=m.analyze(status(20,b'\x01\x02'),b'',{20:2,21:2})
        self.assertEqual(r['missing'],[21]);self.assertEqual(r['noise_bytes'],0)
    def test_bad_length_cannot_swallow_good_reply(self):
        good=status(20,b'\x01\x02')
        prefix=b'\xff\xff\x14\xfa\x00'
        r=m.analyze(prefix+good,b'',{20:2})
        self.assertEqual(r['missing'],[]);self.assertEqual(r['noise_bytes'],len(prefix))
    def test_incomplete_tail_is_not_called_definite_noise(self):
        good=status(20,b'\x01\x02')
        for n in range(1,len(good)):
            r=m.analyze(good[:n],b'',{20:2})
            self.assertEqual(r['noise_bytes'],0)
            self.assertEqual(r['incomplete_bytes'],n)
            self.assertEqual(r['missing'],[20])
    def test_bad_checksum_is_detected(self):
        bad=bytearray(status(20,b'\x01\x02'));bad[-1]^=1
        r=m.analyze(bad,b'',{20:2})
        self.assertEqual(r['missing'],[20]);self.assertGreater(r['noise_bytes'],0)
    def test_duplicate_unexpected_and_error(self):
        r=m.analyze(status(21,b'\x01')+status(20,b'\x01')+status(20,b'\x02')+m.packet(22,4,b'\x01'),b'',{20:1,22:1})
        self.assertEqual(r['unexpected_frames'],1);self.assertEqual(r['duplicates'],1)
        self.assertEqual(r['status_errors'],{22:4})
    def test_ranges(self):
        self.assertEqual(m.parse_ids('10-12,20,12'),[10,11,12,20])
        for value in ('14-10','254','1-2-3'):
            with self.assertRaises(ValueError):m.parse_ids(value)

if __name__=='__main__':unittest.main()
