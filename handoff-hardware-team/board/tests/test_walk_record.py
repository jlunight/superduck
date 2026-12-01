"""Test recording against a fake robotd/socket and fake child, never real hardware."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest

BOARD=Path(__file__).resolve().parents[1]


class Robot:
    def __init__(self,path):
        self.methods=[];self.done=False;self.path=str(path)
        self.sock=socket.socket(socket.AF_UNIX);self.sock.bind(self.path);self.sock.listen();self.sock.settimeout(.05)
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()
    def loop(self):
        while not self.done:
            try:c,_=self.sock.accept()
            except socket.timeout:continue
            except OSError:return
            with c:
                d=json.loads(c.makefile('rb').readline());self.methods.append(d['method'])
                result={'healthy':True,'battery':{'volts':7.8},'imu':{'ready':True}} if d['method']=='robot.health' else {'stopped':True}
                c.sendall((json.dumps({'jsonrpc':'2.0','id':1,'result':result})+'\n').encode())
    def close(self):
        self.done=True;self.thread.join(1);self.sock.close()


class RecordCli(unittest.TestCase):
    def run_case(self, mode='ok', child_rc=0, repeat=False, interrupt=False, preview=False):
        with tempfile.TemporaryDirectory(prefix='walk-record-') as td:
            root=Path(td)
            (root/'walk_record.py').write_bytes((BOARD/'walk_record.py').read_bytes())
            (root/'calibration.toml').write_text('original calibration\n')
            (root/'robotd-walk-p3.toml').write_text('original settings\n')
            (root/'robotd.log').write_text('original log\n')
            robot=Robot(root/'robot.sock')
            (root/'launcher.py').write_text('import walk_record,sys\nwalk_record.SOCKET=sys.argv.pop(1)\nraise SystemExit(walk_record.main())\n')
            control=root/'robotctl'
            control.write_text('#!'+sys.executable+'\n'+'''import json,time,os
mode=os.environ['FAKE_MONITOR_MODE']
if mode=='no_state':raise SystemExit(1)
start=time.monotonic()
while True:
 elapsed=time.monotonic()-start
 if mode=='drop' and elapsed>.4:raise SystemExit(2)
 p={'t':elapsed,'joints':[0]*15,'targets':[0]*15,'gyro':[0]*3,'safety':{'gravity':[0,0,-1],'fallen':False,'limp':False},'move':{'applied':[.1,0,0]},'policy':'held'}
 print(json.dumps({'method':'robot.state','params':p}),flush=True)
 time.sleep(.02)
''');control.chmod(0o755)
            (root/'walk_run.py').write_text('''from pathlib import Path
import os,time,json,sys
Path('child_started').write_text(json.dumps(sys.argv[1:]))
print('fake walk started',flush=True)
time.sleep(float(os.environ['FAKE_CHILD_SECONDS']))
raise SystemExit(int(os.environ['FAKE_CHILD_RC']))
''')
            command=[sys.executable,'-B',str(root/'launcher.py'),robot.path,'0.1','5']
            if preview:command+=['--preview']
            env={**os.environ,'FAKE_MONITOR_MODE':mode,'FAKE_CHILD_SECONDS':'10' if interrupt or mode=='drop' else '.8','FAKE_CHILD_RC':str(child_rc)}
            child=None
            try:
                for _ in range(2 if repeat else 1):
                    child=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,env=env)
                    if interrupt:
                        until=time.monotonic()+5
                        while not (root/'child_started').exists() and time.monotonic()<until:time.sleep(.02)
                        self.assertTrue((root/'child_started').exists())
                        child.send_signal(signal.SIGINT)
                    out,_=child.communicate(timeout=10)
                result=[]
                for folder in sorted((root/'exp').glob('walk-*')):
                    r=json.loads((folder/'result.json').read_text())
                    state=[json.loads(l) for l in (folder/'state.jsonl').read_text().splitlines()]
                    health=[json.loads(l) for l in (folder/'health.jsonl').read_text().splitlines()]
                    result.append((r,state,health,(folder/'calibration.toml.before').read_text()))
                self.assertEqual((root/'calibration.toml').read_text(),'original calibration\n')
                argv=json.loads((root/'child_started').read_text()) if (root/'child_started').exists() else None
                return child.returncode,out,result,list(robot.methods),argv
            finally:
                if child and child.poll() is None:child.kill();child.wait()
                robot.close()
    def test_normal_and_repeat_preserve_parameters_and_history(self):
        code,out,result,methods,argv=self.run_case(repeat=True)
        self.assertEqual(code,0,out);self.assertEqual(len(result),2)
        self.assertEqual(argv,['0.1','5.0','0.0','0.0'])
        self.assertEqual(set(methods),{'robot.health'})
        for r,state,health,cal in result:
            self.assertGreater(len(state),15);self.assertGreater(len(health),1)
            self.assertIn('received_utc',state[0]);self.assertIn('targets',state[0]['params'])
            self.assertEqual(cal,'original calibration\n');self.assertEqual(r['exit_code'],0)
    def test_no_state_refuses_to_start_child(self):
        code,out,result,methods,argv=self.run_case(mode='no_state')
        self.assertNotEqual(code,0);self.assertIsNone(argv)
        self.assertNotIn('robot.stop',methods)
    def test_child_failure_is_propagated_and_stopped(self):
        code,out,result,methods,argv=self.run_case(child_rc=7)
        self.assertEqual(code,7,out);self.assertIn('robot.stop',methods)
    def test_monitor_disconnect_stops_child(self):
        code,out,result,methods,argv=self.run_case(mode='drop')
        self.assertNotEqual(code,0,out);self.assertIsNotNone(argv);self.assertIn('robot.stop',methods)
        self.assertIsNotNone(result[0][0]['recording_error'])
    def test_sigint_stops_and_keeps_logs(self):
        code,out,result,methods,argv=self.run_case(interrupt=True)
        self.assertEqual(code,130,out);self.assertIn('robot.stop',methods)
        self.assertEqual(len(result),1);self.assertGreater(len(result[0][1]),0)
    def test_preview_makes_no_connection_or_child_or_logs(self):
        code,out,result,methods,argv=self.run_case(preview=True)
        self.assertEqual(code,0,out);self.assertEqual(result,[]);self.assertEqual(methods,[]);self.assertIsNone(argv)

if __name__=='__main__':unittest.main()
