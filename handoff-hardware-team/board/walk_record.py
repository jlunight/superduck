#!/usr/bin/env python3
"""Run the existing walk_run.py with independent state and health recording.

Usage: python3 walk_record.py 0.3 5 [vy] [vyaw]
Requires robotd already initialized. --preview prints the plan without connecting.
No model/gain/calibration changes and no automatic init or service restart.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid

ROOT = Path(__file__).resolve().parent
SOCKET = '/tmp/robotd.sock'


def stamp():
    return datetime.now(timezone.utc).isoformat()


def rpc(method):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(2)
        s.connect(SOCKET)
        s.sendall((json.dumps({'jsonrpc':'2.0','id':1,'method':method,'params':{}})+'\n').encode())
        with s.makefile('rb') as stream:
            for line in stream:
                data = json.loads(line)
                if data.get('id') == 1:
                    if 'error' in data:
                        raise RuntimeError(str(data['error']))
                    return data['result']
    raise RuntimeError(method+': connection closed before reply')


def save_json(path, data):
    with path.open('x') as out:
        json.dump(data,out,ensure_ascii=False,indent=2)
        out.write('\n')


def snapshot(folder, suffix):
    manifest = {}
    for name in ('calibration.toml','robotd-walk-p3.toml','walk_run.py','watch.py','guard.sh','robotd.log','guard.log'):
        path = ROOT/name
        if not path.is_file():
            continue
        if name.endswith('.log'):
            with path.open('rb') as inp:
                inp.seek(max(0,path.stat().st_size-1024*1024))
                data=inp.read()
        else:
            data=path.read_bytes()
        (folder/(name+'.'+suffix)).write_bytes(data)
        manifest[name]={'sha256':hashlib.sha256(data).hexdigest(),'bytes':len(data)}
    return manifest


class Recorder:
    def __init__(self, folder):
        self.folder=folder
        self.done=threading.Event()
        self.ready=threading.Event()
        self.error=None
        self.last=0.
        self.frames=0
        self.latest=None
        self.mon=None
        self.errfile=None
        self.threads=[]
    def start(self):
        self.errfile=(self.folder/'monitor.stderr').open('x')
        self.mon=subprocess.Popen([str(ROOT/'robotctl'),'--robot-socket',SOCKET,'monitor','--json','--hz','50'],
                                  stdout=subprocess.PIPE,stderr=self.errfile,text=True,start_new_session=True)
        self.threads=[threading.Thread(target=self.states,daemon=True),threading.Thread(target=self.health,daemon=True)]
        for t in self.threads:t.start()
    def states(self):
        try:
            with (self.folder/'state.jsonl').open('x',buffering=1) as out:
                for line in self.mon.stdout:
                    value=json.loads(line)
                    if value.get('method')!='robot.state':continue
                    params=value['params']
                    if not all(k in params for k in ('t','joints','targets','gyro','safety','move')):
                        raise RuntimeError('robot.state 缺少诊断字段')
                    now=time.monotonic()
                    value['received_utc']=stamp()
                    value['received_monotonic']=now
                    out.write(json.dumps(value,ensure_ascii=False)+'\n')
                    self.frames+=1;self.last=now;self.latest=params;self.ready.set()
            if not self.done.is_set():self.error='状态记录连接已断开'
        except Exception as exc:
            if not self.done.is_set():self.error='状态记录失败：'+str(exc)
    def health(self):
        try:
            with (self.folder/'health.jsonl').open('x',buffering=1) as out:
                while not self.done.is_set():
                    row={'utc':stamp(),'monotonic':time.monotonic()}
                    try:row['health']=rpc('robot.health')
                    except Exception as exc:row['error']=str(exc)
                    out.write(json.dumps(row,ensure_ascii=False)+'\n')
                    self.done.wait(.5)
        except Exception as exc:
            if not self.done.is_set():self.error='健康记录失败：'+str(exc)
    def check(self):
        if self.error:raise RuntimeError(self.error)
        if self.mon.poll() is not None:raise RuntimeError('状态监测程序已退出')
        if not self.last or time.monotonic()-self.last>1.:
            raise RuntimeError('超过 1 秒没有新状态，停止本次测试')
    def close(self):
        self.done.set()
        if self.mon:
            if self.mon.poll() is None:
                self.mon.terminate()
                try:self.mon.wait(timeout=2)
                except subprocess.TimeoutExpired:self.mon.kill();self.mon.wait()
            for t in self.threads:t.join(3)
            if self.mon.stdout:self.mon.stdout.close()
        if self.errfile:self.errfile.close()


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('vx',type=float,help='前进速度指令 m/s')
    p.add_argument('seconds',type=float,help='行走持续秒数')
    p.add_argument('vy',type=float,nargs='?',default=0.)
    p.add_argument('vyaw',type=float,nargs='?',default=0.)
    p.add_argument('--preview',action='store_true',help='仅显示计划，不连接或运动')
    a=p.parse_args(argv)
    if not all(math.isfinite(v) for v in (a.vx,a.seconds,a.vy,a.vyaw)) or a.seconds<=0:
        p.error('参数必须为有限数，seconds 必须大于 0')
    cmd=[sys.executable,'-u',str(ROOT/'walk_run.py'),str(a.vx),str(a.seconds),str(a.vy),str(a.vyaw)]
    print(f'行走指令：vx={a.vx:g} m/s，vy={a.vy:g} m/s，vyaw={a.vyaw:g} rad/s，持续 {a.seconds:g} 秒。',flush=True)
    if a.preview:
        print('预览完成；没有连接 robotd 或发送动作。实际运行会调用原 walk_run.py，并保存独立日志。')
        return 0
    folder=ROOT/'exp'/('walk-'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    folder.mkdir(parents=True)
    print('记录目录：'+str(folder),flush=True)
    print('沿用原行走脚本；先确认已完成 init，并在旁保护。不会自动 init。',flush=True)
    record=Recorder(folder);child=None;rc=1;handlers={};reason='';relay=None
    def interrupted(signum,frame):raise KeyboardInterrupt
    try:
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):handlers[sig]=signal.signal(sig,interrupted)
        before=snapshot(folder,'before')
        health=rpc('robot.health')
        if not health.get('healthy'):
            raise RuntimeError('robotd 尚未健康就绪：'+str(health.get('reason',health)))
        save_json(folder/'run.json',{'started_utc':stamp(),'command':cmd,'initial_health':health,'files':before})
        record.start()
        if not record.ready.wait(3):raise RuntimeError(record.error or '未收到状态，未开始行走')
        record.check()
        if record.latest['safety'].get('fallen') or record.latest['safety'].get('limp'):
            raise RuntimeError('当前状态为跌倒或保护模式，未开始行走')
        if record.latest.get('policy') not in ('held','stand'):
            raise RuntimeError('当前不在 held/stand 状态，请先完成 init')
        child=subprocess.Popen(cmd,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,start_new_session=True)
        def relay_output():
            try:
                with (folder/'runner.log').open('x',buffering=1) as out:
                    for line in child.stdout:
                        out.write(line)
                        try:print(line,end='',flush=True)
                        except BrokenPipeError:pass
            except Exception as exc:
                record.error='行走输出记录失败：'+str(exc)
        relay=threading.Thread(target=relay_output,daemon=True);relay.start()
        while child.poll() is None:
            record.check();time.sleep(.05)
        if relay:relay.join(3)
        if record.error:raise RuntimeError(record.error)
        rc=child.returncode
        reason='original walk_run.py exited'
    except KeyboardInterrupt:
        rc=130;reason='interrupted';print('\n中断测试，发送停止指令。',flush=True)
    except (OSError,ValueError,RuntimeError) as exc:
        reason=str(exc);print('错误：'+reason,file=sys.stderr,flush=True)
    finally:
        for sig in handlers:signal.signal(sig,signal.SIG_IGN)
        if child and rc!=0:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=2)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
            try:
                rpc('robot.stop')
                print('已发送 robot.stop；支撑机身，是否卸力由原脚本/robotd 状态决定。',flush=True)
            except Exception as exc:print('停止指令未确认：'+str(exc),file=sys.stderr)
        if relay:relay.join(3)
        if child and child.stdout:child.stdout.close()
        record.close()
        try:
            after=snapshot(folder,'after')
            save_json(folder/'result.json',{'ended_utc':stamp(),'exit_code':rc,'reason':reason,'state_frames':record.frames,'recording_error':record.error,'files':after})
        except OSError as exc:
            print('保存结束记录失败：'+str(exc),file=sys.stderr);rc=1
        for sig,old in handlers.items():signal.signal(sig,old)
        print('日志已保留：'+str(folder),flush=True)
    return rc if rc>=0 else 1


if __name__=='__main__':raise SystemExit(main())
