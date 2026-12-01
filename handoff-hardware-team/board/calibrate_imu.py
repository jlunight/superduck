#!/usr/bin/env python3
"""引导式 IMU 安装标定：默认先俯趴，再直立；--supine 改为先仰躺。最后 S 保存。

摆位时约10Hz实时显示，回车后采样20Hz；保存前可观察候选mount。
只发送 READ（IMU ID200 地址56/20字节、舵机卸力状态）；不运行模型或驱动舵机。
只改 calibration.toml 的 [imu].mount（sensor→trunk，wxyz），保留所有舵机零位。
"""
import argparse
import ast
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import signal
import statistics
import struct
import sys
import termios
import time
import uuid
import unicodedata

import scan_bus
from zero_pose import calibration, check_processes
from calibrate_zero import digest, write_new, unchanged, install_candidate

VERSION = 'imu-mount-live-v4'
EXPECTED = {'prone':[1.,0.,0.], 'supine':[-1.,0.,0.], 'upright':[0.,0.,-1.]}
POSE_NAMES = {'prone':'俯趴', 'supine':'仰躺', 'upright':'直立'}
POSES = {
    'prone':'第1步：俯趴，白色躯干正面（胸口）朝下、背面朝上。用支撑物垫稳躯干，以躯干为基准，别让头、腿或线缆把它顶斜。',
    'supine':'第1步：仰躺，白色躯干背面朝下、前面朝上。用支撑物垫稳躯干，以躯干为基准，别让头或脚把它顶斜。',
    'upright':'第2步：用手或支架托住白色躯干，摆成正常直立，顶部朝上，前后左右摆正；脚可着地，不靠舵机站住。躯干顶面应水平，若HOME本身前倾，不能把它当水平参考。不要执行init或运行模型。',
}


def dot(a,b): return sum(x*y for x,y in zip(a,b))
def length(v): return math.sqrt(dot(v,v))
def unit(v):
    n=length(v)
    if not math.isfinite(n) or n<1e-9: raise ValueError('参考向量无效，无法计算安装方向')
    return [x/n for x in v]
def cross(a,b): return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def angle(a,b): return math.degrees(math.acos(max(-1.,min(1.,dot(unit(a),unit(b))))))
def p95(values): return sorted(values)[max(0,math.ceil(len(values)*.95)-1)]
def rotate(q,v):
    t=[2*x for x in cross(q[1:],v)];c=cross(q[1:],t)
    return [v[i]+q[0]*t[i]+c[i] for i in range(3)]


def level_mount(old_mount, gravity_sensor):
    """Trim tilt at an operator-confirmed level pose, retaining prior yaw setup.

    Left-compose the shortest body-frame rotation from measured gravity to down.
    A single gravity reference cannot determine or validate installation yaw.
    This is a small residual correction, not a replacement for the two poses.
    """
    old = unit(old_mount)
    g = unit(rotate(old, unit(gravity_sensor)))
    down = [0., 0., -1.]
    correction = angle(g, down)
    if correction > 15:
        raise ValueError(f'当前总倾角 {correction:.1f}° 超过水平微调的15°范围；请检查躯干是否摆正，或使用两姿态安装方向校准')
    delta = unit([1+dot(g, down), *cross(g, down)])
    # Hamilton product delta * old: sensor -> old body -> corrected body.
    w, xyz = delta[0], delta[1:]
    v, cross_part = old[1:], cross(xyz, old[1:])
    q = unit([w*old[0]-dot(xyz,v),
              *[w*v[i]+old[0]*xyz[i]+cross_part[i] for i in range(3)]])
    if q[0] < 0:q = [-x for x in q]
    after = unit(rotate(q, gravity_sensor))
    def tilts(v):
        return {'forward_deg':math.degrees(math.atan2(v[0],-v[2])),
                'left_deg':math.degrees(math.atan2(v[1],-v[2]))}
    return q, {'correction_deg':correction, 'delta_wxyz':delta,
               'before':tilts(g), 'after':tilts(after),
               'gravity_before':g, 'gravity_after':after,
               'physical_level_confirmed':True, 'yaw_recalibrated':False,
               'independent_pose_check':False}


def matrix_quaternion(m):
    t=sum(m[i][i] for i in range(3))
    if t>0:
        s=2*math.sqrt(1+t)
        q=[s/4,(m[2][1]-m[1][2])/s,(m[0][2]-m[2][0])/s,(m[1][0]-m[0][1])/s]
    else:
        i=max(range(3),key=lambda k:m[k][k]);j=(i+1)%3;k=(i+2)%3
        s=2*math.sqrt(max(0.,1+m[i][i]-m[j][j]-m[k][k]))
        q=[(m[k][j]-m[j][k])/s,0.,0.,0.]
        q[i+1]=s/4;q[j+1]=(m[j][i]+m[i][j])/s;q[k+1]=(m[k][i]+m[i][k])/s
    q=unit(q)
    return [-v for v in q] if q[0]<0 else q


def fit_mount(first,upright,first_pose='prone'):
    """Two known gravity directions determine sensor-to-trunk rotation.

    Prone gives +body X, supine gives -body X; upright gives -body Z.
    The chosen pair should be 90deg apart.
    Orthogonalise X/Z symmetrically, then Y = Z cross X for right-handed axes.
    The residuals below use the fitted references; they are not an independent
    validation of the operator's physical pose alignment.
    """
    if first_pose not in ('prone','supine'): raise ValueError('第一姿态必须是 prone 或 supine')
    name=POSE_NAMES[first_pose]
    separation=angle(first,upright)
    if abs(separation-90)>8:
        raise ValueError(f'{name}与直立的重力夹角为 {separation:.1f}°，偏离90°超过8°；请检查{name}时是否被头脚顶斜，直立时躯干是否摆正')
    x=[EXPECTED[first_pose][0]*v for v in unit(first)];z=[-v for v in unit(upright)]
    u=unit([a+b for a,b in zip(x,z)]);v=unit([a-b for a,b in zip(x,z)])
    x=unit([a+b for a,b in zip(u,v)]);z=unit([a-b for a,b in zip(u,v)])
    y=unit(cross(z,x));z=unit(cross(x,y));matrix=[x,y,z]
    q=matrix_quaternion(matrix)
    errors={first_pose:angle(rotate(q,first),EXPECTED[first_pose]),
            'upright':angle(rotate(q,upright),EXPECTED['upright'])}
    if max(errors.values())>4.01: raise ValueError('安装旋转拟合失败，请重新摆放参考姿态')
    return q,{'first_pose':first_pose,'separation_deg':separation,'sensor_to_body_matrix':matrix,
              'fit_errors_deg':errors,'independent_pose_check':False}


def mount_span(source):
    text=source.decode('utf-8');section=None;offset=0;found=[];sections=0
    for line in text.splitlines(keepends=True):
        clean=line.split('#',1)[0].strip().lstrip('\ufeff')
        if clean.startswith('['):
            section=clean
            sections+=int(section=='[imu]')
        elif section=='[imu]' and re.match(r'^mount\s*=',clean):
            m=re.fullmatch(r'([ \t]*mount[ \t]*=[ \t]*)(\[[^\]\r\n]*\])([ \t]*(?:#[^\r\n]*)?\r?\n?)',line)
            if not m: raise ValueError('mount 需为一行四元数，例如 mount = [1, 0, 0, 0]')
            try: q=ast.literal_eval(m[2])
            except (SyntaxError,ValueError) as e: raise ValueError('原 mount 格式无效') from e
            if not isinstance(q,list) or len(q)!=4 or any(type(v) not in (float,int) or not math.isfinite(v) for v in q):
                raise ValueError('原 mount 需要4个有限数 [w,x,y,z]')
            if abs(length(q)-1)>.05: raise ValueError('原 mount 不是单位四元数，请核对校准文件')
            found.append((offset+m.start(2),offset+m.end(2),unit(q)))
        offset+=len(line)
    if sections!=1 or len(found)!=1: raise ValueError('需要且只能有一处 [imu] 和一行 mount；没有修改文件')
    return text,found[0]


def decode(data):
    if len(data)!=20: raise ValueError('IMU不是本机20字节格式')
    xyz=list(struct.unpack_from('<3e',data,6));n2=dot(xyz,xyz)
    if data[6:12]==bytes(6) or not all(math.isfinite(v) for v in xyz) or n2>1.02:
        raise ValueError('IMU四元数无效或尚未初始化')
    w,x,y,z=unit([math.sqrt(max(0.,1-n2)),*xyz])
    g=unit([2*(w*y-x*z),-2*(w*x+y*z),-(1-2*(x*x+y*y))])
    accel=list(struct.unpack_from('<3h',data,12));gyro=list(struct.unpack_from('<3h',data,0))
    return {'gravity_sensor':g,'gyro_raw':gyro,'accel_raw':accel,'counter':data[18],
            'flags_raw':data[19],'accel_quat_error_deg':angle(g,[-v for v in accel]),
            'gyro_dps':length(gyro)*.0175}


def unloaded(fd,ids):
    check_processes()
    for sid in ids:
        reply=None
        for _ in range(3):
            reply=scan_bus.checked_reply(fd,sid,2,bytes((40,1)),1,.03)
            if reply is not None: break
        if reply!=b'\0':
            reason='仍上力' if reply is not None else '无法确认卸力'
            raise RuntimeError(f'ID{sid} {reason}；先卸力再标定。脚本不会发送舵机控制指令')


def read_imu(fd):
    reply=scan_bus.exchange(fd,scan_bus.packet(200,2,bytes((56,20))),{200:20},.03).get(200)
    if reply is None: raise ValueError('IMU超时')
    status,data=reply
    if status: raise ValueError(f'IMU协议错误 0x{status:02x}')
    result=decode(data);result['payload_hex']=data.hex()
    return result


class LivePanel:
    """Reserve data rows above an untouched canonical terminal input line."""
    def __init__(self,mount,label,prompt,reference=None):
        self.mount=mount;self.label=label;self.prompt=prompt;self.reference=reference
        self.ansi=sys.stdout.isatty() and os.environ.get('TERM','')!='dumb'
        self.count=6;self.last_draw=-math.inf;self.counter=None;self.changed_at=None
        self.misses=0;self.total_misses=0;self.closed=False
        print('\n实时 IMU | '+label+' | 前/左倾为正，后/右倾为负；角速度单位 °/s。',flush=True)
        if self.ansi:
            sys.stdout.write('\n'*self.count+prompt);sys.stdout.flush()
        else:print(prompt,flush=True)

    @staticmethod
    def clip(text,columns):
        width=0;out=[]
        for char in text:
            step=0 if unicodedata.combining(char) else 2 if unicodedata.east_asian_width(char) in ('W','F') else 1
            if width+step>columns:break
            out.append(char);width+=step
        return ''.join(out)

    def lines(self,row,error,phase,latency_ms,now):
        if error is not None:
            self.misses+=1;self.total_misses+=1
            return [phase+' | 本次无有效数据',
                    '前后倾 -- | 左右倾 -- | 角速度 --',
                    '躯干重力 -- | 传感器重力 --',
                    '错误：'+str(error),
                    f'连续未答/无效 {self.misses} | 累计 {self.total_misses} | 本次 {latency_ms:.1f} ms',
                    '不会拿上一帧的值冒充本次数据；Ctrl+C 可退出。']
        self.misses=0
        if self.counter!=row['counter']:
            self.changed_at=now;self.counter=row['counter']
        stale=now-self.changed_at
        g=unit(rotate(self.mount,row['gravity_sensor']))
        gyro=rotate(self.mount,[v*.0175 for v in row['gyro_raw']])
        def tilt(component):
            return '--' if math.hypot(component,g[2])<.1 else f'{math.degrees(math.atan2(component,-g[2])):+.1f}°'
        data_status='在线' if stale<.5 else f'应答但计数未更新 {stale:.1f}s'
        reference=(f'与第一姿态夹角 {angle(self.reference,row["gravity_sensor"]):.1f}°（两参考要求90±8°）'
                   if self.reference is not None else f'融合重力/负加速度夹角 {row["accel_quat_error_deg"]:.2f}°')
        return [f'{phase} | 前后倾 {tilt(g[0])} | 左右倾 {tilt(g[1])}',
                '角速度 X {:+.2f} Y {:+.2f} Z {:+.2f} | 模长 {:.2f}'.format(*gyro,row['gyro_dps']),
                '躯干重力 X {:+.3f} Y {:+.3f} Z {:+.3f}'.format(*g),
                '传感器重力 X {:+.3f} Y {:+.3f} Z {:+.3f}'.format(*row['gravity_sensor']),
                f'{data_status} | 样本 {row["counter"]} | flags 0x{row["flags_raw"]:02X} | {latency_ms:.1f}ms | 累计未答/无效 {self.total_misses}',
                reference]

    def update(self,row,error=None,phase='摆位',latency_ms=0.):
        now=time.monotonic();lines=self.lines(row,error,phase,latency_ms,now)
        # Every read updates status, but rendering is capped at 10Hz (plain logs 1Hz).
        if now-self.last_draw < (.1 if self.ansi else 1.):return
        self.last_draw=now
        if self.ansi:
            cols=max(10,shutil.get_terminal_size((80,24)).columns-1)
            # Save and restore the cursor so typed s/q and the prompt remain intact.
            sys.stdout.write('\x1b7'+f'\x1b[{self.count}F'+''.join(self.clip(line,cols)+'\x1b[K\n' for line in lines)+'\x1b8')
            sys.stdout.flush()
        else:print(' | '.join(lines),flush=True)

    def close(self):
        if not self.closed:print('',flush=True);self.closed=True


def live_answer(fd,mount,label,prompt,allowed,reference=None):
    """READ at 10Hz while waiting for a full line; no terminal mode changes."""
    if not sys.stdin.isatty():return answer(prompt)
    panel=LivePanel(mount,label,prompt,reference)
    try:
        while True:
            if select.select([sys.stdin],[],[],0)[0]:
                line=sys.stdin.readline()
                if line=='':raise EOFError
                value=line.strip().lower()
                if value in ('q','quit','exit'):raise KeyboardInterrupt
                if value in allowed:return value
                panel.close();print('输入无效，请按提示操作。',flush=True)
                panel=LivePanel(mount,label,prompt,reference)
            started=time.monotonic()
            try:row=read_imu(fd);error=None
            except ValueError as exc:row=None;error=str(exc)
            # Enter echoes a newline; do not repaint a block anchored to the old line.
            if not select.select([sys.stdin],[],[],0)[0]:
                panel.update(row,error,latency_ms=(time.monotonic()-started)*1000)
            select.select([sys.stdin],[],[],max(0.,.1-(time.monotonic()-started)))
    finally:panel.close()


def capture(fd,seconds,panel=None):
    # Read while settling; stale startup/fusion output is not a reference.
    for i in range(20):
        start=time.monotonic()
        try:row=read_imu(fd);error=None
        except ValueError as exc:row=None;error=str(exc)
        if panel:panel.update(row,error,phase='静置1秒',latency_ms=(time.monotonic()-start)*1000)
        time.sleep(max(0.,.05-(time.monotonic()-start)))
    rows=[];started=time.monotonic();n=math.ceil(seconds*20)
    for i in range(n):
        time.sleep(max(0.,started+i*.05-time.monotonic()))
        before=time.monotonic();row={'t':before-started}
        try: row.update(read_imu(fd))
        except ValueError as e: row['error']=str(e)
        row['read_ms']=(time.monotonic()-before)*1000;rows.append(row)
        if panel:panel.update(row if 'error' not in row else None,row.get('error'),phase=f'采样 {i+1}/{n}',latency_ms=row['read_ms'])
        elif i%20==0:print(f'  采样 {i//20+1}/{math.ceil(seconds)} 秒，请保持躯干不动。',flush=True)
    return rows


def quality(rows):
    good=[r for r in rows if 'gravity_sensor' in r]
    if len(good)<20 or len(good)<.95*len(rows): raise ValueError(f'有效应答不足：{len(good)}/{len(rows)}，检查IMU和总线')
    g=unit([statistics.mean(r['gravity_sensor'][i] for r in good) for i in range(3)])
    scatter=[angle(g,r['gravity_sensor']) for r in good]
    changed=sum(a['counter']!=b['counter'] for a,b in zip(good,good[1:]))
    if changed<.9*(len(good)-1): raise ValueError('IMU样本计数更新不足，数据可能冻结，未采用')
    if p95(scatter)>1.5 or max(scatter)>3:
        raise ValueError(f'姿态未稳定：95%波动 {p95(scatter):.2f}°，最大 {max(scatter):.2f}°，请垫稳后重采')
    gyro=p95([r['gyro_dps'] for r in good])
    if gyro>3: raise ValueError(f'采样时仍在转动（95%角速度 {gyro:.2f}°/s），请保持不动后重采')
    mismatch=p95([r['accel_quat_error_deg'] for r in good])
    if mismatch>5: raise ValueError(f'加速度与融合重力差 {mismatch:.2f}°，请静置，等待IMU稳定后重采')
    return {'gravity_sensor':g,'samples':len(good),'attempts':len(rows),'counter_changes':changed,
            'spread95_deg':p95(scatter),'max_spread_deg':max(scatter),'gyro95_dps':gyro,'accel_quat95_deg':mismatch}


def answer(prompt):
    value=input(prompt).strip().lower()
    if value in ('q','quit','exit'): raise KeyboardInterrupt
    return value


def pose(fd,ids,name,args,folder,sequence,mount,reference=None):
    while True:
        print('\n'+POSES[name],flush=True)
        unloaded(fd,ids)
        live_answer(fd,mount,'旧 mount（仅参考，请按实物摆正）','摆稳后按回车采样；q + 回车退出：',{'q',''},reference)
        unloaded(fd,ids)
        panel=LivePanel(mount,'旧 mount | 正式采样','正在采样，请保持不动；Ctrl+C 退出。',reference)
        try:rows=capture(fd,args.seconds,panel)
        finally:panel.close()
        sequence[0]+=1
        path=folder/f'{sequence[0]:02d}-{name}.json'
        report={'pose':name,'declared_gravity_body':EXPECTED[name],
                'captured_utc':datetime.now(timezone.utc).isoformat(),'samples':rows}
        try:
            summary=quality(rows)
        except ValueError as e:
            report['rejected']=str(e)
            write_new(path,(json.dumps(report,ensure_ascii=False,indent=2)+'\n').encode())
            print('未采用：'+str(e),flush=True)
            continue
        report['summary']=summary
        write_new(path,(json.dumps(report,ensure_ascii=False,indent=2)+'\n').encode())
        unloaded(fd,ids)
        print(f'已采集：{summary["samples"]}帧，姿态波动 {summary["spread95_deg"]:.2f}°。',flush=True)
        return {'file':str(path),**summary}


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port',default='/dev/ttyS0')
    p.add_argument('--calibration',type=Path,default=Path(__file__).resolve().with_name('calibration.toml'))
    p.add_argument('--output-dir',type=Path,default=Path(__file__).resolve().parent/'imu-calibrations')
    p.add_argument('--seconds',type=float,default=3,help='每姿态采样秒数，默认3秒，范围2..10')
    p.add_argument('--supine',action='store_true',help='第一姿态改为仰躺（背面朝下）；默认俯趴（正面朝下），第二姿态均为直立')
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--apply',action='store_true',help='两组参考检查通过后备份并启用；否则最后输入s才启用')
    mode.add_argument('--preview',action='store_true',help='只生成候选文件和报告，不启用')
    args=p.parse_args(argv)
    first_pose='supine' if args.supine else 'prone'
    first_name=POSE_NAMES[first_pose]
    if not math.isfinite(args.seconds) or not 2<=args.seconds<=10: p.error('--seconds 需要2..10')
    target=args.calibration.resolve();source=target.read_bytes();text,(a,b,old_q)=mount_span(source)
    joints,sha=calibration(target)
    if digest(source)!=sha: raise RuntimeError('读取期间校准文件变化，请重新运行')
    check_processes()
    root=args.output_dir.resolve();root.mkdir(parents=True,exist_ok=True)
    folder=root/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]);folder.mkdir()
    previous=folder/'previous.toml';write_new(previous,source)
    print(f'{VERSION}\n记录目录：{folder}\n本次顺序：{first_name} → 直立。第一姿态请按提示摆放，俯趴和仰躺不可混用。以白色躯干为准，IMU需固定牢。先卸力并停止robotd/guard.sh。直立时用手或支架托住躯干。\n只读传感器，不驱动任何舵机；Ctrl+C或q退出，原校准保留。',flush=True)
    fd=None;handlers={}
    def interrupted(signum,frame): raise KeyboardInterrupt
    try:
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):handlers[sig]=signal.signal(sig,interrupted)
        fd=scan_bus.open_port(args.port);unloaded(fd,joints);sequence=[0]
        while True:
            first=pose(fd,joints,first_pose,args,folder,sequence,old_q)
            q=fit=None
            while True:
                upright=pose(fd,joints,'upright',args,folder,sequence,old_q,first['gravity_sensor'])
                try:
                    q,fit=fit_mount(first['gravity_sensor'],upright['gravity_sensor'],first_pose);break
                except ValueError as e:
                    print(str(e),flush=True)
                    if answer(f'回车重采直立；r重新从{first_name}开始；q退出：')=='r':break
            if q is not None:break
        rendered='['+', '.join(f'{v:.9f}' for v in q)+']'
        candidate=(text[:a]+rendered+text[b:]).encode('utf-8')
        new=folder/'calibration.toml';write_new(new,candidate)
        after,_=calibration(new)
        if after!=joints:raise RuntimeError('生成校准时舵机值发生变化，拒绝保存')
        mount_span(candidate)
        report={'version':VERSION,'source_path':str(target),'source_sha256':sha,'old_mount_wxyz':old_q,
                'new_mount_wxyz':q,'first_pose':first_pose,'poses':{first_pose:first,'upright':upright},
                'method':first_pose+'-upright-two-reference','fit':fit,'candidate_sha256':digest(candidate),
                'physical_reference':'operator-declared trunk poses; mechanical references determine accuracy',
                'body_axes':{'x':'forward','y':'left','z':'up'}}
        write_new(folder/'result.json',(json.dumps(report,ensure_ascii=False,indent=2)+'\n').encode())
        print(f'\n{first_name}与直立参考的采样和拟合检查通过。\n原 mount = '+str(old_q)+'\n新 mount = '+rendered,flush=True)
        print(f'两姿态夹角：{fit["separation_deg"]:.2f}°；{first_name}/直立拟合偏差：{fit["fit_errors_deg"][first_pose]:.2f}° / {fit["fit_errors_deg"]["upright"]:.2f}°。\n这是参考拟合误差，不是独立姿态验收；准确度取决于实物摆正。\n候选文件：{new}\n旧文件备份：{previous}',flush=True)
        apply=args.apply
        if not args.apply and not args.preview:
            unloaded(fd,joints)
            apply=live_answer(fd,q,'本次候选 mount（尚未保存）','s + 回车保存；直接回车仅保留候选；q + 回车退出：',{'s',''})=='s'
        if apply:
            unloaded(fd,joints);unchanged(target,sha)
            saved_handlers={sig:signal.signal(sig,signal.SIG_IGN) for sig in handlers}
            try:
                install_candidate(target,new,sha,previous)
                print(f'已启用：{target}（只修改[imu].mount）。下次启动robotd加载；本脚本不会执行init或模型。',flush=True)
                write_new(folder/'applied.json',(json.dumps({'applied_utc':datetime.now(timezone.utc).isoformat(),'sha256':digest(candidate)})+'\n').encode())
            finally:
                for sig,handler in saved_handlers.items():signal.signal(sig,handler)
        else:print('候选已保存，活动 calibration.toml 未修改。',flush=True)
    finally:
        if fd is not None:
            try:fcntl.ioctl(fd,termios.TIOCNXCL)
            finally:os.close(fd)
        for sig,handler in handlers.items():signal.signal(sig,handler)
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (KeyboardInterrupt,EOFError):print('\n标定已退出；已保存的采样和备份保留。');raise SystemExit(130)
    except (OSError,ValueError,RuntimeError) as e:print('错误：'+str(e),file=sys.stderr);raise SystemExit(1)
