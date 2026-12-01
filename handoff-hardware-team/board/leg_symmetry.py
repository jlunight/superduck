#!/usr/bin/env python3
"""Supported, open-loop leg comparison. Preview by default; --check reads only.
--execute asks for support confirmation, pauses an idle robotd if necessary,
runs symmetric joint sweeps + alternating leg motion, releases, restores daemon.
No ONNX inference, ground walking, calibration/EEPROM/PID/profile writes.
"""
import argparse
from datetime import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import termios
import time
import uuid

import scan_bus
from zero_pose import calibration, NAMES, COUNTS_PER_DEG as CPD
from servo_audit import PausedDaemon, pids, decode, read_block

BASE=Path(__file__).resolve().parent
IDS=scan_bus.SERVOS
LEGS=tuple(range(10,15))+tuple(range(20,25))
PARTS=('hip_yaw','hip_roll','hip_pitch','knee','ankle')
LABELS=('髋转向','髋侧摆','髋前后','膝关节','踝关节')
# Native model.rs DEFAULT_POSITION, not the staged local calibration values.
HOME_L=(0.,-.0873,-.4579,-.0049,.4530)
HOME={20+i:math.degrees(q) for i,q in enumerate(HOME_L)}
HOME.update({10+i:-HOME[20+i] for i in range(5)})
LIMITS={10:(-30,25),20:(-25,30),11:(-22,22),21:(-22,22),
        **{sid:(-90,90) for sid in (12,13,14,22,23,24)}}
# From robot_walk.xml: sagittal reflection requires q_right = -q_left
# for all 5 pairs. Alternating gait adds a half-cycle phase shift separately.
WEIGHTS=(.4,.4,1.,1.,1.)
HZ=50
FADE=1.0


def save(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


def smooth(u):
    u=max(0.,min(1.,u));return u*u*(3-2*u)


def stages(args):
    names=list(PARTS) if args.test in ('all','pairs') else ([] if args.test=='gait' else [args.test])
    if args.test in ('all','gait'):names+=['gait']
    period=2.0/args.speed
    result=[]
    for name in names:
        # At 25 Hz, keep >=30 steady feedback opportunities even at speed=6.
        cycles=max(args.cycles*(2 if name=='gait' else 1),math.ceil(1.2/period))
        result.append({'name':name,'period':period,'fade':FADE,'cycles':cycles,
                       'duration':2*FADE+period*cycles})
    return result


def target(stage,t,args):
    """Analytic bounded diagnostic trajectory; it is not a simulated policy output."""
    env=smooth(t/FADE)*smooth((stage['duration']-t)/FADE)
    phase=2*math.pi*(t-FADE)/stage['period']
    out=dict(HOME)
    if stage['name']=='gait':
        for first,mirror,offset in ((20,1,0),(10,-1,math.pi)):
            phi=phase+offset
            h=args.amplitude*env*math.sin(phi)
            k=.6*args.amplitude*env*math.cos(phi)
            # At the nominal frame, foot pitch is hip - knee + ankle.
            # This coordinated waveform keeps that pitch increment zero.
            for joint,delta in ((2,h),(3,k),(4,-h+k)):
                out[first+joint]+=mirror*delta
    else:
        i=PARTS.index(stage['name']);delta=args.amplitude*WEIGHTS[i]*env*math.sin(phase)
        out[20+i]+=delta;out[10+i]-=delta
    return out


def angles(rows,cal):
    return {sid:cal[sid]['sign']*(rows[sid]['raw']-cal[sid]['zero'])/CPD for sid in LEGS if sid in rows}


def raw_goals(q,cal,configs,recovery_start=None):
    out={}
    for sid in LEGS:
        lo,hi=LIMITS[sid]
        if recovery_start is not None:
            start=recovery_start[sid]
            if not min(start,HOME[sid])-.06<=q[sid]<=max(start,HOME[sid])+.06:
                raise RuntimeError(f'ID {sid} HOME 过渡偏离了起点到 HOME 的区间')
            lo=min(lo,start);hi=max(hi,start)
        if not math.isfinite(q[sid]) or not lo-.06<=q[sid]<=hi+.06:
            raise RuntimeError(f'ID {sid} 目标 {q[sid]:.2f}° 超出模型范围 {lo}..{hi}°，没有截断目标')
        raw=round(cal[sid]['zero']+cal[sid]['sign']*q[sid]*CPD)
        low,high=configs[sid]['values']['angle_limits']
        if not max(0,low)<=raw<=min(4095,high):
            raise RuntimeError(f'ID {sid} 目标 raw {raw} 超出编码器/舵机范围 {low}..{high}，没有截断目标')
        out[sid]=raw
    return out


class GoalBus:
    def __init__(self,port):self.fd=scan_bus.open_port(port)
    def close(self):
        try:fcntl.ioctl(self.fd,termios.TIOCNXCL)
        finally:os.close(self.fd)
    def snapshot(self):
        out={}
        for sid in IDS:
            a,aa=read_block(self.fd,sid,0,40,.05);b,bb=read_block(self.fd,sid,40,31,.05)
            if a is None or b is None:raise RuntimeError(f'ID {sid} 无法读取完整配置')
            raw=(a+b).hex();out[sid]={'hex':raw,'values':decode(raw),'attempts':[aa,bb]}
        return out
    def feedback(self):
        req=scan_bus.packet(254,0x82,bytes((40,31))+bytes(IDS))
        before=time.monotonic();replies=scan_bus.exchange(self.fd,req,{sid:31 for sid in IDS},.035)
        end=time.monotonic();rows={}
        for sid,(err,d) in replies.items():
            if err:raise RuntimeError(f'ID {sid} 协议错误 0x{err:02X}')
            u=lambda at:int.from_bytes(d[at:at+2],'little')
            current=u(29);current=-(current&32767) if current&32768 else current
            rows[sid]={'raw':u(16),'goal_raw':u(2),'torque':d[0],'volts':d[22]/10,
                       'temp':d[23],'current_ma':current*6.5,'status':d[25],
                       'acc':d[1],'profile_hex':d[4:8].hex(),'gains':list(d[10:13])}
            if not 0<=rows[sid]['raw']<=4095 or d[0] not in (0,1):
                raise RuntimeError(f'ID {sid} 位置/上力状态超出本脚本支持的单圈范围')
        return (before+end)/2,rows
    def write(self,addr,values):
        width=1 if addr==40 else 2 if addr==42 else None
        if width is None or not values or any(len(x)!=width for x in values.values()):
            raise ValueError('仅允许力矩@40和目标位置@42写入')
        if not set(values)<=set(IDS):raise ValueError('未知舵机 ID')
        if addr==42 and not set(values)<=set(LEGS):raise ValueError('只允许腿部位置目标')
        if addr==40 and any(v not in (b'\0',b'\1') or (v==b'\1' and sid not in LEGS) for sid,v in values.items()):
            raise ValueError('只允许腿部上力')
        req=scan_bus.packet(254,0x83,bytes((addr,width))+b''.join(bytes((sid,))+v for sid,v in values.items()))
        if os.write(self.fd,req)!=len(req):raise OSError('目标写入不完整')
    def goals(self,goals):self.write(42,{sid:int(raw).to_bytes(2,'little') for sid,raw in goals.items()})
    def release(self):
        pending=set(IDS)
        for _ in range(3):
            self.write(40,{sid:b'\0' for sid in pending});time.sleep(.02)
            for sid in list(pending):
                data,_=read_block(self.fd,sid,40,1,.03)
                if data==b'\0':pending.remove(sid)
            if not pending:return
        raise RuntimeError('未确认卸力 ID '+str(sorted(pending))+'，请保持支撑并切断舵机电源')


class Watch:
    def __init__(self,before):
        self.before=before;self.miss=dict.fromkeys(IDS,0);self.lag={};self.cmdmiss=dict.fromkeys(LEGS,0)
    def check(self,rows,goals=None,powered=False,require_all=False):
        now=time.monotonic()
        for sid in IDS:
            if sid not in rows:
                self.miss[sid]+=1
                if require_all or self.miss[sid]>=3:raise RuntimeError(f'ID {sid} 连续未应答 {self.miss[sid]} 次')
                continue
            self.miss[sid]=0;r=rows[sid]
            if r['status']:raise RuntimeError(f'ID {sid} 状态异常 0x{r["status"]:02X}')
            # Preserve the handoff's 6.6 V / 55 C guard boundaries.
            if r['volts']<6.6 or r['volts']>8.4 or r['temp']>55 or abs(r['current_ma'])>=10000:
                raise RuntimeError(f'ID {sid} 电压/温度/电流保护：{r["volts"]}V {r["temp"]}℃ {r["current_ma"]}mA')
            expected=1 if powered and sid in LEGS else 0
            if r['torque']!=expected:raise RuntimeError(f'ID {sid} 上力状态异常：{r["torque"]}，预期 {expected}')
            b=self.before[sid]['values']
            if r['gains']!=b['ram_pdi'] or r['acc']!=b['acc41'] or r['profile_hex']!=bytes.fromhex(self.before[sid]['hex'])[44:48].hex():
                raise RuntimeError(f'ID {sid} 增益/运动参数在测试中变化，停止比较')
            if powered and sid in LEGS and goals:
                if abs(r['goal_raw']-goals[sid])>1:self.cmdmiss[sid]+=1
                else:self.cmdmiss[sid]=0
                if self.cmdmiss[sid]>=3:raise RuntimeError(f'ID {sid} 连续三次内部目标与发送值不符，检查通信')
                error=abs(r['raw']-goals[sid])/CPD
                if error>20:
                    self.lag.setdefault(sid,now)
                    if now-self.lag[sid]>1:raise RuntimeError(f'ID {sid} 持续跟随误差 {error:.1f}° 超过 1 秒')
                else:self.lag.pop(sid,None)


def preflight(bus,args,cal,folder):
    before=bus.snapshot();save(folder/'registers.before.json',before)
    for sid,row in before.items():
        v=row['values']
        if v['model']!=7946 or v['id_register']!=sid:raise RuntimeError(f'ID {sid} 型号或 ID 不符')
        if v['torque40']!=0:raise RuntimeError(f'ID {sid} 仍上力；请先支撑并卸力，不能直接接管')
        if sid in LEGS and v['mode']!=4:raise RuntimeError(f'ID {sid} 模式为 {v["mode"]}；本检查需要与行走相同的模式4，不自动改写')
    for i in range(5):
        r,l=before[10+i]['values'],before[20+i]['values']
        for key in ('ram_pdi','phase18','acc41','field44_raw','speed46_raw','limit16_raw','limit48_raw'):
            if r[key]!=l[key]:raise RuntimeError(f'{LABELS[i]} 左右 {key} 不同；先用 servo_audit.py 核对，未执行动作')
    # Envelope extrema are analytical, including the combined ankle amplitude.
    amp={sid:0. for sid in LEGS}
    for stage in stages(args):
        if stage['name']=='gait':
            for first in (10,20):
                for i,scale in ((2,1),(3,.6),(4,math.hypot(1,.6))):amp[first+i]=max(amp[first+i],args.amplitude*scale)
        else:
            i=PARTS.index(stage['name'])
            for first in (10,20):amp[first+i]=max(amp[first+i],args.amplitude*WEIGHTS[i])
    raw_goals({sid:HOME[sid]-amp[sid] for sid in LEGS},cal,before)
    raw_goals({sid:HOME[sid]+amp[sid] for sid in LEGS},cal,before)
    _,rows=bus.feedback();Watch(before).check(rows,require_all=True)
    current=angles(rows,cal);raw_goals(current,cal,before,recovery_start=current)
    outside={sid:round(q,2) for sid,q in current.items() if not LIMITS[sid][0]<=q<=LIMITS[sid][1]}
    if outside:print('起点在参考范围外：'+str(outside)+'；仅 HOME 过渡允许从实测起点单调收回，正式轨迹不外扩。',flush=True)
    return before,rows,amp


class Runner:
    def __init__(self,bus,args,cal,before,emit):
        self.bus=bus;self.args=args;self.cal=cal;self.before=before;self.emit=emit;self.watch=Watch(before)
        self.started=time.monotonic();self.last_q=None;self.last_raw=None;self.armed=False;self.late=0
    def run_segment(self,name,duration,fn,steady=None,recovery=None):
        start=time.monotonic();last=start;progress=0.;deadline=start;tick=0;next_print=start;last_rows={}
        while True:
            now=time.monotonic();dt=now-last;last=now
            if dt>.15:raise RuntimeError(f'调度停顿 {dt*1000:.0f}ms，已停止目标更新')
            progress=min(duration,progress+min(dt,.04))
            q=fn(progress);goals=raw_goals(q,self.cal,self.before,recovery_start=recovery)
            # Before the first goal write, cleanup must be armed: goals can enable HD1910 torque.
            first=not self.armed;self.armed=True;self.bus.goals(goals)
            if first:self.bus.write(40,{sid:b'\1' for sid in LEGS})
            sent=time.monotonic()
            self.last_q=q;self.last_raw=goals
            self.emit('command',t=sent,stage=name,phase_t=progress,q=q,raw=goals)
            if tick%2==0 or progress>=duration:
                stamp,rows=self.bus.feedback();last_rows=rows
                self.emit('sample',t=stamp,stage=name,phase_t=progress,
                          steady=bool(steady and steady[0]<=progress<=steady[1]),rows=rows,
                          q=angles(rows,self.cal),target=q,late_ticks=self.late)
                self.watch.check(rows,goals,powered=True)
                if stamp>=next_print:
                    errors={sid:abs(rows[sid]['raw']-goals[sid])/CPD for sid in LEGS if sid in rows}
                    worst=max(errors,key=errors.get) if errors else None
                    volts=min((r['volts'] for r in rows.values()),default=0)
                    amps=max((abs(r['current_ma']) for r in rows.values()),default=0)
                    print(f'{name:10} {progress:5.1f}/{duration:.1f}s | {len(rows)}/15 | 最大偏差 ID{worst} {errors.get(worst,0):.1f}° | {volts:.1f}V | {amps:.0f}mA',flush=True)
                    next_print=stamp+1
            if progress>=duration:return last_rows
            tick+=1;deadline+=1/HZ
            lag=time.monotonic()-deadline
            if lag>1/HZ:
                skip=int(lag*HZ);self.late+=skip;deadline+=skip/HZ
            time.sleep(max(0.,deadline-time.monotonic()))
    def run(self):
        _,rows=self.bus.feedback();self.watch.check(rows,require_all=True)
        current=angles(rows,self.cal);raw_goals(current,self.cal,self.before,recovery_start=current)
        duration=max(2.,1.5*max(abs(current[s]-HOME[s]) for s in LEGS)/20.)
        print(f'缓慢过渡到校准 HOME，预计 {duration:.1f} 秒；头部保持卸力。',flush=True)
        self.run_segment('prepare',duration,lambda t:{s:current[s]+smooth(t/duration)*(HOME[s]-current[s]) for s in LEGS},recovery=current)
        rows=self.run_segment('settle',2.,lambda t:dict(HOME))
        missing=set(LEGS)-set(rows)
        if missing:raise RuntimeError('HOME 检查缺少 ID '+str(sorted(missing)))
        errors={s:abs(rows[s]['raw']-self.last_raw[s])/CPD for s in LEGS}
        if max(errors.values())>8:
            sid=max(errors,key=errors.get);raise RuntimeError(f'HOME 停留后 ID {sid} 偏差 {errors[sid]:.1f}°，未进入往返测试；检查支撑或增益')
        for stage in stages(self.args):
            name=stage['name'];print('\n开始 '+('左右交替联合动作' if name=='gait' else LABELS[PARTS.index(name)]+' 配对测试'),flush=True)
            self.run_segment(name,stage['duration'],lambda t:target(stage,t,self.args),(FADE,stage['duration']-FADE))
            self.run_segment('rest',.5,lambda t:dict(HOME))
        self.run_segment('finish',.5,lambda t:dict(HOME))


def parse():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true',help='实际动作；先确认躯干支撑、双腿自由摆动')
    p.add_argument('--check',action='store_true',help='串口空闲时只读预检，不运动')
    p.add_argument('--supported',action='store_true',help='明确声明已支撑躯干/头部、双腿悬空；非交互执行才使用')
    p.add_argument('--port',default='/dev/ttyS0');p.add_argument('--socket',default='/tmp/robotd.sock')
    p.add_argument('--calibration',type=Path,default=BASE/'calibration.toml')
    p.add_argument('--test',choices=('all','pairs','gait')+PARTS,default='all')
    p.add_argument('--amplitude',type=float,default=12.,help='前后/膝/踝的单侧基础幅度，2..25度；转向/侧摆为40%%')
    p.add_argument('--speed',type=float,default=3.,help='速度倍数，0.25..6；默认3倍；3倍周期0.667秒，6倍0.333秒')
    p.add_argument('--cycles',type=int,default=2,help='每组稳态周期数，2..10；联合动作为两倍；高速时至少采集1.2秒')
    p.add_argument('--output',type=Path,help='结果新目录，不覆盖旧记录')
    a=p.parse_args()
    if a.check and a.execute:p.error('--check 和 --execute 不能同时使用')
    if not math.isfinite(a.amplitude) or not 2<=a.amplitude<=25 or not math.isfinite(a.speed) or not .25<=a.speed<=6 or not 2<=a.cycles<=10:
        p.error('幅度2..25度，速度倍数0.25..6，周期数2..10')
    return a


def main():
    a=parse();print(f'腿部对称诊断：{a.test}；基础幅度 ±{a.amplitude:g}°；速度 {a.speed:g} 倍；周期 {2/a.speed:.3f} 秒。')
    print('50Hz目标、25Hz反馈；先将全部腿部关节缓慢归 HOME，再执行所选测试。')
    for stage in stages(a):
        name=stage['name']
        if name=='gait':label='左右交替联合动作（ID 12/13/14、22/23/24）'
        else:
            i=PARTS.index(name);label=f'{LABELS[i]}（右 ID {10+i} / 左 ID {20+i}）'
        print(f'  {label}：稳态 {stage["cycles"]} 周期，{stage["duration"]-2*FADE:.2f}秒；另有渐入/渐出各1秒。')
    if not a.execute and not a.check:
        print('预览完成，没有连接设备。实际运行加 --execute；只读核查加 --check。');return 0
    cal,sha=calibration(a.calibration)
    if not set(LEGS)<=set(cal):raise RuntimeError('校准缺少腿部 ID')
    folder=(a.output or BASE/'exp'/('leg-symmetry-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])).resolve()
    folder.mkdir(parents=True,exist_ok=False);(folder/'calibration.toml.snapshot').write_bytes(a.calibration.read_bytes())
    config_sha=hashlib.sha256((BASE/'robotd-walk-p3.toml').read_bytes()).hexdigest() if (BASE/'robotd-walk-p3.toml').exists() else None
    plan={'time':datetime.now().astimezone().isoformat(),'calibration_sha256':sha,'test':a.test,'amplitude':a.amplitude,'speed':a.speed,
          'stages':stages(a),'home_deg':HOME,'ids':LEGS,'joint_names':NAMES,'execute':a.execute,
          'description':'open-loop symmetric diagnostic, NOT a simulated or balanced walking policy'}
    save(folder/'plan.json',plan)
    error=None;cleanup_error=None;bus=None;runner=None;paused=None;before=None;handlers={}
    def interrupted(signum,frame):raise KeyboardInterrupt
    with (folder/'samples.jsonl').open('x',buffering=1) as log:
        def emit(event,**values):log.write(json.dumps({'event':event,**values},ensure_ascii=False)+'\n')
        try:
            with (BASE/'.servo-audit.lock').open('a') as lock:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                try:
                    if a.execute:
                        print('请可靠支撑白色躯干和头部，让两脚离地且双腿可自由摆动。结束/异常将全部卸力。',flush=True)
                        if not a.supported:
                            if not sys.stdin.isatty():raise RuntimeError('需在终端确认支撑；已明确确认的自动运行才可用 --supported')
                            if input('准备好按回车；输入 q 取消：').strip():raise RuntimeError('已取消')
                        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):handlers[sig]=signal.signal(sig,interrupted)
                        a.pause_robotd=True;a.supported=True;paused=PausedDaemon(a,folder);paused.pause()
                    if pids():raise RuntimeError('robotd 正占用串口；只读预检不会停止服务')
                    bus=GoalBus(a.port);before,rows,amps=preflight(bus,a,cal,folder)
                    save(folder/'registers.before.json',before)
                    plan['joint_amplitude_bounds_deg']=amps;plan['starting_angles_deg']=angles(rows,cal);save(folder/'plan.json',plan)
                    print('15/15 只读预检通过；双腿配对参数相同，完整目标范围有效。')
                    print('ID 部位       HOME°   最大单侧幅度°   当前P/D/I')
                    for i,part in enumerate(LABELS):
                        for side,first in (('右',10),('左',20)):
                            sid=first+i;print(f'{sid} {side+part:6} {HOME[sid]:+7.2f} {amps[sid]:8.2f}   {before[sid]["values"]["ram_pdi"]}')
                    if a.execute:
                        for left in (3,2,1):print(f'{left} 秒后开始；Ctrl+C 取消',flush=True);time.sleep(1)
                        if calibration(a.calibration)[1]!=sha:raise RuntimeError('校准已变化，取消动作')
                        runner=Runner(bus,a,cal,before,emit);runner.run()
                finally:
                    if runner and runner.armed:
                        for sig in handlers:signal.signal(sig,signal.SIG_IGN)
                        try:
                            bus.release();print('已回读确认 15/15 全部卸力。',flush=True);emit('released',t=time.monotonic())
                            after=bus.snapshot();save(folder/'registers.after.json',after)
                            for sid in IDS:
                                old=bytes.fromhex(before[sid]['hex']);new=bytes.fromhex(after[sid]['hex'])
                                changed=[i for i in list(range(40))+[41]+list(range(44,56)) if old[i]!=new[i]]
                                if changed:raise RuntimeError(f'ID {sid} 非目标参数发生变化：{changed}')
                        except Exception as exc:cleanup_error=str(exc);print('清理异常：'+cleanup_error,file=sys.stderr)
                    if bus:bus.close();bus=None
                    if paused:
                        if cleanup_error:print('未恢复服务：卸力/参数核对未完成，请检查后再启动。',file=sys.stderr)
                        else:paused.restore()
        except KeyboardInterrupt:error='用户停止'
        except Exception as exc:error=str(exc)
        finally:
            for sig,handler in handlers.items():signal.signal(sig,handler)
    result={'complete':a.execute and not error and not cleanup_error,'preflight_only':a.check,'error':error,'cleanup_error':cleanup_error,
            'calibration_unchanged':hashlib.sha256(a.calibration.read_bytes()).hexdigest()==sha,'robotd_config_unchanged':not config_sha or hashlib.sha256((BASE/'robotd-walk-p3.toml').read_bytes()).hexdigest()==config_sha}
    save(folder/'result.json',result)
    if error:print('停止：'+error,file=sys.stderr)
    from leg_symmetry_report import make_report
    report=make_report(folder);print(report);print('结果目录：'+str(folder),flush=True)
    return 2 if error or cleanup_error else 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,RuntimeError,ValueError) as exc:print('错误：'+str(exc),file=sys.stderr);raise SystemExit(2)
