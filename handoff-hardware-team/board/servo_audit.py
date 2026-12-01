#!/usr/bin/env python3
"""HD1910M register audit. Bus traffic is READ (0x02) only.

Default: UART must be free. --pause-robotd: after physical support confirmation,
relax/stop the idle daemon, audit, then restart its original configuration, WITHOUT init.
No EEPROM, calibration, PID, speed or goal writes are performed by the bus reader.
Restarting robotd does apply that daemon's configured RAM gains as usual.
"""
import argparse
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import select
import signal
import socket
import stat
import struct
import subprocess
import sys
import termios
import time
import uuid

import scan_bus

BASE = Path(__file__).resolve().parent
IDS = scan_bus.SERVOS
PARTS = ['髋转向', '髋侧摆', '髋前后', '膝关节', '踝关节']
NAMES = {**{10+i:'右'+s for i,s in enumerate(PARTS)},
         **{20+i:'左'+s for i,s in enumerate(PARTS)},
         30:'颈俯仰',31:'头俯仰',32:'头转向',33:'头侧倾',34:'嘴部'}
# Compare unknown bytes too, but never guess their units or prescribe changes.
# ID (5), each servo's internal position correction (31..32), and goal position
# (42..43) are individual values, not left/right symmetry requirements.
COMPARE_ADDRS = tuple(i for i in range(40) if i not in (5,31,32)) + (40,41) + tuple(range(44,56))
STABLE_ADDRS = tuple(range(42)) + tuple(range(44,56))
FIELDS = {
    'firmware':'固件', 'mode':'模式', 'phase18':'相位@18',
    'eeprom_pdi':'EEPROM P/D/I', 'ram_pdi':'当前 P/D/I', 'acc41':'ACC',
    'field44_raw':'模式相关字段@44原值', 'speed46_raw':'速度@46原值',
    'limit16_raw':'限幅字段@16原值', 'limit48_raw':'限幅字段@48原值',
    'angle_limits':'角度限位raw', 'torque40':'上力状态',
}


def dump(path, value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n', encoding='utf-8')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def pids():
    p = subprocess.run(['pgrep','-x','robotd'],capture_output=True,text=True)
    if p.returncode not in (0,1):
        raise RuntimeError('无法核实 robotd 进程')
    return [int(x) for x in p.stdout.split()]


class Rpc:
    def __init__(self, path):
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.settimeout(2)
        try:
            self.sock.connect(path)
        except BaseException:
            self.sock.close()
            raise
        self.buf=b''; self.seq=0; self.state=None; self.state_at=0

    def message(self, deadline):
        while b'\n' not in self.buf:
            left=deadline-time.monotonic()
            if left<=0 or not select.select([self.sock],[],[],left)[0]:
                raise RuntimeError('robotd 状态应答超时')
            data=self.sock.recv(65536)
            if not data:raise RuntimeError('robotd 连接关闭')
            self.buf+=data
            if len(self.buf)>4*1024*1024:raise RuntimeError('robotd 消息过大')
        line,self.buf=self.buf.split(b'\n',1)
        msg=json.loads(line)
        if msg.get('method')=='robot.state':
            self.state=msg['params']; self.state_at=time.monotonic()
        return msg

    def call(self, method, params=None):
        self.seq+=1
        self.sock.sendall((json.dumps({'jsonrpc':'2.0','id':self.seq,'method':method,'params':params or {}})+'\n').encode())
        deadline=time.monotonic()+2
        while True:
            msg=self.message(deadline)
            if msg.get('id')==self.seq:
                if 'error' in msg:raise RuntimeError(str(msg['error']))
                result=msg['result']
                if isinstance(result,dict) and result.get('accepted') is False:
                    raise RuntimeError(str(result))
                return result

    def held(self):
        # Require a newly received frame, rather than a stale cached pose.
        self.state=None
        deadline=time.monotonic()+2
        while self.state is None:self.message(deadline)
        if self.state.get('policy')!='held':
            raise RuntimeError('机器人正在执行动作；请先结束动作，再检查参数')


class PausedDaemon:
    def __init__(self, args, folder):
        self.args=args; self.folder=folder; self.stopped=False
        self.cfg=None; self.cfg_hash=None

    def pause(self):
        existing=pids()
        if not existing:return
        if not self.args.pause_robotd:
            raise RuntimeError('robotd 正在占用串口。扶稳后用 --pause-robotd 运行，或先卸力并停止服务')
        c=Rpc(self.args.socket)
        try:
            pid,uid,_=struct.unpack('3i',c.sock.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
            proc=Path('/proc')/str(pid)
            if existing!=[pid] or uid!=os.getuid() or (proc/'exe').resolve()!=(BASE/'robotd').resolve():
                raise RuntimeError('当前服务不是本目录的唯一 robotd；拒绝自动暂停')
            if any(x.rsplit('/',1)[-1].strip().endswith('.service') for x in (proc/'cgroup').read_text().splitlines()):
                raise RuntimeError('robotd 由系统服务管理，请先卸力并停止对应服务，避免自动重启争用串口')
            argv=(proc/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
            # Preserve exactly the launch form used by run.sh; reject extra overrides.
            if len(argv)!=5 or argv[1]!='--socket' or argv[2]!=self.args.socket or argv[3]!='--params':
                raise RuntimeError('robotd 启动参数不是 run.sh 标准形式，无法保证原样恢复')
            config=Path(argv[4]).resolve()
            if config.parent!=BASE or not re.fullmatch(r'robotd-[A-Za-z0-9_-]+\.toml',config.name):
                raise RuntimeError('当前配置不在本目录，无法保证原样恢复')
            if self.args.socket!='/tmp/robotd.sock':raise RuntimeError('自动恢复仅支持 /tmp/robotd.sock')
            port=re.search(r'^\s*port\s*=\s*"([^"\n]+)"',config.read_text(),re.M)
            if not port or os.path.realpath(port[1])!=os.path.realpath(self.args.port):
                raise RuntimeError('检查串口与当前服务配置不一致')
            for name in ('run.sh','robot_ready.py'):
                if not (BASE/name).is_file():raise RuntimeError('恢复服务缺少 '+name)
            c.call('robot.subscribe',{'hz':20}); c.held()
            self.cfg=config; self.cfg_hash=digest(config)
            (self.folder/'previous-robotd.toml').write_bytes(config.read_bytes())
            dump(self.folder/'daemon-before.json',{'pid':pid,'argv':argv,'config_sha256':self.cfg_hash,
                                                  'health':c.call('robot.health'),'policies':c.call('robot.policies')})
            with (proc/'fd/1').open('rb',buffering=0) as log:
                if not stat.S_ISREG(os.fstat(log.fileno()).st_mode):
                    raise RuntimeError('robotd 日志不是普通文件，无法确认卸力')
                print('将卸力并暂时停止 robotd。请支撑躯干或让机器人稳妥躺好。',flush=True)
                if not self.args.supported:
                    if not sys.stdin.isatty():raise RuntimeError('请在终端运行并确认已支撑；非交互执行需明确传 --supported')
                    if input('准备好后按回车继续，输入 q 取消：').strip():raise RuntimeError('已取消')
                with_pid=os.pidfd_open(pid)
                try:
                    for left in (3,2,1):
                        print(f'{left} 秒后卸力；Ctrl+C 取消',flush=True)
                        until=time.monotonic()+1
                        while time.monotonic()<until:c.held()
                    log.seek(0,2)
                    c.call('robot.stop'); c.call('robot.relax')
                    tail=b''; deadline=time.monotonic()+3
                    while b'robot.relax: torque off' not in tail:
                        tail=(tail+log.read())[-65536:]
                        if time.monotonic()>deadline:raise RuntimeError('未收到 robotd 卸力成功日志，未停止服务')
                        time.sleep(.02)
                    signal.pidfd_send_signal(with_pid,signal.SIGTERM)
                    if not select.select([with_pid],[],[],5)[0]:raise RuntimeError('robotd 没有退出，拒绝占用串口')
                    self.stopped=True
                finally:
                    if select.select([with_pid],[],[],0)[0]:self.stopped=True
                    os.close(with_pid)
            print('原服务已报告卸力并退出。开始只读检查。',flush=True)
        finally:c.sock.close()

    def restore(self):
        if not self.stopped:return
        if digest(self.cfg)!=self.cfg_hash:raise RuntimeError('原配置在检查期间发生变化；未自动启动服务')
        if pids():raise RuntimeError('已有 robotd 运行；未重复启动服务')
        cfg=self.cfg.name[len('robotd-'):-len('.toml')]
        print(f'恢复原服务配置 {self.cfg.name}，不执行 init、不启动模型。',flush=True)
        with (self.folder/'restart.log').open('w') as log:
            p=subprocess.run(['sh',str(BASE/'run.sh'),cfg],cwd=BASE,stdout=log,stderr=subprocess.STDOUT)
        if p.returncode:raise RuntimeError('恢复服务失败，详情见 '+str(self.folder/'restart.log'))
        print('原服务已恢复，舵机保持卸力；后续需手动 init。',flush=True)


def decode(raw):
    d=bytes.fromhex(raw)
    if len(d)!=71:raise ValueError('expected registers 0..70')
    u=lambda at:int.from_bytes(d[at:at+2],'little')
    signed=lambda v:-(v&32767) if v&32768 else v
    return dict(firmware=list(d[:3]),model=u(3),id_register=d[5],mode=d[33],phase18=d[18],
                eeprom_pdi=list(d[21:24]),ram_pdi=list(d[50:53]),acc41=d[41],
                field44_raw=u(44),speed46_raw=u(46),limit16_raw=u(16),limit48_raw=u(48),
                angle_limits=[u(9),u(11)],internal_correction31_raw=u(31),torque40=d[40],
                goal42_raw=u(42),position_raw=signed(u(56)),volts=d[62]/10,temp_c=d[63],
                status65=d[65],current69_raw=u(69),current_ma=signed(u(69))*6.5)


def read_block(fd,sid,addr,n,timeout):
    attempts=[]
    for _ in range(3):
        # This is the ONLY bus request creation site: always READ, never WRITE.
        request=scan_bus.packet(sid,0x02,bytes((addr,n)))
        reply=scan_bus.exchange(fd,request,{sid:n},timeout).get(sid)
        if reply is None:attempts.append({'timeout':True})
        else:
            error,data=reply
            attempts.append({'error':error,'hex':data.hex()})
            if error==0:return data,attempts
        time.sleep(.003)
    return None,attempts


def audit(args,result,folder):
    if pids():raise RuntimeError('仍有 robotd 运行；未打开串口')
    fd=scan_bus.open_port(args.port)
    try:
        for k in range(args.rounds):
            rows=[]
            for sid in IDS:
                a,aa=read_block(fd,sid,0,40,args.timeout_ms/1000)
                b,bb=read_block(fd,sid,40,31,args.timeout_ms/1000)
                row={'id':sid,'config_attempts':aa,'ram_attempts':bb}
                if a is not None and b is not None:
                    row['registers_0_70_hex']=(a+b).hex();row['values']=decode(row['registers_0_70_hex'])
                rows.append(row)
            result['rounds'].append(rows); dump(folder/'registers.json',result)
            print(f'第 {k+1}/{args.rounds} 遍：完整读取 {sum("values" in x for x in rows)}/15',flush=True)
            time.sleep(.1)
    finally:
        try:fcntl.ioctl(fd,termios.TIOCNXCL)
        finally:os.close(fd)


def summarize(result):
    lines=['HD1910M 舵机参数核对（只读快照，不判定机械性能）','时间：'+result['time'],'']
    readings={sid:[] for sid in IDS}; problems=[]; unstable={}
    for rows in result['rounds']:
        for row in rows:
            if 'values' in row:readings[row['id']].append(row)
            for kind in ('config_attempts','ram_attempts'):
                if any(x.get('timeout') or x.get('error',0) for x in row[kind]):
                    problems.append(f'ID {row["id"]} {kind} 出现超时/非零错误码（详见 JSON）')
    lines+=['ID 部位       模式 当前P/D/I EEPROM P/D/I ACC @44 @46 @16/@48   电压 温度 电流(mA)']
    for sid,rows in readings.items():
        if not rows:
            lines.append(f'{sid} {NAMES[sid]}：没有完整读数');continue
        v=rows[-1]['values'];ram='/'.join(map(str,v['ram_pdi']));rom='/'.join(map(str,v['eeprom_pdi']))
        lines.append(f'{sid} {NAMES[sid]:<5} {v["mode"]:>3} {ram:>9} {rom:>12} {v["acc41"]:>3} '
                     f'{v["field44_raw"]:>3} {v["speed46_raw"]:>3} {v["limit16_raw"]}/{v["limit48_raw"]} '
                     f'{v["volts"]:4.1f}V {v["temp_c"]:2}℃ {v["current_ma"]:7.1f}')
        raw=[bytes.fromhex(r['registers_0_70_hex']) for r in rows]
        unstable[sid]=[at for at in STABLE_ADDRS if len({r[at] for r in raw})>1]
        if unstable[sid]:problems.append(f'ID {sid} 多遍配置不一致，字节地址 {unstable[sid]}')
        if any(r['values']['model']!=7946 or r['values']['id_register']!=sid for r in rows):
            problems.append(f'ID {sid} 型号或 ID 寄存器不符')
        if len(rows)!=result['requested_rounds']:problems.append(f'ID {sid} 完整读数不足 {result["requested_rounds"]} 遍')
        if v['status65']:problems.append(f'ID {sid} 反馈状态非零：0x{v["status65"]:02X}')
    pairs=[];lines+=['','双腿配对比较：']
    for r in range(10,15):
        l=r+10; rr=readings[r];ll=readings[l]
        if len(rr)!=result['requested_rounds'] or len(ll)!=result['requested_rounds'] or unstable.get(r) or unstable.get(l):
            pairs.append({'right':r,'left':l,'result':'inconclusive'});lines.append(f'{NAMES[r][1:]} {r}/{l}：数据不足或不稳定，不能下结论');continue
        rv=rr[-1]['values'];lv=ll[-1]['values'];a=bytes.fromhex(rr[-1]['registers_0_70_hex']);b=bytes.fromhex(ll[-1]['registers_0_70_hex'])
        addresses=[at for at in COMPARE_ADDRS if a[at]!=b[at]]
        diffs={k:{'right':rv[k],'left':lv[k]} for k in FIELDS if rv[k]!=lv[k]}
        pairs.append({'right':r,'left':l,'result':'different' if addresses else 'same','fields':diffs,
                      'byte_differences':{str(at):{'right':a[at],'left':b[at]} for at in addresses}})
        lines.append(f'{NAMES[r][1:]} {r}/{l}：'+('参数有差异' if addresses else '已检查参数一致'))
        for k,v in diffs.items():lines.append(f'  {FIELDS[k]}：右 {v["right"]} / 左 {v["left"]}')
        if addresses:lines.append('  差异字节地址：'+','.join(map(str,addresses)))
    missing=[sid for sid,rows in readings.items() if not rows]
    problems += [f'ID {sid} 未取得任何完整读数' for sid in missing]
    if problems:lines+=['','读取/状态提示：']+sorted(set(problems))
    lines+=['','说明：P/D/I 按 P、D、I 顺序；RAM 是当前值，EEPROM 是掉电保存值。',
            '@44、@46、@16、@48 显示寄存器原值；@44 在 HD1910 上不能直接按旧 STS 的运动时间解释。',
            '限幅寄存器原值不等于安培；本报告不对未经确认的字段做单位换算。电流沿用现有驱动的 6.5mA/计数。',
            '各舵机自身校正@31/32、目标位置及实时反馈不要求左右相等；零位/sign 需实物核对。',
            '卸力时的电流/位置不是走路负载数据。参数相同不能排除机械卡阻、零位偏差或策略本身偏航。',
            '参数有差异也不代表故障，不会据此自动改写。']
    return {'pairs':pairs,'problems':sorted(set(problems))},'\n'.join(lines)+'\n'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',default='/dev/ttyS0');p.add_argument('--socket',default='/tmp/robotd.sock')
    p.add_argument('--rounds',type=int,default=3);p.add_argument('--timeout-ms',type=float,default=50)
    p.add_argument('--pause-robotd',action='store_true',help='确认支撑后卸力/暂停原服务；读完恢复原配置，不 init')
    p.add_argument('--supported',action='store_true',help='声明机身已经可靠支撑（用于已明确确认的非交互执行）')
    p.add_argument('--output',type=Path,help='新建结果目录；不覆盖已有目录')
    args=p.parse_args()
    if not 2<=args.rounds<=20 or not 10<=args.timeout_ms<=500:p.error('rounds 需为 2..20；timeout-ms 需为 10..500')
    folder=args.output or BASE/'exp'/('servo-audit-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    folder=folder.resolve();folder.mkdir(parents=True,exist_ok=False)
    result={'time':datetime.now().astimezone().isoformat(),'port':os.path.realpath(args.port),
            'requested_rounds':args.rounds,'instruction':'READ (0x02) only',
            'reader_sha256':digest(Path(scan_bus.__file__)),'rounds':[]}
    for name in ('calibration.toml',):
        if (BASE/name).is_file():(folder/(name+'.snapshot')).write_bytes((BASE/name).read_bytes())
    error=None;paused=PausedDaemon(args,folder)
    try:
        with (BASE/'.servo-audit.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            try:
                paused.pause();audit(args,result,folder)
            finally:
                paused.restore()
    except (Exception,KeyboardInterrupt) as exc:
        error=str(exc) or '用户中断';print('停止：'+error,file=sys.stderr)
    finally:
        result['error']=error;dump(folder/'registers.json',result)
    summary,report=summarize(result)
    dump(folder/'summary.json',summary);(folder/'report.txt').write_text(report,encoding='utf-8')
    print(report);print('报告目录：'+str(folder),flush=True)
    return 2 if error or summary['problems'] or any(x['result']=='inconclusive' for x in summary['pairs']) else 0


if __name__=='__main__':
    raise SystemExit(main())
