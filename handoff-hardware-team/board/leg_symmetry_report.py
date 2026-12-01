#!/usr/bin/env python3
"""Reports for real leg_symmetry.py recordings; no device access or motion."""
import bisect
import csv
import html
import json
import math
from pathlib import Path
import statistics
import sys

PAIRS=(('hip_yaw','髋转向',10,20),('hip_roll','髋侧摆',11,21),('hip_pitch','髋前后',12,22),('knee','膝关节',13,23),('ankle','踝关节',14,24))


def percentile(values,p):
    v=sorted(values)
    if not v:return None
    at=(len(v)-1)*p;i=int(at);a=at-i
    return v[i]*(1-a)+v[min(i+1,len(v)-1)]*a


def interp(t,ts,ys):
    i=bisect.bisect_right(ts,t)
    if i==0 or i>=len(ts):return None
    u=(t-ts[i-1])/(ts[i]-ts[i-1])
    return ys[i-1]*(1-u)+ys[i]*u


def estimated_lag(samples,commands,sid,period):
    ts=[x['t'] for x in commands];ys=[x['q'][sid] for x in commands]
    choices=[];limit=min(.4,period*.4)
    for n in range(int(limit/.02)+1):
        lag=n*.02;pairs=[]
        for row in samples:
            if sid not in row['q']:continue
            expected=interp(row['t']-lag,ts,ys)
            if expected is not None:pairs.append((expected,row['q'][sid]))
        if len(pairs)<20:continue
        x,y=zip(*pairs);mx=statistics.mean(x);my=statistics.mean(y)
        vx=sum((v-mx)**2 for v in x);vy=sum((v-my)**2 for v in y)
        if vx<1 or vy<1:continue
        corr=sum((a-mx)*(b-my) for a,b in pairs)/math.sqrt(vx*vy)
        choices.append((corr,lag))
    if not choices:return {'lag_ms':None,'lag_corr':None,'lag_at_boundary':False}
    corr,lag=max(choices)
    # A clipped maximum is not a measured delay; do not use it to rank a side.
    boundary=lag>=int(limit/.02)*.02-1e-8
    return {'lag_ms':round(lag*1000) if corr>=.7 and not boundary else None,
            'lag_corr':corr,'lag_at_boundary':boundary}


def measure(samples,commands,sid,period):
    good=[x for x in samples if sid in x['q'] and sid in x['rows']]
    if len(good)<20:return {'samples':len(good),'valid':False}
    q=[x['q'][sid] for x in good];u=[x['target'][sid] for x in good]
    err=[a-b for a,b in zip(q,u)];actual=percentile(q,.95)-percentile(q,.05);target=percentile(u,.95)-percentile(u,.05)
    dt=[b['t']-a['t'] for a,b in zip(good,good[1:])]
    current=[abs(x['rows'][sid]['current_ma']) for x in good]
    coverage=len(good)/max(1,len(samples))
    result={'samples':len(good),'valid':target>1 and coverage>=.9,'coverage':coverage,
            'target_span_deg':target,'actual_span_deg':actual,'span_ratio':actual/target if target>1e-6 else None,
            'mae_deg':statistics.mean(map(abs,err)),'rmse_deg':math.sqrt(statistics.mean(x*x for x in err)),
            'bias_deg':statistics.mean(err),'p95_error_deg':percentile(list(map(abs,err)),.95),
            'current_mean_ma':statistics.mean(current),'current_p95_ma':percentile(current,.95),
            'volts_min':min(x['rows'][sid]['volts'] for x in good),'temp_max_c':max(x['rows'][sid]['temp'] for x in good),
            'feedback_hz':(len(good)-1)/(good[-1]['t']-good[0]['t']) if len(good)>1 else 0,
            'max_sample_gap_ms':max(dt,default=0)*1000}
    result.update(estimated_lag(good,commands,sid,period))
    return result


def comparison(right,left,rid,lid):
    if not right['valid'] or not left['valid']:return {'status':'数据不足','suspects':[],'reasons':['完整稳态运动/反馈不足，不能比较']}
    reasons=[];suspects=set()
    rspan,lspan=right['actual_span_deg'],left['actual_span_deg']
    if max(rspan,lspan)>2 and min(rspan,lspan)<.75*max(rspan,lspan) and abs(rspan-lspan)>2:
        sid=rid if rspan<lspan else lid;suspects.add(sid);reasons.append(f'ID {sid} 实际行程更小：右 {rspan:.1f}° / 左 {lspan:.1f}°')
    re,le=right['mae_deg'],left['mae_deg']
    if abs(re-le)>3:
        sid=rid if re>le else lid;suspects.add(sid);reasons.append(f'ID {sid} 平均跟随误差更大：右 {re:.1f}° / 左 {le:.1f}°')
    rl,ll=right['lag_ms'],left['lag_ms']
    if rl is not None and ll is not None and abs(rl-ll)>=80:
        sid=rid if rl>ll else lid;suspects.add(sid);reasons.append(f'ID {sid} 估计延迟更大：右 {rl}ms / 左 {ll}ms')
    rc,lc=right['current_mean_ma'],left['current_mean_ma']
    if max(rc,lc)>2*max(10,min(rc,lc)) and abs(rc-lc)>150:
        sid=rid if rc>lc else lid;suspects.add(sid);reasons.append(f'ID {sid} 平均电流较大：右 {rc:.0f}mA / 左 {lc:.0f}mA（需排除支撑/重力差异）')
    if right['span_ratio']<.7 and left['span_ratio']<.7:
        reasons.append('两侧实际行程都小于目标的70%；也可能是共同增益/速度/负载问题，不能只归因于单侧')
    if not reasons:reasons.append('本次未见超过筛查阈值的左右差异；不等于落地负载或实物零位合格')
    return {'status':'优先核查' if suspects else '两侧共同跟随不足' if right['span_ratio']<.7 and left['span_ratio']<.7 else '未见明显差异',
            'suspects':sorted(suspects),'reasons':reasons}


def svg(samples,sid,home):
    rows=[x for x in samples if sid in x['q']]
    if not rows:return ''
    t0=rows[0]['t'];duration=max(.001,rows[-1]['t']-t0)
    values=[v for x in rows for v in (x['q'][sid]-home,x['target'][sid]-home)]
    lo=min(values)-2;hi=max(values)+2;span=max(1,hi-lo)
    # Downsample only display; metrics use every real sample.
    stride=max(1,len(rows)//450);shown=rows[::stride]
    def points(key):return ' '.join(f'{45+650*(x["t"]-t0)/duration:.1f},{180-150*((x[key][sid]-home)-lo)/span:.1f}' for x in shown)
    return f'''<svg viewBox="0 0 720 215" role="img" aria-label="ID {sid} 目标和实际角度随时间变化">
<path d="M45 25V180H700" fill="none" stroke="#cbd5e1"/>
<text x="3" y="35">{hi:.1f}°</text><text x="3" y="180">{lo:.1f}°</text>
<polyline points="{points('target')}" fill="none" stroke="#94a3b8" stroke-width="2"/>
<polyline points="{points('q')}" fill="none" stroke="#0284c7" stroke-width="2"/>
<text x="45" y="205">0s</text><text x="650" y="205">{duration:.1f}s</text>
<text x="300" y="20">灰：目标　蓝：实际（相对 HOME）</text></svg>'''


def make_report(folder):
    folder=Path(folder);plan=json.loads((folder/'plan.json').read_text());result=json.loads((folder/'result.json').read_text())
    events=[json.loads(x) for x in (folder/'samples.jsonl').read_text().splitlines() if x.strip()]
    commands=[x for x in events if x['event']=='command'];samples=[x for x in events if x['event']=='sample']
    lines=['腿部对称动作检查报告',plan['time'],'']
    if result['preflight_only']:lines+=['本次仅只读预检，没有执行动作、没有生成机械诊断结论。']
    elif not result['complete']:lines+=['本次未完整完成；下面仅显示已采到的数据，不能将未测关节判为正常。']
    if result.get('error'):lines+=['停止原因：'+result['error']]
    if result.get('cleanup_error'):lines+=['清理异常：'+result['cleanup_error']]
    lines+=['幅度为单侧；行程为95%-5%分位差。误差单位°，电流mA。',
            '单关节阶段左右镜像同相；联合阶段左右相差半周期，比较各自跟随质量。','']
    sections=[];summaries=[];csvrows=[]
    for stage in (plan['stages'] if not result['preflight_only'] else []):
        name=stage['name'];full=[x for x in samples if x['stage']==name];ss=[x for x in full if x['steady']]
        cc=[x for x in commands if x['stage']==name]
        active=PAIRS[2:] if name=='gait' else [x for x in PAIRS if x[0]==name]
        title='交替联合动作' if name=='gait' else next(x[1] for x in PAIRS if x[0]==name)
        lines+=['【'+title+'】'];cards=[]
        # 25 Hz expected, require >=80% of the specified steady interval sampled.
        complete_window=bool(ss) and ss[-1]['phase_t']-ss[0]['phase_t']>=.8*(stage['duration']-2*stage['fade'])
        for _,label,rid,lid in active:
            metrics={}
            for sid in (rid,lid):
                key=str(sid);m=measure(ss,cc,key,stage['period'])
                m['valid']=m['valid'] and complete_window;metrics[sid]=m
                if m.get('target_span_deg') is not None:
                    lag='?' if m['lag_ms'] is None else str(m['lag_ms'])
                    lines.append(f'ID {sid} {"右" if sid<20 else "左"}{label}：行程目标/实际 {m["target_span_deg"]:.1f}/{m["actual_span_deg"]:.1f}°，平均误差 {m["mae_deg"]:.1f}°，延迟约 {lag}ms，平均电流 {m["current_mean_ma"]:.0f}mA')
                    csvrows.append({'stage':name,'id':sid,**m})
                    cards.append(f'<h3>ID {sid} {label}</h3>'+svg(full,key,plan['home_deg'][key]))
                else:lines.append(f'ID {sid} 数据不足/未测试')
            comp=comparison(metrics[rid],metrics[lid],rid,lid)
            lines.append(comp['status']+'：'+'；'.join(comp['reasons']))
            summaries.append({'stage':name,'right':rid,'left':lid,'metrics':metrics,**comp})
        lines+=[''];sections.append('<section><h2>'+title+'</h2>'+''.join(cards)+'</section>')
    lines+=['结果是关节总成的异常筛查，不能单凭此认定舵机损坏。支撑不对称、线缆牵扯、装配卡阻和校准偏差都需结合实物判断。',
            '编码器能跟随目标，也不能证明 sign/机械零位正确；摆动方向和关节安装仍需看实物。',
            'P/D/I 沿用测试开始时的实测值，见 registers.before.json；跟随误差需结合该次增益判断。',
            '这是有支撑的预设轨迹，没有运行 ONNX，也没有模拟地面接触或模型的理想步态。',
            '延迟由轨迹相关估计（20ms网格）；相关不足或达到搜索边界时显示 ?，不能当精确伺服延迟。']
    if samples:
        gaps=[b['t']-a['t'] for a,b in zip(samples,samples[1:])]
        dt=samples[-1]['t']-samples[0]['t']
        command_hz=(len(commands)-1)/(commands[-1]['t']-commands[0]['t']) if len(commands)>1 else 0
        lines+=['',f'实测目标更新 {command_hz:.1f}Hz；实测反馈频率 {(len(samples)-1)/dt:.1f}Hz；最大反馈间隔 {max(gaps,default=0)*1000:.1f}ms；目标更新延迟拍 {max(x["late_ticks"] for x in samples)}。']
    report='\n'.join(lines)+'\n';(folder/'report.txt').write_text(report,encoding='utf-8')
    (folder/'summary.json').write_text(json.dumps({'result':result,'comparisons':summaries},ensure_ascii=False,indent=2)+'\n')
    if csvrows:
        with (folder/'summary.csv').open('w',newline='',encoding='utf-8-sig') as out:
            writer=csv.DictWriter(out,fieldnames=list(csvrows[0]));writer.writeheader();writer.writerows(csvrows)
    doc='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>腿部对称诊断</title>
<style>body{max-width:1100px;margin:24px auto;padding:0 20px;font:16px/1.65 system-ui,sans-serif;color:#172033;background:#f8fafc}pre{white-space:pre-wrap;background:#fff;padding:20px;border:1px solid #dde3eb;border-radius:10px}section{background:white;padding:20px;margin:20px 0;border-radius:10px}svg{display:block;width:100%;max-width:720px}svg text{font-size:12px;fill:#475569}</style><h1>腿部对称动作检查</h1>'''
    doc+='<pre>'+html.escape(report)+'</pre>'+''.join(sections)+'</html>'
    (folder/'report.html').write_text(doc,encoding='utf-8')
    return report


if __name__=='__main__':
    print(make_report(Path(sys.argv[1])))
