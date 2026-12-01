import {LiveDuckView} from '/ref/live-view.js';
import {REFERENCE_IDS} from '/ref/calibration-reference.js';
import {officialStandingDegrees} from '/ref/joint-reference.js';
import {RelativeHeading} from '/ref/imu-heading.js';
const $=id=>document.getElementById(id),finite=Number.isFinite;
const client=(()=>{let value=sessionStorage.getItem('calibration-client');if(!value){const bytes=new Uint8Array(16);crypto.getRandomValues(bytes);value=Array.from(bytes,b=>b.toString(16).padStart(2,'0')).join('');sessionStorage.setItem('calibration-client',value);}return value;})();
const headers={'X-Calibration-Client':client};
const labels={10:'右髋转向',11:'右髋侧摆',12:'右髋前后',13:'右膝屈伸',14:'右踝俯仰',20:'左髋转向',21:'左髋侧摆',22:'左髋前后',23:'左膝屈伸',24:'左踝俯仰',30:'颈部俯仰',31:'头部俯仰',32:'头部转向',33:'头部侧倾',34:'嘴部开合'};
let state=null,selected=10,view=null,mode='measured',online=false,sending=false,localError='',networkError='',lastSettings='',lastMount='',lastConnected=false;
const heading=new RelativeHeading();
const format=(value,digits=1,suffix='')=>finite(value)?value.toFixed(digits)+suffix:'—';
const vector=values=>Array.isArray(values)?values.map(v=>format(v,3)).join(', '):'—';
for(const id of Object.keys(labels).map(Number))$('joint').add(new Option(`ID ${id} · ${labels[id]}`,id));
function select(id){selected=id;$('joint').value=String(id);view?.selectJoint(REFERENCE_IDS.indexOf(id));render();}
function shift(delta){const ids=Object.keys(labels).map(Number);select(ids[(ids.indexOf(selected)+delta+ids.length)%ids.length]);}
$('joint').onchange=()=>select(Number($('joint').value));$('previous').onclick=()=>shift(-1);$('next').onclick=()=>shift(1);
function setMode(value){mode=value;document.querySelectorAll('[data-mode]').forEach(b=>b.classList.toggle('active',b.dataset.mode===mode));view?.setReference(mode);render();}
document.querySelectorAll('[data-mode]').forEach(b=>b.onclick=()=>setMode(b.dataset.mode));
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>view?.view(b.dataset.view));
document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>{document.querySelectorAll('[data-tab]').forEach(x=>x.classList.toggle('active',x===b));$('servo-panel').hidden=b.dataset.tab!=='servo';$('imu-panel').hidden=b.dataset.tab!=='imu';if(b.dataset.tab==='imu')setMode('measured');});
$('supported').onchange=render;$('model-zero').onchange=render;$('level-confirmed').onchange=render;
$('first-pose').onchange=()=>{$('first-help').textContent=$('first-pose').value==='prone'?'垫稳白色躯干，胸口朝下、背面朝上，别让头、腿或线缆把它顶斜。':'垫稳白色躯干，背面朝下、胸口朝上，别让头、腿或线缆把它顶斜。';};
$('heading-zero').onclick=()=>{if(heading.zero()){if(view)view.headingReference=0;render();}};
async function action(name,data={}){
  if(sending&&!['release_all','disconnect'].includes(name))return;
  sending=true;localError='';render();
  const abort=new AbortController(),timer=setTimeout(()=>abort.abort(),4000);
  try{
    const response=await fetch('/api/action',{method:'POST',headers:{...headers,'Content-Type':'application/json'},body:JSON.stringify({action:name,id:selected,supported:$('supported').checked,model_zero:$('model-zero').checked,...data}),signal:abort.signal});
    const result=await response.json();if(!response.ok)throw Error(result.error||'操作未接受');
    if(name==='home')setMode('measured');
    if(name==='connect'){heading.reset();if(view)view.headingReference=0;}
    if(['record','record_all'].includes(name))$('model-zero').checked=false;
    if(name==='imu_level')$('level-confirmed').checked=false;
    // Hardware work is queued on the server; polling displays completion/errors.
    if(state)state.busy=true;
  }catch(e){localError=String(e);}finally{clearTimeout(timer);sending=false;render();}
}
const bindings={'connect':'connect','disconnect':'disconnect','release-all':'release_all','lock-all':'lock_all','lock':'lock','release':'release','zero':'zero','zero-all':'zero_all','home':'home','record':'record','record-all':'record_all','save-joints':'save_joints','discard-joints':'discard_joints','imu-upright':'imu_upright','save-imu':'save_imu','discard-imu':'discard_imu'};
for(const [id,name]of Object.entries(bindings))$(id).onclick=()=>action(name);
$('plus').onclick=()=>action('jog',{direction:1});$('minus').onclick=()=>action('jog',{direction:-1});
$('settings').onclick=()=>action('settings',{step:Number($('step').value),speed:Number($('speed').value)});
$('imu-level').onclick=()=>{setMode('measured');action('imu_level',{level_confirmed:$('level-confirmed').checked});};
$('imu-first').onclick=()=>{setMode('measured');action('imu_first',{pose:$('first-pose').value});};
document.addEventListener('keydown',e=>{
  if(e.code==='Space'&&!['INPUT','SELECT','TEXTAREA'].includes(e.target.tagName)){e.preventDefault();if(state?.is_owner)action('release_all');return;}
  if(['INPUT','SELECT','TEXTAREA'].includes(e.target.tagName)||e.ctrlKey||e.altKey||e.metaKey)return;
  if(e.key.toLowerCase()==='a'){e.preventDefault();shift(-1);}else if(e.key.toLowerCase()==='d'){e.preventDefault();shift(1);}
  else if(['+','=','-'].includes(e.key)){e.preventDefault();const button=$(e.key==='-'?'minus':'plus');if(!button.disabled)button.click();}
});
function render(){
  const s=state,rows=s?.rows||[],owner=online&&s?.connected&&s?.is_owner,busy=!!(s?.busy||sending),moving=!!s?.moving;
  const row=rows.find(r=>r.id===selected),held=rows.some(r=>r.held),supported=$('supported').checked,imu=s?.imu||{};
  $('connection').textContent=!online?'服务未连接':s?.connected?s.is_owner?'已连接实机':'另一页面已连接':'服务在线 · 未接管';$('connection').classList.toggle('online',!!owner);
  const message=networkError||localError||s?.error||'';$('error').textContent=message;$('error').hidden=!message;
  $('message').textContent=s?.capture?`${s.capture.phase} ${s.capture.count} / ${s.capture.total}，请保持躯干不动；可随时点击全部卸力取消。`:(s?.message||'正在读取服务状态…');
  $('connect').disabled=!online||!!s?.connected||busy;
  $('disconnect').disabled=!owner;$('release-all').disabled=!owner;
  for(const id of ['lock-all','lock'])$(id).disabled=!owner||busy||moving||!supported;
  $('release').disabled=!owner||busy||!row?.held;
  for(const id of ['plus','minus'])$(id).disabled=!owner||busy||!row?.held||!supported;
  for(const id of ['zero','zero-all','home'])$(id).disabled=!owner||busy||moving||!supported||!!s?.draft_count;
  $('settings').disabled=!owner||busy;
  for(const id of ['record','record-all'])$(id).disabled=!owner||busy||moving||!$('model-zero').checked;
  for(const id of ['save-joints','discard-joints'])$(id).disabled=!owner||busy||moving||!s?.draft_count||(id==='save-joints'&&!!s?.candidate);
  $('imu-level').disabled=!owner||busy||moving||!imu.valid||!$('level-confirmed').checked;
  $('imu-first').disabled=!owner||busy||moving||held;
  $('imu-upright').disabled=!owner||busy||moving||held||!s?.first;
  $('save-imu').disabled=!owner||busy||moving||!s?.candidate||(held&&s.candidate.method!=='level-trim');
  $('discard-imu').disabled=!owner||busy||(!s?.first&&!s?.candidate);
  $('heading-zero').disabled=!online||!imu.valid||!heading.valid;
  const settings=`${s?.step}/${s?.speed}`;if(settings!==lastSettings&&s){$('step').value=String(s.step);$('speed').value=String(s.speed);lastSettings=settings;}
  $('joint-summary').textContent=row?`ID ${selected} · ${labels[selected]}\n实际 raw ${row.valid?row.raw:'未应答'} · 模型角 ${format(row.angle_deg,2,'°')} · ${row.held?'已锁定':'已卸力'}\n已存零位 ${row.zero} · sign ${row.sign>0?'+1':'−1'} · 舵机 raw 范围 ${row.limits.join('…')}\n${format(row.temp,0,'℃')} / ${format(row.volts,1,'V')} / ${format(row.current_ma,0,'mA')} · P/D/I ${row.gains?.join('/')||'—'}`:'连接后显示实测位置、零位与舵机限位。';
  const drafts=rows.filter(r=>r.draft!==null);$('draft-summary').textContent=drafts.length?`${drafts.length} 个零位待保存：\n`+drafts.map(r=>`${r.id}: ${r.zero} → ${r.draft}`).join('  '):'尚无待保存零位';
  $('first-status').textContent=s?.first?`${s.first.pose==='prone'?'俯趴':'仰躺'}已采集 · ${s.first.samples} 帧 · 波动 ${format(s.first.spread95_deg,2,'°')}`:'尚未采集';
  $('capture-progress').textContent=s?.capture?`${s.capture.phase} ${s.capture.count} / ${s.capture.total}`:'每次静置 1 秒，再采样约 3 秒。';
  const candidate=s?.candidate;
  if(candidate){
    const detail=candidate.method==='level-trim'
      ?`水平修正：前倾 ${format(candidate.fit.before.forward_deg,2,'°')} → ${format(candidate.fit.after.forward_deg,2,'°')}，左倾 ${format(candidate.fit.before.left_deg,2,'°')} → ${format(candidate.fit.after.left_deg,2,'°')}\n总修正 ${format(candidate.fit.correction_deg,2,'°')} · 波动 ${format(candidate.level.spread95_deg,2,'°')}`
      :`两姿态夹角 ${format(candidate.fit.separation_deg,2,'°')}；请对照实物核对前后、左右方向。`;
    $('imu-result').textContent=`候选 mount = [${candidate.mount.map(v=>format(v,9)).join(', ')}]\n${detail}\n当前仅预览，点击“保存IMU校准”写入文件。`;
  }else $('imu-result').textContent='尚无候选。可以水平微调，或展开两姿态安装方向校准。';
  const imuValid=online&&s?.connected&&imu.valid;
  $('forward').textContent=imuValid?format(imu.forward_deg,1,'°'):'—';$('left').textContent=imuValid?format(imu.left_deg,1,'°'):'—';
  $('imu-live').textContent=imuValid?(s.mount_source==='candidate'?'候选预览':'已存 mount'):s?.connected?'无有效数据':'未连接';
  const healthy=rows.filter(r=>r.valid);$('bus-summary').textContent=healthy.length?`${healthy.length}/${rows.length} 应答 · 最低 ${Math.min(...healthy.map(r=>r.volts)).toFixed(1)}V · 最高 ${Math.max(...healthy.map(r=>r.temp))}℃`:'未连接';
  const body=$('rows');
  if(body.children.length!==rows.length){body.replaceChildren();for(const r of rows){const tr=document.createElement('tr');tr.dataset.id=r.id;tr.onclick=()=>select(r.id);for(let i=0;i<10;i++)tr.append(document.createElement('td'));body.append(tr);}}
  for(const r of rows){const tr=body.querySelector(`[data-id="${r.id}"]`);tr.classList.toggle('selected',r.id===selected);const values=[`${r.id} · ${r.label}`,r.valid?r.raw:'未答',format(r.angle_deg,1,'°'),r.zero,r.draft??'—',r.goal??'—',format(r.temp,0,'℃'),format(r.volts,1,'V'),format(r.current_ma,0,'mA'),r.valid?r.held?'锁定':'卸力':'未答'];values.forEach((v,i)=>{tr.children[i].textContent=v;});tr.children[6].classList.toggle('bad',r.temp>=55);tr.children[7].classList.toggle('bad',r.volts<6.6);}
  $('file-path').textContent=s?.calibration||'—';$('backup').textContent=s?.last_backup?`最近一次旧文件备份：${s.last_backup}`:'每次保存都先保留旧文件；舵机保存改 zero，IMU保存改 mount。';$('version').textContent=s?.version||'calibration-web-v3-imu-level';
  $('diagnostics').textContent=`串口：${s?.serial||'—'}\nIMU状态：${imuValid?'在线':imu.error||'未连接'}\n当前mount来源：${s?.mount_source==='candidate'?'候选（尚未保存）':'已保存配置'}\nmount：[${vector(s?.mount)}]\n躯干重力：[${vector(imu.gravity)}]\n传感器重力：[${vector(imu.gravity_sensor)}]\n角速度XYZ（°/s）：[${vector(imu.gyro)}]\n样本：${imu.counter??'—'}  flags：${finite(imu.flags_raw)?'0x'+imu.flags_raw.toString(16).padStart(2,'0'):'—'}（原值）\n应答：${format(imu.read_ms,1,'ms')}  累计未答/无效：${imu.misses??0}\n会话记录：${s?.session_dir||'—'}`;
  if(mode==='measured'){
    const live=online&&s?.connected&&rows.length>=14&&rows.filter(r=>r.id!==34).every(r=>r.valid);
    const mountKey=JSON.stringify(s?.mount);if(mountKey!==lastMount){heading.reset();lastMount=mountKey;if(view)view.headingReference=0;}
    const h=heading.update(imu,imu.mount_matrix,!!imuValid);
    if(view){const joints=REFERENCE_IDS.map(id=>{const r=rows.find(r=>r.id===id);return live&&r?.valid?r.angle_deg*Math.PI/180:null;});view.update({mode:'local',channels:{state:{status:live?'live':'stale'}},state:{joints,odom:{yaw:h.valid?h.yaw:null}},imu:{gravity:imu.gravity,status:imuValid?'live':'stale'}});}
    $('model-label').textContent=live?imuValid?s.mount_source==='candidate'?'实机 · 候选mount':'实机 · 实时姿态':'实测关节 · IMU无效':'暂无有效实机反馈';
    $('view-help').textContent=live?'点击舵机选关节；拖动画面改变视角。朝向为相对显示，可能漂移；地面高度仅为显示参考。':'未连接或反馈过期时模型变淡，不代表机器人已处于零位。参考按钮只改变画面。';
  }else{$('model-label').textContent='参考演示 · 不驱动实物';$('view-help').textContent='当前是模型参考姿势，不是实机反馈。对照摆放后，用右侧按钮记录零位。';}
}
async function poll(){
  const abort=new AbortController(),timer=setTimeout(()=>abort.abort(),1800);
  try{const response=await fetch('/api/status',{headers,signal:abort.signal});const next=await response.json();if(!response.ok)throw Error(next.error||'状态读取失败');state=next;online=true;networkError='';
    if(lastConnected&&!state.connected){$('supported').checked=false;$('model-zero').checked=false;$('level-confirmed').checked=false;heading.reset();}
    lastConnected=state.connected;render();
  }catch(e){online=false;networkError='连接中断：'+String(e);render();}finally{clearTimeout(timer);setTimeout(poll,150);}
}
async function initView(){try{let next;const probe=document.createElement('canvas');const context=probe.getContext('webgl2');if(context){context.getExtension('WEBGL_lose_context')?.loseContext();next=new LiveDuckView();}else{const {CanvasDuckView}=await import('/canvas-view.js');next=new CanvasDuckView();}next.headingReference=0;await next.init($('canvas'),REFERENCE_IDS.map(id=>officialStandingDegrees[id]*Math.PI/180),i=>select(REFERENCE_IDS[i]));view=next;$('loading').hidden=true;view.selectJoint(REFERENCE_IDS.indexOf(selected));view.setReference(mode);render();}catch(e){$('loading').textContent='3D加载失败：'+String(e);}}
render();poll();initView();
