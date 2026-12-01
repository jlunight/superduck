// CPU canvas fallback: same upstream kinematics, part bounds instead of meshes.
// Used only when the browser cannot create a WebGL context; no hardware control.
import * as T from './ref/vendor/three.module.min.js';
import {parseDuck,rootQuaternion} from './ref/pose.js';
import {resolvePoseSample} from './ref/pose-state.js';
import {referencePose} from './ref/calibration-reference.js';
import {servoPartMap} from './ref/joint-map.js';
export class CanvasDuckView {
 constructor(){this.referenceMode='measured';this.selected=0;this.headingReference=0;this.yaw=0;this.gravity=[0,0,-1];this.joints=Array(15).fill(0);this.live=false;this.azimuth=0;this.elevation=.2;this.zoom=1;}
 async init(container,home,onSelect){
  this.container=container;this.onSelect=onSelect;
  this.canvas=document.createElement('canvas');this.canvas.setAttribute('aria-label','简化3D机器人：同一关节运动学，无WebGL兼容显示');container.append(this.canvas);this.ctx=this.canvas.getContext('2d');
  const response=await fetch('/assets/duck-visual.bin');if(!response.ok)throw Error('模型读取失败');this.model=parseDuck(await response.arrayBuffer());this.partsMap=servoPartMap(this.model);
  this.bounds=this.model.meshes.map(m=>{const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];for(let i=0;i<m.vertices.length;i+=3)for(let j=0;j<3;j++){lo[j]=Math.min(lo[j],m.vertices[i+j]);hi[j]=Math.max(hi[j],m.vertices[i+j]);}return Array.from({length:8},(_,k)=>new T.Vector3(...[0,1,2].map(j=>(k&(1<<j))?hi[j]:lo[j])));});
  this.bodyMatrices=[];this.partMatrices=this.model.parts.map(p=>new T.Matrix4().compose(new T.Vector3(...p.pos),new T.Quaternion(p.quat[1],p.quat[2],p.quat[3],p.quat[0]),new T.Vector3(1,1,1)));
  const resize=()=>{const r=container.getBoundingClientRect();this.canvas.width=Math.max(1,Math.round(r.width));this.canvas.height=Math.max(1,Math.round(r.height));this.draw();};this.observer=new ResizeObserver(resize);this.observer.observe(container);
  let down=null;
  this.canvas.addEventListener('pointerdown',e=>{down={x:e.clientX,y:e.clientY,lastX:e.clientX,lastY:e.clientY};this.canvas.setPointerCapture(e.pointerId);});
  this.canvas.addEventListener('pointermove',e=>{if(!down)return;this.azimuth-=(e.clientX-down.lastX)*.008;this.elevation=Math.max(-1.45,Math.min(1.5,this.elevation+(e.clientY-down.lastY)*.008));down.lastX=e.clientX;down.lastY=e.clientY;this.draw();});
  this.canvas.addEventListener('pointerup',e=>{if(down&&Math.hypot(e.clientX-down.x,e.clientY-down.y)<5){const r=this.canvas.getBoundingClientRect(),point=[e.clientX-r.left,e.clientY-r.top];const hit=(this.hits||[]).map(h=>({...h,distance:Math.hypot(h.x-point[0],h.y-point[1])})).sort((a,b)=>a.distance-b.distance)[0];if(hit&&hit.distance<45)this.onSelect(hit.joint);}down=null;});
  this.canvas.addEventListener('pointercancel',()=>{down=null;});
  this.canvas.addEventListener('wheel',e=>{e.preventDefault();this.zoom=Math.max(.45,Math.min(2.8,this.zoom*Math.exp(-e.deltaY*.001)));this.draw();},{passive:false});
  resize();return this;
 }
 update(snapshot){const s=resolvePoseSample(snapshot);this.live=s.live;if(s.live){this.joints=s.joints.map(x=>Number.isFinite(x)?x:0);if(s.gravity)this.gravity=s.gravity;const yaw=snapshot.state?.odom?.yaw;if(Number.isFinite(yaw))this.yaw=yaw-(this.headingReference||0);}this.draw();}
 selectJoint(index){this.selected=index;if(index===9&&this.referenceMode==='positive')this.referenceMode='zero';this.draw();}
 setReference(mode){this.referenceMode=mode;this.draw();return true;}
 view(name){this.azimuth=name==='side'?-Math.PI/2:0;this.elevation=name==='top'?1.5:.2;this.draw();}
 draw(){
  if(!this.model||!this.ctx)return;
  const ctx=this.ctx,w=this.canvas.width,h=this.canvas.height,reference=this.referenceMode!=='measured';
  const joints=reference?referencePose(this.referenceMode,this.selected,1):this.joints;
  const q=rootQuaternion(reference?[0,0,-1]:this.gravity,reference?0:this.yaw)||[1,0,0,0];
  const root=new T.Matrix4().makeRotationFromQuaternion(new T.Quaternion(q[1],q[2],q[3],q[0]));
  this.model.bodies.forEach((b,i)=>{const quat=new T.Quaternion(b.quat[1],b.quat[2],b.quat[3],b.quat[0]);if(b.joint>=0)quat.multiply(new T.Quaternion().setFromAxisAngle(new T.Vector3(...b.axis).normalize(),joints[b.joint]||0));const local=new T.Matrix4().compose(new T.Vector3(...b.pos),quat,new T.Vector3(1,1,1));this.bodyMatrices[i]=new T.Matrix4().multiplyMatrices(b.parent<0?root:this.bodyMatrices[b.parent],local);});
  const parts=this.model.parts.map((p,index)=>{const m=new T.Matrix4().multiplyMatrices(this.bodyMatrices[p.body],this.partMatrices[index]);return {points:this.bounds[p.mesh].map(v=>v.clone().applyMatrix4(m)),rgb:p.rgb,joint:this.partsMap.get(index)??-1};});
  const minz=Math.min(...parts.flatMap(p=>p.points.map(v=>v.z)));
  for(const p of parts)for(const point of p.points)point.z-=minz;
  const center=new T.Vector3(0,0,.15),distance=.65/this.zoom;
  const camera=center.clone().add(new T.Vector3(Math.cos(this.elevation)*Math.cos(this.azimuth),Math.cos(this.elevation)*Math.sin(this.azimuth),Math.sin(this.elevation)).multiplyScalar(distance));
  const forward=center.clone().sub(camera).normalize(),right=new T.Vector3().crossVectors(forward,new T.Vector3(0,0,1)).normalize(),up=new T.Vector3().crossVectors(right,forward).normalize();
  const project=v=>{const d=v.clone().sub(camera),depth=d.dot(forward),scale=Math.min(w,h)*1.4/Math.max(.025,depth);return {x:w/2+d.dot(right)*scale,y:h/2-d.dot(up)*scale,depth};};
  ctx.fillStyle='#101619';ctx.fillRect(0,0,w,h);
  function line(a,b,color,width=1){a=project(a);b=project(b);if(a.depth<=.025||b.depth<=.025)return;ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();}
  for(let i=-8;i<=8;i++){line(new T.Vector3(i*.05,-.4,0),new T.Vector3(i*.05,.4,0),'#26343b');line(new T.Vector3(-.4,i*.05,0),new T.Vector3(.4,i*.05,0),'#26343b');}
  const faces=[],indices=[[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];this.hits=[];
  for(const p of parts){const pp=p.points.map(project);for(const face of indices){const corners=face.map(i=>pp[i]);if(corners.every(v=>v.depth>.025))faces.push({corners,depth:corners.reduce((a,v)=>a+v.depth,0)/4,rgb:p.rgb,joint:p.joint});}if(p.joint>=0){const point=p.points.reduce((a,v)=>a.add(v),new T.Vector3()).multiplyScalar(1/8);this.hits.push({...project(point),joint:p.joint});}}
  ctx.globalAlpha=this.live||reference?1:.4;
  faces.sort((a,b)=>b.depth-a.depth).forEach(face=>{const chosen=face.joint===this.selected;ctx.fillStyle=chosen?'#a2cc73':`rgb(${face.rgb.map(v=>Math.min(255,Math.round(v*.8+22))).join(',')})`;ctx.strokeStyle=chosen?'#daf9ad':'#151f25';ctx.lineWidth=chosen?1.4:.6;ctx.beginPath();face.corners.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.closePath();ctx.fill();ctx.stroke();});ctx.globalAlpha=1;
  const origin=new T.Vector3().applyMatrix4(this.bodyMatrices[0]);origin.z-=minz;
  [[.09,0,0,'#ed7972','X 前'],[0,.09,0,'#8dcb77','Y 左'],[0,0,.09,'#78a9ee','Z 上']].forEach(([x,y,z,color,label])=>{const end=new T.Vector3(x,y,z).applyMatrix4(this.bodyMatrices[0]);end.z-=minz;line(origin,end,color,3);const pp=project(end);ctx.fillStyle=color;ctx.font='12px sans-serif';ctx.fillText(label,pp.x+5,pp.y);});
  ctx.fillStyle='#afbdc6';ctx.font='12px sans-serif';ctx.fillText('兼容3D · 同一关节骨架 / 简化外形',12,22);
 }
}
