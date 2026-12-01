// Sensor quaternion maps sensor vectors into world coordinates. The mounting
// matrix maps sensor -> body, so its first ROW is body-forward in sensor axes.
// Keep this conversion aligned with the gravity mounting advertised by the reader.
export function bodyHeading(quaternion, mount) {
  if(!Array.isArray(quaternion)||quaternion.length!==4||!quaternion.every(Number.isFinite))return null;
  if(!Array.isArray(mount)||mount.length!==3||!mount.every(r=>Array.isArray(r)&&r.length===3&&r.every(Number.isFinite)))return null;
  for(let i=0;i<3;i++)for(let j=0;j<3;j++){
    if(Math.abs(mount[i].reduce((sum,x,k)=>sum+x*mount[j][k],0)-(i===j?1:0))>1e-4)return null;
  }
  const [a,b,c]=mount;
  const determinant=a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0]);
  if(Math.abs(determinant-1)>1e-4)return null;
  const norm=Math.hypot(...quaternion);if(norm<.1)return null;
  const [w,x,y,z]=quaternion.map(v=>v/norm),[vx,vy,vz]=mount[0];
  const tx=2*(y*vz-z*vy),ty=2*(z*vx-x*vz),tz=2*(x*vy-y*vx);
  const fx=vx+w*tx+y*tz-z*ty,fy=vy+w*ty+z*tx-x*tz;
  // Yaw is undefined when body-forward is nearly vertical; retain last heading.
  if(Math.hypot(fx,fy)<.05)return null;
  return Math.atan2(fy,fx);
}

export class RelativeHeading {
  constructor(){this.reset();}
  reset(){this.reference=null;this.current=null;this.yaw=0;this.valid=false;}
  update(imu,mount,fresh){
    const angle=fresh&&imu?.valid?bodyHeading(imu.quat_wxyz,mount):null;
    this.valid=Number.isFinite(angle);
    if(this.valid){
      this.current=angle;
      if(this.reference===null)this.reference=angle;
      this.yaw=Math.atan2(Math.sin(angle-this.reference),Math.cos(angle-this.reference));
    }
    return {valid:this.valid,yaw:this.yaw};
  }
  zero(){if(!this.valid)return false;this.reference=this.current;this.yaw=0;return true;}
}
