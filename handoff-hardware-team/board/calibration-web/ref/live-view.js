import {DuckView} from './duck.js';

// Keep upstream geometry/kinematics untouched. Limit local drawing cost so a
// software WebGL renderer cannot starve the live-data polling loop.
export class LiveDuckView extends DuckView {
  async init(...args) {
    await super.init(...args);
    const resize=()=>{
      this.renderer.setPixelRatio(Math.min(devicePixelRatio,1,640/this.container.clientWidth,480/this.container.clientHeight));
      this.dirty=true;
    };
    this.qualityObserver=new ResizeObserver(resize);
    this.qualityObserver.observe(this.container);
    this.controls.addEventListener('change',()=>{this.dirty=true;});
    resize();
    return this;
  }
  update(snapshot){super.update(snapshot);this.dirty=true;}
  view(name){super.view(name);this.dirty=true;}
  frame(){
    const now=performance.now();
    const animated=this.referenceMode!=='measured'&&this.referenceAnimating;
    if(animated){this.renderReference(now);this.onDisplayChange?.();}
    if(this.focus){this.advanceFocus(now);this.dirty=true;}
    this.controls.update();
    if(this.dirty||animated||!this.lastDraw){
      this.updateBodyMarkers();this.renderer.render(this.scene,this.camera);
      this.dirty=false;this.lastDraw=now;
    }
    setTimeout(()=>requestAnimationFrame(()=>this.frame()),66);
  }
}
