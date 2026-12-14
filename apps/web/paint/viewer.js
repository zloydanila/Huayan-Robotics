/* Playback of sampled Elfin link positions. All world units are mm, Z up. */
"use strict";
class PaintViewer {
  constructor(host, tip) {
    const T = THREE;
    this.host = host;
    this.tip = tip;
    this.renderer = new T.WebGLRenderer({antialias:true, alpha:true});
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    host.append(this.renderer.domElement);
    this.scene = new T.Scene();
    this.camera = new T.OrthographicCamera(-1,1,1,-1,1,9000);
    this.camera.up.set(0,0,1);
    this.controls = new T.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.maxPolarAngle = Math.PI * .55;
    this.controls.minZoom = .36;
    this.controls.maxZoom = 7;
    this.controls.addEventListener("change", () => {this.dirty=true; tip.hidden=true;});
    this.scene.add(new T.HemisphereLight(0xe4f6ff,0x59748e,1.05));
    this.scene.children[0].position.set(0,0,1);
    const sun = new T.DirectionalLight(0xfff8ef,1.08);
    sun.position.set(1,-2,3);
    const rim = new T.DirectionalLight(0x75daff,.75);
    rim.position.set(-1,2,1);
    this.scene.add(sun,rim);
    this.table = new T.Group();
    this.arm = new T.Group();
    this.scene.add(this.table,this.arm);
    this.buildCell();
    this.buildArm();
    this.layer=false;
    this.detail=true;
    this.showPath=true;
    this.resize = new ResizeObserver(()=>this.fit());
    this.resize.observe(host);
    const ray = new T.Raycaster();
    host.addEventListener("pointermove", e=>{
      if (!this.mesh || e.buttons) {tip.hidden=true;return;}
      const r=host.getBoundingClientRect();
      ray.setFromCamera({x:(e.clientX-r.left)/r.width*2-1,y:1-(e.clientY-r.top)/r.height*2},this.camera);
      const hit=ray.intersectObject(this.mesh)[0];
      tip.hidden=!hit;
      if (!hit) return;
      const i=hit.face, p=this.mesh.geometry.attributes.position;
      const vertex=k=>new T.Vector3().fromBufferAttribute(p,k);
      const q=T.Triangle.getBarycoord(this.mesh.worldToLocal(hit.point),vertex(i.a),vertex(i.b),vertex(i.c),new T.Vector3());
      this.probe={i,q};
      this.readProbe();
      tip.style.left=Math.max(2,Math.min(e.clientX-r.left+14,r.width-190))+"px";
      tip.style.top=Math.max(8,e.clientY-r.top-42)+"px";
    });
    host.addEventListener("pointerleave",()=>tip.hidden=true);
  }

  readProbe(){
    if(!this.probe || this.tip.hidden)return;
    const {i,q}=this.probe;
    const value=q.x*this.values[i.a]+q.y*this.values[i.b]+q.z*this.values[i.c];
    this.tip.textContent=value.toFixed(1).replace(".",",")+" мкм · "+Math.round(value/this.target*100)+"% цели";
  }

  buildCell() {
    const T=THREE;
    const box=(x,y,z,w,d,h,c)=>{
      const m=new T.Mesh(new T.BoxGeometry(w,d,h),new T.MeshStandardMaterial({color:c,roughness:.72}));
      m.position.set(x,y,z);
      this.table.add(m);
    };
    box(550,0,-29,1600,1600,56,0x263646);
    box(550,0,-63,1550,1550,14,0x12212d);
    for(const x of [-170,1270])for(const y of [-720,720])box(x,y,-360,80,80,600,0x283b4c);
    const grid=new T.GridHelper(1600,32,0x54758b,0x405768);
    grid.rotation.x=Math.PI/2;
    grid.position.set(550,0,0);
    grid.material.opacity=.52;
    grid.material.transparent=true;
    this.table.add(grid);
    const floor=new T.GridHelper(9000,60,0x426174,0x394b60);
    floor.rotation.x=Math.PI/2;
    floor.position.z=-660;
    floor.material.transparent=true;
    floor.material.opacity=.32;
    this.table.add(floor);
    for (let i=0;i<8;i++){
      const angle=Math.PI*i/4;
      box(Math.cos(angle)*122,Math.sin(angle)*122,10,14,14,19,0x9aafbf);
    }
  }

  buildArm() {
    const T=THREE;
    const white=0xe0e9f1, dark=0x203445, blue=0x219591, black=0x101e29;
    const part=(group,geo,color)=>{
      const m=new T.Mesh(geo,new T.MeshStandardMaterial({color,roughness:.41,metalness:.22}));
      group.add(m);
      return m;
    };
    const tube=(g,r1,r2,z0,z1,col)=>{
      const m=part(g,new T.CylinderGeometry(r2,r1,z1-z0,40),col);
      m.rotation.x=Math.PI/2; m.position.z=(z0+z1)/2;
      return m;
    };
    tube(this.arm,151,151,0,18,dark);
    tube(this.arm,111,97,18,85,white);
    tube(this.arm,97,97,85,103,black);
    tube(this.arm,98,98,103,113,blue);
    tube(this.arm,97,88,113,248,white);
    const link=(length,r)=>{
      const g=new T.Group();
      tube(g,r,r*.79,30,length-24,white);
      tube(g,r,r,74,96,dark);
      tube(g,r*.88,r*.88,length-105,length-93,blue);
      this.arm.add(g);
      return g;
    };
    this.upper=link(600,69);
    this.lower=link(700,57);
    const hub=r=>{
      const g=new T.Group();
      tube(g,r,r,-r*.95,r*.95,white);
      for(const sign of [-1,1]){
        const cap=new T.Group();g.add(cap);cap.rotation.x=sign<0?Math.PI:0;
        tube(cap,r*.92,r*.92,.94*r,1.02*r,dark);
        tube(cap,r*.74,r*.74,1.02*r,1.06*r,blue);
        tube(cap,r*.54,r*.52,1.06*r,1.10*r,dark);
      }
      this.arm.add(g);
      return g;
    };
    this.shoulder=hub(96);
    this.elbow=hub(83);
    this.wrist=hub(63);
    const tool=this.tool=new T.Group();
    this.arm.add(tool);
    tube(tool,54,46,-155,-30,white);
    tube(tool,48,48,-55,-43,blue);
    tube(tool,48,48,-30,8,dark);
    tube(tool,41,41,8,22,blue);
    tube(tool,31,26,22,133,black);
    tube(tool,28,21,133,163,0xa6c0cd);
    tube(tool,20,10,163,195,0xe8a657);
    tube(tool,11,11,195,200,black);
    const cam=part(tool,new T.BoxGeometry(114,34,38),dark);
    cam.position.set(-16,-71,27);
    const bracket=part(tool,new T.BoxGeometry(30,70,12),black);
    bracket.position.set(-16,-34,11);
    for(const x of [-47,-16,15]){
      const lens=tube(tool,9,9,46,49,0x62c5e0);lens.position.set(x,-71,47);
    }
    const nozzle=this.nozzle=new T.Group();
    nozzle.position.z=200;
    tool.add(nozzle);
    const cone=new T.Mesh(new T.ConeGeometry(1,1,32,1,true),
      new T.MeshBasicMaterial({color:0x58ffda,opacity:.22,transparent:true,side:T.DoubleSide,depthWrite:false}));
    cone.rotation.x=-Math.PI/2;cone.position.z=.5;
    nozzle.add(cone);
    const dust=new T.BufferGeometry();
    this.dustPos=new T.BufferAttribute(new Float32Array(150*3),3);
    dust.setAttribute("position",this.dustPos);
    nozzle.add(new T.Points(dust,new T.PointsMaterial({color:0xd6fff6,transparent:true,opacity:.76,size:1.75,depthWrite:false})));
    this.base=new T.Vector3(0,0,260);
    this.unitZ=new T.Vector3(0,0,1);
  }

  set(data, plan) {
    const T=THREE;
    for(const old of [this.mesh,this.route,this.outline])if(old){
      this.scene.remove(old);old.geometry.dispose();old.material.dispose();
    }
    this.tip.hidden=true;
    this.target=data.target;
    this.plan=plan;
    this.nozzle.scale.set(data.settings.fan/2,25,data.settings.standoff);
    const vertices=data.vertices, n=vertices.length, triangles=[];
    let offset=0;
    for(const [h,w] of data.grids){
      for(let j=0;j<h-1;j++)for(let i=0;i<w-1;i++){
        const a=offset+j*w+i;
        triangles.push(a,a+1,a+w+1,a,a+w+1,a+w);
      }
      offset+=w*h;
    }
    const g=new T.BufferGeometry();
    g.setAttribute("position",new T.Float32BufferAttribute(vertices.flat(),3));
    g.setIndex(triangles);
    this.color=new T.BufferAttribute(new Float32Array(3*n),3);
    g.setAttribute("color",this.color);
    this.mesh=new T.Mesh(g,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide}));
    this.mesh.position.set(plan.centre[0]-550,plan.centre[1],0);
    this.outline=new T.LineSegments(new T.EdgesGeometry(g,35),
      new T.LineBasicMaterial({color:0x18212f,transparent:true,opacity:.35}));
    this.outline.position.copy(this.mesh.position);
    this.scene.add(this.mesh,this.outline);
    const path=[],colors=[];
    for(let i=1;i<plan.path.length;i++){
      const w=plan.path[i], c=w[3]?[.34,.93,.8]:[.46,.57,.72];
      path.push(...plan.path[i-1].slice(0,3),...w.slice(0,3));colors.push(...c,...c);
    }
    const geo=new T.BufferGeometry();
    geo.setAttribute("position",new T.Float32BufferAttribute(path,3));
    geo.setAttribute("color",new T.Float32BufferAttribute(colors,3));
    this.route=new T.LineSegments(geo,new T.LineBasicMaterial({vertexColors:true,transparent:true,opacity:.68}));
    this.scene.add(this.route);
    this.values=new Float32Array(n);
    this.accum=new Int32Array(n);
    this.rows=0;
    this.wet=null;
    this.finished=null;
    if(plan.increments){
      const str=atob(plan.increments), raw=new Uint8Array(str.length);
      for(let i=0;i<str.length;i++)raw[i]=str.charCodeAt(i);
      this.wet=new Uint16Array(raw.buffer);
    }
    this.frames=plan.frames;
    this.mode(this.layer || plan.blocked);
  }

  mode(layer){
    this.layer=layer;
    this.arm.visible=!layer&&!!this.frames;
    this.route.visible=!layer&&this.showPath;
    this.table.visible=!layer;
    this.view("iso");
  }

  fit(){
    const w=this.host.clientWidth,h=this.host.clientHeight;
    if (!w||!h) return;
    this.renderer.setSize(w,h,false);
    const size=this.layer?Math.max(520,730*h/w):Math.max(1680,2070*h/w);
    this.camera.left=-size*w/h/2;this.camera.right=-this.camera.left;
    this.camera.top=size/2;this.camera.bottom=-size/2;
    this.camera.updateProjectionMatrix();this.dirty=true;
  }

  view(id){
    if (!this.plan) return;
    const [x,y]=this.plan.centre;
    const t=this.controls.target;
    if(this.layer)t.set(x,y,55);
    else t.set(x*.52,y*.53,470);
    const d={iso:this.layer?[.95,-1.65,1.12]:[1.42,-1.4,.85],front:[0,-2,.15],top:[0,-.0001,2],side:[2,0,.15]}[id];
    this.camera.zoom=1;
    this.camera.position.set(...d).multiplyScalar(1500).add(t);
    this.fit();this.controls.update();this.dirty=true;
  }

  pose(t){
    const T=THREE, frames=this.frames;
    const i=locate(frames,t), a=frames[Math.max(0,i-1)], b=frames[i];
    const k=a===b?0:(t-a[0])/(b[0]-a[0]);
    const v=j=>new T.Vector3().fromArray(a,j).lerp(new T.Vector3().fromArray(b,j),k);
    const e=v(1),w=v(4),f=v(7),fan=v(10).normalize();
    const u=e.clone().sub(this.base).normalize(),l=w.clone().sub(e).normalize();
    const z=f.clone().sub(w).normalize(),y=z.clone().cross(fan).normalize();
    const point=(obj,pos,axis)=>{
      obj.position.copy(pos);obj.quaternion.setFromUnitVectors(this.unitZ,axis);
    };
    const axis=u.clone().cross(l).normalize();
    point(this.upper,this.base,u);point(this.lower,e,l);
    point(this.shoulder,this.base,axis);point(this.elbow,e,axis);
    point(this.wrist,w,l.clone().cross(z).normalize());
    this.tool.position.copy(f);
    this.tool.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(y.clone().cross(z),y,z));
    const cloud=this.dustPos;
    for(let j=0;j<cloud.count;j++){
      const h=(j*.618033988+t*4)%1, r=Math.sqrt((j*.33123)%1)*h;
      cloud.setXYZ(j,r*Math.cos(j*2.4),r*Math.sin(j*2.4),h);
    }
    cloud.needsUpdate=true;
  }

  update(t,index,final){
    const p=this.plan, m=p.moves, n=this.values.length;
    if(this.arm.visible){ this.pose(t);this.nozzle.visible=m[index][1]>=0; }
    if(!final || !this.finished){
      const row=final?-1:m[index][1];
      if(final)this.values.set(p.film);
      else {
        const before=index?m[index-1][0]:0;
        const amount=(t-before)/(m[index][0]-before);
        let target=row;
        if(target<0){
          let j=index-1;
          while(j>=0 && m[j][1]<0)j--;
          target=j<0?0:m[j][1]+1;
        }
        while(this.rows!==target){
          const forward=this.rows<target,offset=(forward?this.rows++:--this.rows)*n;
          for(let j=0;j<n;j++)this.accum[j]+=forward?this.wet[offset+j]:-this.wet[offset+j];
        }
        for(let j=0;j<n;j++)this.values[j]=(this.accum[j]+(row<0?0:this.wet[row*n+j]*amount))*.01;
      }
      const ramp=[[.267,.478,.98],[.22,.776,1],[.294,.898,.671],[1,.82,.4],[1,.392,.365]];
      for(let j=0;j<n;j++){
        const ratio=this.values[j]/this.target;
        const s=Math.max(0,Math.min(3.9999,2+(ratio-1)*(this.detail?10:2))),i=Math.floor(s),v=s-i;
        const c=ramp[i],d=ramp[i+1];
        if(this.values[j]<=0)this.color.setXYZ(j,.52,.59,.65);
        else this.color.setXYZ(j,c[0]+(d[0]-c[0])*v,c[1]+(d[1]-c[1])*v,c[2]+(d[2]-c[2])*v);
      }
      this.color.needsUpdate=true;
    }
    this.readProbe();
    this.finished=final;
    this.dirty=true;
  }

  render(){
    if(this.dirty){this.renderer.render(this.scene,this.camera);this.dirty=false;}
  }
}
