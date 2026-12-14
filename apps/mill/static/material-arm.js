/* Elfin E10-L, spherical wrist, mm in robot base. Fixed orientation means
   the same translation takes every taught flange point to the displayed tip. */
"use strict";
function materialPose(setup,pose) {
  const {rotation:r,flange:f,zero,ucs,arm:[d1,a2,d4,d6],limits:[low,high]}=setup;
  const [,,,,,x,y,z]=pose, u=x+zero[0],v=y+zero[1];
  const flange=r.map(([a,b,c],i)=>ucs[i]+a*u+b*v+c*z);
  const wrist=flange.map((n,i)=>n-d6*f[i][2]);
  const rho=Math.hypot(wrist[0],wrist[1]),h=wrist[2]-d1;
  const c3=(rho*rho+h*h-a2*a2-d4*d4)/(2*a2*d4);
  if(Math.abs(c3)>1+1e-9) return null;
  // One representative elbow branch, independent of scrub direction.
  for(const sign of [1,-1]) {
    const q1=Math.atan2(wrist[1],wrist[0]), q3=sign*Math.acos(Math.max(-1,Math.min(1,c3)));
    const q2=Math.atan2(d4*Math.sin(q3),a2+d4*c3)-Math.atan2(rho,h);
    const valid=(q,j)=>q*180/Math.PI>=low[j]-1e-6 && q*180/Math.PI<=high[j]+1e-6;
    if(!valid(q2,1) || !valid(q3,2)) continue;
    const radial=-a2*Math.sin(q2);
    const elbow=[radial*Math.cos(q1),radial*Math.sin(q1),d1+a2*Math.cos(q2)];
    return {flange,wrist,elbow,shoulder:[0,0,d1],axis:[-Math.sin(q1),Math.cos(q1),0]};
  }
  return null;
}
if(typeof module!=="undefined") module.exports=materialPose;

function materialArm(host,setup) {
  const T=THREE, V=(...a)=>new T.Vector3(...a);
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true});
  host.appendChild(renderer.domElement);
  const scene=new T.Scene(),camera=new T.OrthographicCamera(-1,1,1,-1,1,12000);
  camera.up.set(0,0,1);
  const controls=new T.OrbitControls(camera,renderer.domElement);
  controls.minZoom=.42;controls.maxZoom=24;controls.screenSpacePanning=true;
  const axis=(mat,j)=>V(...mat.map(row=>row[j]));
  const n=axis(setup.rotation,2),fz=axis(setup.flange,2);
  const baseR=new T.Matrix4().makeBasis(axis(setup.rotation,0),axis(setup.rotation,1),n);
  const direction=V(0,0,1);
  function group(parent=scene){ const m=new T.Group();parent.add(m);return m; }
  const moving=group(),assembly=group(moving),fixture=group();
  fixture.setRotationFromMatrix(baseR);
  // The mill uses a zero TCP with a fixed flange orientation. The extra bracket
  // and spindle length are illustrative; translate the entire workpiece equally.
  const spacer=fz.clone().multiplyScalar(68),offset=spacer.clone().addScaledVector(n,-186);
  const white=0xe0e9f4, steel=0x9caec2, dark=0x26384e,black=0x112237,blue=0x218fa7,gold=0xf8a94b;
  function tube(parent,r0,r1,lo,hi,color) {
    const mesh=new T.Mesh(new T.CylinderGeometry(r1,r0,hi-lo,40),
      new T.MeshStandardMaterial({color,roughness:.43,metalness:.22}));
    mesh.position.z=(hi+lo)/2;mesh.rotation.x=Math.PI/2;parent.add(mesh);
    return mesh;
  }
  function align(g,origin,dir){
    g.position.copy(origin);
    g.quaternion.setFromUnitVectors(direction,dir.clone().normalize());
  }
  function hub(rad){
    const g=group(moving);
    tube(g,rad,rad,-rad*.91,rad*.91,white);
    for(const side of [0,Math.PI]){
      const cap=group(g);cap.rotation.x=side;
      tube(cap,rad,rad*.93,rad*.9,rad*.99,steel);
      tube(cap,rad*.93,rad*.93,rad*.99,rad*1.04,dark);
      tube(cap,rad*.78,rad*.78,rad*1.04,rad*1.08,blue);
      tube(cap,rad*.57,rad*.55,rad*1.08,rad*1.11,black);
      for(let j=0;j<8;j++){
        const screw=tube(cap,rad*.04,rad*.04,rad*1.08,rad*1.1,white);
        screw.position.set(rad*.66*Math.cos(j*Math.PI/4),rad*.66*Math.sin(j*Math.PI/4),rad*1.09);
      }
    }
    return g;
  }
  function link(length,radius){
    const g=group(moving);
    tube(g,radius,radius*.84,12,length-12,white);
    tube(g,radius*1.04,radius*1.04,72,93,dark);
    tube(g,radius*1.04,radius*1.04,93,101,blue);
    tube(g,radius*.9,radius*.9,length-110,length-99,steel);
    tube(g,radius*.9,radius*.9,length-99,length-91,blue);
    return g;
  }
  const [d1,a2,d4,d6]=setup.arm;
  tube(scene,154,154,0,18,black);tube(scene,118,98,18,80,white);
  tube(scene,98,98,80,98,dark);tube(scene,98,98,98,107,blue);
  tube(scene,96,85,107,d1,white);
  const shoulder=hub(96),elbow=hub(82),wrist=hub(62),upper=link(a2,69),lower=link(d4,58);
  const end=group(moving);
  tube(end,56,46,0,d6-30,white);tube(end,46,46,d6-30,d6-15,blue);
  tube(end,46,46,d6-15,d6,black);tube(end,38,38,d6,d6+68,steel);
  const spindle=group(assembly);
  tube(spindle,1,5,0,28,gold);tube(spindle,10,19,28,47,steel);
  tube(spindle,20,20,47,68,black);tube(spindle,31,34,68,165,dark);
  tube(spindle,33,33,78,87,gold);tube(spindle,36,36,142,171,steel);
  tube(spindle,35,35,171,203,dark);
  const tip=new T.Mesh(new T.SphereGeometry(6,16,12),new T.MeshBasicMaterial({color:gold,depthTest:false}));
  tip.renderOrder=5;spindle.add(tip);
  const grid=new T.GridHelper(3100,31,0x597389,0x3f5367);
  grid.rotation.x=Math.PI/2;grid.material.transparent=true;grid.material.opacity=.48;scene.add(grid);
  const light=new T.DirectionalLight(0xfffaf0,1.08);light.position.set(-600,-580,1700);
  const fill=new T.DirectionalLight(0xa6c8ff,.60);fill.position.set(600,1500,1000);
  scene.add(new T.HemisphereLight(0xf5faff,0x879dbc,.96),light,fill);
  let board,cfg,span=1750,pending;
  function draw(){
    if(!board || !host.clientWidth) return;
    const slope=board.material.uniforms.slope.value;
    const eye=camera.position.clone().sub(controls.target).applyQuaternion(fixture.quaternion.clone().invert());
    slope.set(eye.x/Math.max(1,eye.z),eye.y/Math.max(1,eye.z));
    board.material.uniforms.pixel.value=2*camera.top/(camera.zoom*host.clientHeight);
    renderer.render(scene,camera);
  }
  function schedule(){if(!pending)pending=requestAnimationFrame(()=>{pending=0;draw();});}
  function resize(){
    const w=host.clientWidth,h=host.clientHeight;
    if(!w||!h)return;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio||1,2));renderer.setSize(w,h);
    camera.top=Math.max(span,span*.86*h/w)/2;camera.bottom=-camera.top;
    camera.right=camera.top*w/h;camera.left=-camera.right;
    camera.updateProjectionMatrix();schedule();
  }
  function fit(){
    const c=fixture.position.clone();
    const radial=V(c.x,c.y,0).normalize(),side=V(radial.y,-radial.x,0);
    const look=side.multiplyScalar(1.25).addScaledVector(radial,-1.62).add(V(0,0,.62));
    controls.target.set(c.x*.43,c.y*.43,Math.max(610,c.z*.58));
    camera.position.copy(controls.target).addScaledVector(look,1500);
    span=Math.max(1520,c.z+cfg.height*.6+360,Math.hypot(c.x,c.y)+cfg.width+450);
    camera.zoom=1;resize();controls.update();
  }
  function setData(frame,config,stock){
    const reset=!cfg || board.geometry!==stock.geometry;
    cfg=config;
    if(!board) {
      // Both renderers see the same tessellation and carved texture.
      const material=stock.material.clone();
      material.uniforms.field.value=null;
      board=new T.Mesh(stock.geometry,material);
      fixture.add(board);
    }
    board.geometry=stock.geometry;
    for(const k of ["extent","pitch","field","ceiling","heat","relief","lowZ","highZ"])
      board.material.uniforms[k].value=stock.material.uniforms[k].value;
    const [ox,oy]=setup.zero;
    fixture.position.set(cfg.width/2-cfg.originX+ox,cfg.height/2-cfg.originY+oy,0)
      .applyMatrix4(baseR).add(V(...setup.ucs.slice(0,3))).add(offset);
    board.position.copy(stock.position);
    if(reset) fit();
    const pose=frame.pose && materialPose(setup,frame.pose);
    moving.visible=!!pose;
    if(pose){
      const s=V(...pose.shoulder),e=V(...pose.elbow),w=V(...pose.wrist),a=V(...pose.axis);
      const fore=w.clone().sub(e);
      align(shoulder,s,a);align(elbow,e,a);align(upper,s,e.clone().sub(s));align(lower,e,fore);
      const wristAxis=fore.clone().cross(fz);
      align(wrist,w,wristAxis.lengthSq()<1e-8?a:wristAxis);align(end,w,fz);
      align(spindle,V(...pose.flange).add(offset),n);
      tip.material.color.setHex(frame.pose[1]?0x45cfff:0xff773f);
    }
    schedule();
    return !!pose;
  }
  controls.addEventListener("change",schedule);new ResizeObserver(resize).observe(host);
  return {setData,fit,draw,canvas:renderer.domElement};
}
