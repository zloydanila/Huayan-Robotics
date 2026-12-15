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
    // W = (Rz(q1) Ry(q3-q2))^T F. Decompose the spherical wrist as Z-Y-Z.
    const C=Math.cos(q1),S=Math.sin(q1),c=Math.cos(q3-q2),s=Math.sin(q3-q2);
    const row=(x,y,z)=>f[0].map((v,j)=>x*v+y*f[1][j]+z*f[2][j]);
    const W=[row(C*c,S*c,-s),row(-S,C,0),row(C*s,S*s,c)];
    const sin5=Math.hypot(W[0][2],W[1][2]);
    const q4=sin5<1e-9?0:Math.atan2(W[1][2],W[0][2]);
    const q5=Math.atan2(sin5,W[2][2]);
    const q6=sin5<1e-9?Math.atan2(W[1][0],W[0][0]*Math.sign(W[2][2])):Math.atan2(W[2][1],-W[2][0]);
    const q=[q1,q2,q3,q4,q5,q6];
    if(q.some((a,i)=>!valid(a,i)))continue;
    return {flange,wrist,elbow,shoulder:[0,0,d1],axis:[-S,C,0],joints:q.map(v=>v*180/Math.PI)};
  }
  return null;
}
if(typeof module!=="undefined") module.exports=materialPose;

function materialArm(host,setup) {
  const T=THREE,V=(...a)=>new T.Vector3(...a), $=id=>document.getElementById(id);
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true});
  host.appendChild(renderer.domElement);
  const scene=new T.Scene(),camera=new T.OrthographicCamera(-1,1,1,-1,1,16000);
  camera.up.set(0,0,1);
  const controls=new T.OrbitControls(camera,renderer.domElement);
  controls.minZoom=.42;controls.maxZoom=50;controls.screenSpacePanning=true;
  const rig=materialRig(scene,setup);
  const axis=j=>V(...setup.rotation.map(r=>r[j]));
  const gauges=setup.limits[0].map((_,i)=>{
    const g=document.createElement("div");
    g.innerHTML="<span>J"+(i+1)+"</span><b></b><i></i>";
    $("joints").appendChild(g);
    return g;
  });
  const path=new T.BufferGeometry(),pts=new Float32Array(360),rgb=new Float32Array(360);
  path.setAttribute("position",new T.BufferAttribute(pts,3));
  path.setAttribute("color",new T.BufferAttribute(rgb,3));
  const trace=new T.Line(path,new T.LineBasicMaterial({vertexColors:true,transparent:true,opacity:.93,depthTest:false}));
  trace.renderOrder=10;trace.frustumCulled=false;rig.fixture.add(trace);
  $("trail").onclick=()=>{
    trace.visible=!trace.visible;$("trail").setAttribute("aria-pressed",String(trace.visible));
    schedule();
  };
  const dust=new T.BufferGeometry(),grains=new Float32Array(144);
  dust.setAttribute("position",new T.BufferAttribute(grains,3));
  const chips=new T.Points(dust,new T.PointsMaterial({color:0xffcd86,size:2.2,sizeAttenuation:false,transparent:true,opacity:.82}));
  chips.frustumCulled=false;rig.fixture.add(chips);
  function effects(f,config,playing) {
    const {trail,pose}=f,dx=config.originX-config.width/2,dy=config.originY-config.height/2;
    const shift=pose?.[1]?0:.1;
    for(let i=0;i<trail.length;i+=3){
      pts[i]=trail[i]+dx;pts[i+1]=trail[i+1]+dy;pts[i+2]=trail[i+2]+shift;
      const t=1-i/trail.length;
      rgb[i]=pose[1]?.13+.32*t:t;rgb[i+1]=.25+.64*t;rgb[i+2]=pose[1]?1:.1+.36*t;
    }
    path.setDrawRange(0, f.elapsed>=f.duration?0:trail.length/3);
    path.attributes.position.needsUpdate=path.attributes.color.needsUpdate=true;
    chips.visible=!!(playing && pose && !pose[1] && f.speed>0 && f.cutting);
    if(!chips.visible)return;
    // Small local ballistic arcs. Gravity always points down in the robot base.
    const grav=V(0,0,-9810).applyQuaternion(rig.fixture.quaternion.clone().invert());
    for(let j=0;j<grains.length;j+=3){
      const t=(f.elapsed+j*.01983)%.09,a=j*2.39996;
      const p=V(pose[5]+dx,pose[6]+dy,pose[7]).addScaledVector(V(180*Math.cos(a),200*Math.sin(a),130+(j%17)*8),t);
      p.addScaledVector(grav,t*t/2).toArray(grains,j);
    }
    dust.attributes.position.needsUpdate=true;
  }
  let board,cfg,span=1750,pending,mode="robotFit",lastTip,orbitFrame,orbitAt,viewDirection;
  const buttons=["robotFit","toolCam","orbit"];
  function draw(){
    if(!board||!host.clientWidth||!host.clientHeight)return;
    const slope=board.material.uniforms.slope.value;
    const eye=camera.position.clone().sub(controls.target).applyQuaternion(rig.fixture.quaternion.clone().invert());
    slope.set(eye.x/Math.max(1,eye.z),eye.y/Math.max(1,eye.z));
    board.material.uniforms.pixel.value=2*camera.top/(camera.zoom*host.clientHeight*renderer.getPixelRatio());
    renderer.render(scene,camera);
  }
  function schedule(){if(!pending)pending=requestAnimationFrame(()=>{pending=0;draw();});}
  function resize(){
    const w=host.clientWidth,h=host.clientHeight;
    if(!w||!h)return;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio||1,2));renderer.setSize(w,h);
    camera.top=Math.max(span*Math.max(1,(h-145>0?h/(h-145)*.79:1)),span*.94*h/w)/2;camera.bottom=-camera.top;
    camera.right=camera.top*w/h;camera.left=-camera.right;
    camera.updateProjectionMatrix();schedule();
  }
  function cameras(active){
    mode=active;
    $("robotViewport").classList.toggle("closeup",mode==="toolCam");
    for(const id of buttons)$(id).classList.toggle("selected",id===mode);
    cancelAnimationFrame(orbitFrame);
  }
  function orbit(t){
    if(mode!=="orbit")return;
    if(host.clientWidth && !document.hidden){
      const offset=viewDirection.clone().applyAxisAngle(V(0,0,1),(t-orbitAt)*.00019);
      camera.position.copy(controls.target).addScaledVector(offset,2500);
      controls.update();schedule();
    }
    orbitFrame=requestAnimationFrame(orbit);
  }
  function fit(active="robotFit"){
    if(!cfg)return;
    cameras(active);
    const c=rig.fixture.position.clone();
    const radial=V(c.x,c.y,0).normalize(),side=V(-radial.y,radial.x,0);
    viewDirection=side.multiplyScalar(1.34).addScaledVector(radial,-.75).add(V(0,0,.49)).normalize();
    const height=Math.max(1020,c.z+cfg.height*.55+50);
    controls.target.set(c.x*.45,c.y*.46,height*.41);
    span=Math.max(height*1.48, Math.hypot(c.x,c.y)+cfg.width+475);
    if(active==="toolCam"){
      controls.target.copy(rig.spindle.position).addScaledVector(rig.n,30);
      viewDirection=rig.n.clone().multiplyScalar(.76).addScaledVector(axis(0),-1.3).addScaledVector(axis(1),.43).normalize();
      span=156;
    }
    camera.position.copy(controls.target).addScaledVector(viewDirection,2500);
    camera.zoom=1;resize();controls.update();
    if(active==="orbit"){
      orbitAt=performance.now();
      orbitFrame=requestAnimationFrame(orbit);
    }
  }
  for(const id of buttons)$(id).onclick=()=>fit(id);
  controls.addEventListener("start",()=>{if(mode==="orbit")cameras("");});
  function setData(frame,config,stock,playing=false){
    const reset=!cfg || board.geometry!==stock.geometry;
    cfg=config;
    if(!board){
      const material=stock.material.clone();
      board=new T.Mesh(stock.geometry,material);
      rig.fixture.add(board);
    }
    board.geometry=stock.geometry;
    for(const k of ["extent","pitch","field","ceiling","heat","relief","lowZ","highZ"])
      board.material.uniforms[k].value=stock.material.uniforms[k].value;
    board.position.copy(stock.position);
    const p=frame.pose && materialPose(setup,frame.pose);
    if(p){
      const [,,,,,x,y,z]=frame.pose;
      board.material.uniforms.contact.value.set(x+cfg.originX-cfg.width/2,y+cfg.originY-cfg.height/2,
        Math.exp(-Math.max(0,z)/9));
    }else board.material.uniforms.contact.value.z=-1;
    rig.update(p,cfg,frame);
    for(let j=0;j<6;j++){
      const g=gauges[j],q=p?.joints[j]||0,[lo,hi]=setup.limits.map(l=>l[j]);
      g.querySelector("b").textContent=p?q.toFixed(1).replace(".",",")+"°":"—";
      const val=Math.max(-50,Math.min(50,q/(hi-lo)*100));
      g.style.setProperty("--loc",Math.min(50,50+val)+"%");
      g.style.setProperty("--width",Math.abs(val)+"%");
      g.classList.toggle("near",Math.min(hi-q,q-lo)<10);
    }
    if(!p && mode==="toolCam")fit();
    if(reset) fit();
    else if(mode==="toolCam" && lastTip && p){
      const delta=rig.spindle.position.clone().sub(lastTip);
      camera.position.add(delta);controls.target.add(delta);controls.update();
    }
    lastTip=p?rig.spindle.position.clone():null;
    $("toolCam").disabled=!p;
    effects(frame,cfg,playing);
    schedule();
    return !!p;
  }
  controls.addEventListener("change",schedule);new ResizeObserver(resize).observe(host);
  return {setData,fit,draw,bounds:on=>{rig.bounds(on);schedule();},canvas:renderer.domElement,freeze:()=>{chips.visible=false;schedule();}};
}
