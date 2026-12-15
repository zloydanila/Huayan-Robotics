/* Local geometry, millimetres. All links pivot on the same centres used by the IK model.
   Housings, mounting plate, wiring and spindle envelope are illustrative. */
"use strict";
function materialRig(scene,setup) {
  const T=THREE,V=(...a)=>new T.Vector3(...a),Z=V(0,0,1),tau=Math.PI*2;
  const axis=(mat,j)=>V(...mat.map(row=>row[j]));
  const n=axis(setup.rotation,2),fz=axis(setup.flange,2);
  const baseR=new T.Matrix4().makeBasis(axis(setup.rotation,0),axis(setup.rotation,1),n);
  const offset=fz.clone().multiplyScalar(68).addScaledVector(n,-186);
  const [d1,a2,d4,d6]=setup.arm;
  const group=(parent=scene)=>{const g=new T.Group();parent.add(g);return g;};
  const frame=group(),arm=group(),fixture=group();
  fixture.setRotationFromMatrix(baseR);
  // Broad studio panels reflected in powder-coated shells and machined rings.
  function finish(rgb,gloss=.1,metal=.12){
    const c=V(rgb>>16,(rgb>>8)&255,rgb&255).multiplyScalar(1/255);
    return new T.ShaderMaterial({
      uniforms:{albedo:{value:c},gloss:{value:gloss},metal:{value:metal}},
      vertexShader:`
        varying vec3 vN;varying vec3 worldN;varying vec3 p;
        void main(){
          vN=normalMatrix*normal;
          worldN=mat3(modelMatrix)*normal;
          p=(modelMatrix*vec4(position,1.)).xyz;
          gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
        }`,
      fragmentShader:`
        varying vec3 vN;varying vec3 worldN;varying vec3 p;
        uniform vec3 albedo;uniform float gloss,metal;
        void main(){
          vec3 n=normalize(vN),w=normalize(worldN),r=reflect(vec3(0.,0.,-1.),n);
          vec3 key=normalize(vec3(-.53,.81,.62));
          float diffuse=.57+.39*dot(n,key)+.18*max(0.,w.z);
          float panel=pow(max(0.,dot(r,normalize(vec3(-.42,.45,.86)))),9.);
          float strip=pow(max(0.,dot(normalize(r.xz),normalize(vec2(-.52,.9)))),52.)*smoothstep(-.85,.1,r.y);
          float rim=pow(1.-clamp(n.z,0.,1.),2.);
          vec3 col=albedo*max(.24,diffuse)*vec3(.97,.995,1.04);
          col+=vec3(.86,.95,1.)*(panel*.46+strip*.72)*gloss;
          col+=vec3(.30,.58,.72)*gloss*pow(max(0.,dot(r,normalize(vec3(.8,.3,-.6)))),12.);
          col+=vec3(.46,.79,.96)*(.22+.46*gloss)*smoothstep(.72,.99,n.x);
          col+=vec3(.62,.85,.98)*rim*(.25+.46*metal);
          col+=vec3(1.,.68,.37)*pow(max(0.,dot(r,normalize(vec3(.8,-.4,.15)))),10.)*.24*metal;
          col*=.77+.23*smoothstep(-18.,45.,p.z);
          gl_FragColor=vec4(col,1.);
        }`
    });
  }
  const porcelain=finish(0xf4f8fa,.29),al=finish(0x8996a3,.71,.9),nickel=finish(0xb9c6d1,.82,.9);
  const slate=finish(0x384554,.32,.5),carbon=finish(0x202c38,.21),rubber=finish(0x101822,.08);
  const green=finish(0x009b94,.35,.45),gold=finish(0xf6ac54,.55,.72);
  const led=new T.MeshBasicMaterial({color:0x63ffe1}),ink=new T.MeshBasicMaterial({color:0x0b141a});
  function mesh(parent,geo,mat){const o=new T.Mesh(geo,mat);parent.add(o);return o;}
  function plate(parent,dim,pos,mat){
    const o=mesh(parent,new T.BoxGeometry(...dim),mat);
    o.position.set(...pos);return o;
  }
  // Turned parts with rounded shoulders. All profiles use the local Z axis.
  function turned(parent,profile,mat,steps=48) {
    const shape=profile.map(([z,r])=>new T.Vector2(r,z));
    const o=mesh(parent,new T.LatheGeometry(shape,steps),mat);
    o.rotation.x=Math.PI/2;
    return o;
  }
  function ring(parent,r,lo,hi,mat,fillet=0) {
    const b=Math.min(fillet,r*.45,(hi-lo)/2);
    return turned(parent,b?
      [[lo,0],[lo,r-b],[lo+.3*b,r-.3*b],[lo+b,r],[hi-b,r],[hi-.3*b,r-.3*b],[hi,r-b],[hi,0]]:
      [[lo,0],[lo,r],[hi,r],[hi,0]],mat);
  }
  function screws(parent,n,rad,z,size,mat=al) {
    for(const [r,h,off,m,edges] of [[size,size*.6,0,mat,16],[size*.54,.3,size*.33,ink,6]]){
      const o=new T.InstancedMesh(new T.CylinderGeometry(r,r,h,edges),m,n);
      for(let j=0;j<n;j++){
        const a=tau*(j+.5)/n;
        o.setMatrixAt(j,new T.Matrix4().makeRotationX(Math.PI/2).setPosition(rad*Math.cos(a),rad*Math.sin(a),z+off));
      }
      parent.add(o);
    }
  }
  function label(parent,text,width,height,pos,color="#c3d6e0"){
    const c=document.createElement("canvas");c.width=512;c.height=128;
    const ctx=c.getContext("2d");ctx.font="bold 80px Arial";ctx.textAlign="center";ctx.textBaseline="middle";
    ctx.fillStyle=color;ctx.fillText(text,256,66,484);
    const map=new T.CanvasTexture(c);map.anisotropy=4;
    const decal=mesh(parent,new T.PlaneGeometry(width,height),new T.MeshBasicMaterial({map,transparent:true,depthWrite:false}));
    decal.position.set(...pos);
    return decal;
  }
  function align(o,from,to,up){
    const w=to.clone().normalize();
    const u=up.clone().cross(w);
    if(u.lengthSq()<1e-8) u.crossVectors(Math.abs(w.x)>.8?V(0,1,0):V(1,0,0),w);
    u.normalize();
    o.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(u,w.clone().cross(u),w));
    o.position.copy(from);
  }
  function joint(radius) {
    const g=group(arm),r=radius;
    ring(g,r,-r*.78,r*.78,porcelain,18);
    for(const side of [0,Math.PI]){
      const sideG=group(g);sideG.rotation.y=side;
      ring(sideG,r*.97,r*.62,r*.76,al,3);
      ring(sideG,r*.97,r*.74,r*.80,rubber,1);
      ring(sideG,r*.94,r*.79,r*.89,green,3);
      ring(sideG,r*.92,r*.88,r*.91,led);
      ring(sideG,r*.92,r*.90,r*.965,carbon,2);
      ring(sideG,r*.84,r*.96,r*.98,slate);
      ring(sideG,r*.63,r*.979,r*.992,al);
      ring(sideG,r*.60,r*.99,r*1.03,carbon,3);
      ring(sideG,r*.44,r*1.026,r*1.034,rubber);
      screws(sideG,8,r*.74,r*.985,r*.045,nickel);
      for(let j=0;j<3;j++){
        const slash=plate(sideG,[r*.075,r*(.38-j*.065),1],[r*(j-1)*.14,0,r*1.04],j===2?led:nickel);
        slash.rotation.z=-.42;
      }
    }
    return g;
  }
  function link(L,r,upper) {
    const g=group(arm);
    turned(g,[[16,0],[16,r*.86],[89,r*1.04],[103,r*1.04],[129,r*.99],[155,r*.92],
       [L-162,r*.8],[L-132,r*.82],[L-108,r*.91],[L-65,r*.93],[L-28,r*.83],[L-28,0]],porcelain);
    ring(g,r*1.06,82,96,carbon,3);
    ring(g,r*1.055,96,107,green,3);
    ring(g,r*1.04,107,110,nickel);
    ring(g,r*.968,L-98,L-80,al,4);
    ring(g,r*.962,L-91,L-83,carbon,2);
    if(!upper){
      ring(g,r*.944,L-133,L-98,carbon,5);
      ring(g,r*.945,L-134,L-127,green,2);
      ring(g,r*.96,L-102,L-99,led);
      const mark=group(g);
      mark.position.set(0,r*.878,L*.48);mark.rotation.y=Math.PI/2;mark.rotation.x=-Math.PI/2;
      mark.rotation.order="YXZ";
      label(mark,"E L F I N",157,40,[0,0,2],"#29394a");
    }else{
      const cover=group(g);cover.position.set(0,r*.86,L*.49);
      plate(cover,[27,8,158],[0,0,0],nickel);
      plate(cover,[20,9,142],[0,0,1],carbon);
      for(let j=-2;j<3;j++)plate(cover,[13,1.5,2],[0,5,j*9+28],j===2?led:al);
    }
    return g;
  }
  ring(frame,208,-42,-5,carbon,8);ring(frame,199,-5,0,slate,2);
  ring(frame,163,0,19,al,4);screws(frame,12,143,20,7);
  ring(frame,116,19,54,carbon,6);ring(frame,114,52,65,green,3);ring(frame,114,64,68,led);
  ring(frame,111,68,124,porcelain,10);ring(frame,112,118,134,al,4);
  ring(frame,111,133,145,carbon,2);ring(frame,109,145,150,green);
  ring(frame,105,149,d1-18,porcelain,18);
  const shoulder=joint(104),elbow=joint(86),wrist=joint(63),upper=link(a2,78,true),lower=link(d4,64,false);
  const end=group(arm);
  ring(end,51,0,97,porcelain,10);ring(end,50,91,99,al);
  ring(end,49,99,111,green,4);ring(end,48,111,124,carbon,3);
  ring(end,49,124,154,porcelain,6);ring(end,47,154,d6,carbon,3);
  ring(end,46,d6,d6+9,nickel,2);ring(end,36,d6+9,d6+56,slate,3);
  ring(end,46,d6+44,d6+63,al,3);screws(end,8,39,d6+63,3);
  const spindle=group(arm);
  const chuck=group(spindle);
  ring(chuck,6.5,21,31,al,2);
  ring(chuck,6.3,20,22,carbon,.4);
  for(let i=0;i<8;i++){
    const slot=group(chuck);slot.rotation.z=tau*i/8;
    plate(slot,[.72,1.4,8],[0,6.25,25.5],rubber);
    plate(slot,[.6,4,.5],[0,4.35,20],rubber);
  }
  turned(chuck,[[28,6],[32,13],[37,13],[38,16],[48,16],[49,12],[49,0]],nickel,12);
  ring(spindle,13,48,62,carbon,2);
  ring(spindle,26,60,67,slate,3);ring(spindle,28,66,71,gold,2);
  ring(spindle,31,71,172,al,6);
  ring(spindle,32,84,133,carbon,2);
  for(let i=0;i<20;i++) {
    const a=group(spindle);a.rotation.z=i*tau/20;plate(a,[3,3,41],[30.9,0,109],slate);
  }
  ring(spindle,33,133,138,gold,1);
  ring(spindle,35,142,163,slate,6);ring(spindle,36,157,160,green);
  ring(spindle,34,163,212,carbon,4);ring(spindle,37,207,218,slate,2);
  ring(spindle,23,218,224,al,2);
  let cutter, bitKey="";
  const flutes=group(chuck);
  function tool(c){
    const key=[c.kind,c.diameter,c.angle,c.tip].join();
    if(key===bitKey)return;
    if(cutter){
      chuck.remove(cutter);cutter.geometry.dispose();
      flutes.children.forEach(o=>o.geometry.dispose());flutes.clear();
    }
    bitKey=key;
    const r=c.diameter/2;
    let shape=[[0,0],[0,r]];
    if(c.kind==="ball")shape=Array.from({length:17},(_,j)=>[r*(1-Math.cos(j*tau/64)),r*Math.sin(j*tau/64)]);
    if(c.kind==="v")shape=[[0,0],[0,c.tip/2],[(r-c.tip/2)/Math.tan(c.angle*tau/720),r]];
    shape.push([Math.max(28,shape[shape.length-1][0]),r]);
    cutter=turned(chuck,shape,gold);
    const z0=shape.at(-2)[0];
    if(z0<19){
      for(const sign of [-1,1]){
        const curve=new T.CatmullRomCurve3(Array.from({length:25},(_,j)=>{
          const a=j*.26;
          return V(r*sign*Math.cos(a),r*sign*Math.sin(a),z0+(19-z0)*j/24);
        }));
        mesh(flutes,new T.TubeGeometry(curve,48,.09*Math.min(3,r),6,false),slate);
      }
    }
  }
  // Flexible lead, attached to a forearm collar and to the back of the spindle.
  const cable=mesh(arm,new T.BufferGeometry(),rubber);
  const cradle=group(fixture);
  const ferret=group(spindle);
  plate(ferret,[120,46,46],[0,0,1],slate);
  plate(ferret,[119,43,4],[0,0,-23],ink);
  for(const x of [-38,0,38]){
    const lens=group(ferret);lens.position.x=x;
    ring(lens,13,-25,-23,al);ring(lens,11,-25.5,-25,ink);ring(lens,7,-26,-25.5,green);
  }
  plate(ferret,[55,4,4],[0,22,6],green);
  const bracket=mesh(spindle,new T.CylinderGeometry(6,6,1,12),nickel);
  const borders=[group(fixture),group(spindle)];
  const lines=[0xffbd63,0x71fadd].map(color=>new T.LineBasicMaterial({color,transparent:true,opacity:.76,depthTest:false}));
  borders.forEach(b=>b.visible=false);
  function bounds(active){borders.forEach(b=>b.visible=active);}
  let mount="";
  function place(c) {
    const [ox,oy]=setup.zero;
    fixture.position.set(c.width/2-c.originX+ox,c.height/2-c.originY+oy,0)
      .applyMatrix4(baseR).add(V(...setup.ucs.slice(0,3))).add(offset);
    const key=[c.width,c.height,c.thickness,c.originX,c.originY,c.clampOffset,c.camX,c.camY,c.camZ,c.diameter].join();
    if(mount===key)return;
    mount=key;
    const rig=millFixture(c,setup,Math.max(0,materialSurface(setup).hi));
    ferret.position.set(...rig.camera.slice(0,3));
    const back=ferret.position.clone().add(V(0,0,20)),stub=V(0,0,162);
    bracket.position.lerpVectors(stub,back,.5);
    bracket.scale.y=stub.distanceTo(back);
    bracket.quaternion.setFromUnitVectors(V(0,1,0),back.sub(stub).normalize());
    [rig.objects,rig.moving].forEach((list,k)=>{
      const group=borders[k];group.children.forEach(b=>b.geometry.dispose());group.clear();
      for(const [x,y,z,rx,ry,rz] of list){
        const g=new T.BoxGeometry(2*rx,2*ry,2*rz);
        const outline=new T.LineSegments(new T.EdgesGeometry(g),lines[k]);
        g.dispose();outline.position.set(x,y,z);outline.renderOrder=10;group.add(outline);
      }
    });
    cradle.traverse(o=>{if(o.geometry)o.geometry.dispose();});
    cradle.clear();
    const w=c.width,h=c.height,t=c.thickness;
    plate(cradle,[w+60,h+62,21],[0,0,-t-12],slate);
    plate(cradle,[w+47,h+47,5],[0,0,-t-2.5],al);
    plate(cradle,[w+16,h+16,4],[0,0,-t-1],carbon);
    for(const side of [-1,1]){
      const x=side*(w/2+(c.clampOffset??17));
      plate(cradle,[8,h+30,9],[x,0,-t],carbon);
      for(const sy of [-1,1]){
        const clamp=group(cradle);
        clamp.position.set(x,sy*h*.37,-t);
        plate(clamp,[21,25,t+3],[0,0,t*.5],slate);
        plate(clamp,[20,21,4],[0,0,t+3],green);
        ring(clamp,6,t+4,t+8,nickel,1);
        ring(clamp,3,t+8,t+8.5,rubber);
      }
    }
    if(Math.abs(n.z)<.25){
      const bottom=fixture.position.z/Math.max(.5,Math.abs(setup.rotation[2][1]))+42;
      for(const side of [-1,1]){
        const x=side*(w/2-9),top=h/2+40;
        plate(cradle,[36,bottom+top,38],[x,(top-bottom)/2,-t-46],slate);
        for(const shift of [-12,0,12])plate(cradle,[3,bottom+top,3],[x+shift,(top-bottom)/2,-t-26],al);
        plate(cradle,[40,7,43],[x,top,-t-46],rubber);
        plate(cradle,[94,19,179],[x,-bottom+9,-t-56],carbon);
      }
      plate(cradle,[w+44,44,32],[0,-bottom+120,-t-59],slate);
    }
  }
  function update(p,c,frame){
    chuck.rotation.z=frame.elapsed*11;
    arm.visible=!!p;place(c);tool(c);
    if(!p)return;
    const s=V(...p.shoulder),e=V(...p.elbow),w=V(...p.wrist),a=V(...p.axis);
    const fore=w.clone().sub(e).normalize(),u=e.clone().sub(s).normalize();
    align(shoulder,s,a,u);align(elbow,e,a,fore);align(upper,s,u,a);align(lower,e,fore,a);
    const wa=fore.clone().cross(fz);
    align(wrist,w,wa.lengthSq()<1e-8?a:wa,fore);
    align(end,w,fz,axis(setup.flange,1));
    align(spindle,V(...p.flange).add(offset),n,axis(setup.rotation,1));
    const start=e.clone().addScaledVector(fore,d4-126).addScaledVector(a,44);
    const tail=spindle.position.clone().addScaledVector(n,223);
    const mid=start.clone().lerp(tail,.5).addScaledVector(a,52).addScaledVector(Z,117);
    const curve=new T.CatmullRomCurve3([start,start.clone().lerp(mid,.45).addScaledVector(Z,18),mid,
      tail.clone().addScaledVector(n,45).addScaledVector(Z,53),tail.clone().addScaledVector(n,24),tail]);
    cable.geometry.dispose();
    cable.geometry=new T.TubeGeometry(curve,32,5,8,false);
  }
  // Ground plane with a fine, fading millimetre grid and contact shading.
  const floor=mesh(frame,new T.PlaneGeometry(7200,7200),new T.ShaderMaterial({
    transparent:true,depthWrite:false,
    vertexShader:`varying vec2 p;void main(){p=position.xy;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}`,
    fragmentShader:`varying vec2 p;
      float grid(vec2 q){
        vec2 g=abs(fract(q-.5)-.5)/max(fwidth(q),vec2(.0001));return 1.-min(min(g.x,g.y),1.);
      }
      void main(){
        float d=length(p);
        float ring=1.-smoothstep(.0,2.*fwidth(d),abs(d-338.));
        vec3 col=vec3(.086,.125,.16)+vec3(.078,.114,.132)*exp(-d*d/1450000.);
        col+=vec3(.22,.32,.42)*(.30*grid(p/100.)+.11*grid(p/500.));
        col=mix(col,vec3(.21,.56,.58),ring*.55);
        col*=.38+.62*smoothstep(165.,347.,d);
        col*=1.-.33*exp(-dot((p-vec2(208.,25.))*vec2(.52,1.),(p-vec2(208.,25.))*vec2(.52,1.))/18200.);
        gl_FragColor=vec4(col,1.-smoothstep(600.,2150.,length(p-vec2(370.,120.))));
      }`,extensions:{derivatives:true}}));
  floor.position.z=-42.5;floor.renderOrder=-2;
  return {update,bounds,fixture,spindle,arm,n};
}
