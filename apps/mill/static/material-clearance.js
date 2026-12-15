/* Fixture coordinates, mm about the board centre. This is a geometric screen of the
   displayed rig, not a sensor or a controller interlock. Negative means box overlap. */
"use strict";
function millFixture(c,setup,top) {
  const {width:w,height:h,thickness:t}=c;
  const {rotation:r,flange:f,zero,ucs}=setup;
  const objects=[];
  // Exact same constant TCP translation as the visual rig.
  const origin=r.map((row,i)=>ucs[i]+row[0]*(w/2-c.originX+zero[0])+
    row[1]*(h/2-c.originY+zero[1])+68*f[i][2]-186*row[2]);
  const box=(label,x,y,z,a,b,d)=>objects.push([x,y,z,a/2,b/2,d/2,label]);
  box("Заготовка",0,0,(top-t)/2,w,h,t+top);
  box("Плита",0,0,-t-10.75,w+60,h+62,23.5);
  for(const side of [-1,1]){
    const x=side*(w/2+(c.clampOffset??17));
    box("Рейка",x,0,-t,8,h+30,9);
    for(const sy of [-1,1]){
      const y=sy*h*.37;
      box("Прижим",x,y,(7-t)/2,21,25,t+10);
    }
    if(Math.abs(r[2][2])<.25) {
      const bottom=origin[2]/Math.max(.5,Math.abs(r[2][1]))+42,high=h/2+44;
      const sx=side*(w/2-9);
      box("Стойка",sx,(high-bottom)/2,-t-46,40,bottom+high,44);
      box("Стойка",sx,-bottom+9,-t-56,94,19,179);
      if(side===1)box("Стойка",0,-bottom+120,-t-59,w+44,44,32);
    }
  }
  // Spindle-local housing on the right, below the flange. Illustrative exterior.
  const camera=[c.camX??104,c.camY??-94,c.camZ??120,60,24,26,"Ferret"];
  const moving=[
    [0,0,10,c.diameter/2,c.diameter/2,10,"Фреза"],
    [0,0,24,6.6,6.6,4,"Цанга"],[0,0,45,16,16,17,"Цанга"],
    [0,0,142,37,37,82,"Шпиндель"],camera
  ];
  return {origin,objects,moving,camera};
}

// Signed separating-axis margin for two boxes. Positive = lower bound in mm.
function boxGap(x,y,z,a,b,d,o){
  return Math.max(Math.abs(x-o[0])-a-o[3],Math.abs(y-o[1])-b-o[4],Math.abs(z-o[2])-d-o[5]);
}

function millClearance(setup,c,plan,progress=()=>{}){
  const node=typeof module!=="undefined";
  const ik=node?require("./material-arm.js"):materialPose;
  const surface=(node?require("./material-surface.js"):materialSurface)(setup);
  const {objects,moving,origin}=millFixture(c,setup,Math.max(0,surface.hi));
  const {rotation:r,flange:f}=setup;
  const project=p=>{
    const x=p[0]-origin[0],y=p[1]-origin[1],z=p[2]-origin[2];
    return [r[0][0]*x+r[1][0]*y+r[2][0]*z,r[0][1]*x+r[1][1]*y+r[2][1]*z,r[0][2]*x+r[1][2]*y+r[2][2]*z];
  };
  const raw=atob(plan.data);
  if(raw.length!==16*plan.count || !plan.count)throw Error("Неверная длина плана");
  const bytes=new Uint8Array(raw.length);
  for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i);
  const packed=new Int32Array(bytes.buffer);
  const minima=new Map(), profile=new Uint8Array(900);
  let tick=0,line=0,local=Infinity,missing=0,firstMissing=null,overlap=0;
  const labels=["Основание","Плечо","Предплечье","Запястье","Фланец"];
  function record(part,obstacle,gap) {
    local=Math.min(local,gap);
    const prev=minima.get(part);
    if(!prev || gap<prev.gap)minima.set(part,{part,obstacle,gap,tick,line});
  }
  function screen(part,x,y,z,rx,ry,rz) {
    let best=Infinity,obstacle;
    for(const o of objects){
      if(part==="Фреза" && o[6]==="Заготовка")continue;
      const g=boxGap(x,y,z,rx,ry,rz,o);
      if(g<best){best=g;obstacle=o[6];}
    }
    record(part,obstacle,best);
  }
  // Bounding boxes cover the full link between its endpoints at each sampled pose.
  function link(j,a,b,radius){
    screen(labels[j],(a[0]+b[0])/2,(a[1]+b[1])/2,(a[2]+b[2])/2,
      radius+Math.abs(a[0]-b[0])/2,radius+Math.abs(a[1]-b[1])/2,radius+Math.abs(a[2]-b[2])/2);
  }
  const base=project([0,0,0]), shoulder=project([0,0,setup.arm[0]]);
  screen(labels[0],base[0],base[1],base[2],214,214,214);
  link(0,base,shoulder,163);
  const camera=moving[moving.length-1];
  for(const [x,y,z,rx,ry,rz,name] of moving.slice(0,-1)){
    record("Ferret",name,boxGap(x,y,z,rx,ry,rz,camera));
  }
  const fixedGap=local;
  let previous,lastDepth;
  for(tick=0;tick<plan.count;tick++){
    if(tick%50000===0)progress(tick/plan.count);
    local=fixedGap;
    const i=tick*4,x=packed[i+1]/1e4,y=packed[i+2]/1e4,z=packed[i+3]/1e4;
    line=packed[i]>>>1;
    const pos=[x+c.originX-c.width/2,y+c.originY-c.height/2,z];
    // The box encloses the swept tool between consecutive samples, including rapids.
    const delta=pos.map((v,k)=>(previous?v-previous[k]:0)/2);
    for(const [a,b,d,rx,ry,rz,name] of moving){
      screen(name,pos[0]+a-delta[0],pos[1]+b-delta[1],z+d-delta[2],
        rx+Math.abs(delta[0]),ry+Math.abs(delta[1]),rz+Math.abs(delta[2]));
      const up=r[2];
      record(name,"Пол",origin[2]+42.5+(pos[0]+a)*up[0]+(pos[1]+b)*up[1]+(z+d)*up[2]
        -rx*Math.abs(up[0])-ry*Math.abs(up[1])-rz*Math.abs(up[2]));
    }
    // A cutting move may enter the stock. A lateral rapid below the surface
    // or a descending rapid into it is a separate hazard, including approach line 0.
    const measured=Math.abs(pos[0])<=c.width/2 && Math.abs(pos[1])<=c.height/2 && surface.inside(x,y);
    const depth=measured?surface.height(x,y)-z:null;
    if(previous && (packed[i]&1) && (depth!=null || lastDepth!=null)){
      const side=Math.hypot(delta[0],delta[1])*2>.0004;
      const penetration=Math.max(depth??0,lastDepth??0);
      if(penetration>.0001 && (side || (depth??0)>(lastDepth??0)+.0001))
        record("Холостой ход","Заготовка",-penetration);
    }
    previous=pos;lastDepth=depth;
    const arm=ik(setup,[line,0,0,0,0,x,y,z]);
    if(!arm){
      if(!firstMissing)firstMissing={tick,line};
      missing++;
    }else{
      const e=project(arm.elbow),w=project(arm.wrist);
      const flange=project(arm.flange),end=project(arm.flange.map((v,k)=>v+65*f[k][2]));
      // Ground in base coordinates. Static base and its built-in foot are excluded.
      record("Плечо","Пол",Math.min(setup.arm[0],arm.elbow[2])+42.5-125);
      record("Предплечье","Пол",Math.min(arm.elbow[2],arm.wrist[2])+42.5-125);
      record("Запястье","Пол",Math.min(arm.wrist[2],arm.flange[2])+42.5-94);
      record("Фланец","Пол",Math.min(arm.flange[2],arm.flange[2]+65*f[2][2])+42.5-53);
      link(1,shoulder,e,125);
      link(2,e,w,125);
      link(3,w,flange,94);
      link(4,flange,end,53);
      // Check non-adjacent hardware against the proximal link. Adjacent joints,
      // cable and mounts are not collision pairs.
      const centre=shoulder.map((v,k)=>(e[k]+v)/2);
      const ext=shoulder.map((v,k)=>Math.abs(e[k]-v)/2+125);
      for(const m of moving) {
        const g=boxGap(centre[0]-pos[0],centre[1]-pos[1],centre[2]-z,ext[0],ext[1],ext[2],m);
        record("Плечо",m[6],g);
        const b=boxGap(base[0]-pos[0],base[1]-pos[1],base[2]-z,214,214,214,m);
        record("Основание",m[6],b);
      }
    }
    const bin=Math.floor(tick*profile.length/plan.count);
    if(local<=0)overlap++;
    profile[bin]=Math.max(profile[bin],!arm||local<=0?255:Math.round(235*Math.max(0,1-local/20)));
  }
  const rows=[...minima.values()].sort((a,b)=>a.gap-b.gap);
  return {rows,missing,firstMissing,overlap,profile,total:plan.count};
}

if(typeof module!=="undefined")module.exports={millClearance,millFixture,boxGap};
if(typeof WorkerGlobalScope!=="undefined" && self instanceof WorkerGlobalScope) {
  if(typeof materialPose==="undefined")importScripts("material-arm.js?v=4","material-surface.js?v=3");
  self.onmessage=({data:{setup,cfg,plan}})=>{
    try{postMessage(millClearance(setup,cfg,plan,p=>postMessage({progress:p})));}
    catch(e){postMessage({error:e.message});}
  };
}
