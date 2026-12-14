"use strict";
(()=>{
  const $=id=>document.getElementById(id);
  const fmt=(n,d=2)=>Number(n).toLocaleString("ru-RU",{maximumFractionDigits:d});
  const time=t=>Math.floor(t/60)+":"+String(Math.floor(t%60)).padStart(2,"0");
  const decode=s=>new Int16Array(Uint8Array.from(atob(s),x=>x.charCodeAt(0)).buffer);
  const press=(el,on)=>el.setAttribute("aria-pressed",String(on));
  const canvas=$("wall"),ctx=canvas.getContext("2d");
  const buffer=document.createElement("canvas"),map=buffer.getContext("2d");
  const actions={apply:"Нанесение",travel:"Переезд руки",prime:"Заполнение сопла",
    move:"Перестановка",lock:"Фиксация",flow:"Растекание",blade:"Правило"};
  let d,truth,target,final,laid,frame,buttons,viewer,three=true,mode="laid",t=0,idx=0;
  let playing=false,last=0,raf,request;
  try{
    viewer=new WholeScene($("scene"),$("probe"));viewer.init(canvas);
  }catch(e){
    console.warn(e);viewer=null;three=false;$("robot").disabled=true;$("robot").textContent="3D недоступно";
  }
  function ramp(colors){
    const rgb=colors.map(c=>c.match(/../g).map(h=>parseInt(h,16)));
    return Uint32Array.from({length:1025},(_,i)=>{
      const f=i/256,j=Math.min(3,Math.floor(f));
      const [r,g,b]=rgb[j].map((v,k)=>Math.round(v+(rgb[j+1][k]-v)*(f-j)));
      return r|(g<<8)|(b<<16)|(255<<24);
    });
  }
  const dose=ramp(["1a2b3c","2154ab","31bed9","5ce9b8","ffdb76"]);
  const diff=ramp(["ff6158","ffc06a","4de0b0","38aff6","4653d8"]);
  function material(s,step,frac){
    const {w,h,nx}=d;
    for(let y=0;y<h;y++)for(let x=0;x<w;x++){
      const i=(s.y+y)*nx+s.x+x,j=y*w+x;
      if(truth[i]===-32768)continue;
      if(step==="flow")laid[i]=(s.wet[j]+(s.settled[j]-s.wet[j])*frac)/100;
      else if(step==="blade"&&y>=frac*h)laid[i]=s.settled[j]/100;
      else laid[i]=final[i]/100;
    }
  }
  function draw(at){
    if(!d)return;
    t=Math.min(d.duration,Math.max(0,at));
    const {events,stops,nx,ny,w,h,cell}=d;
    const done=t>=d.duration;
    idx=stops.findLastIndex(s=>s.start<=t);
    const s=stops[idx],prev=stops[Math.max(0,idx-1)];
    const j=Math.min(s.last-1,locate(events,t+.0000001));
    const e=events[j],step=e[6],begin=j?events[j-1][0]:0;
    const f=Math.min(1,Math.max(0,(t-begin)/(e[0]-begin)));
    const shift=step==="move"?f:1;
    const sx=prev.x+(s.x-prev.x)*shift, sy=prev.y+(s.y-prev.y)*shift;
    laid.fill(0);
    for(let k=0;k<idx;k++)material(stops[k],"done",1);
    if(step==="flow"||step==="blade"||done)material(s,done?"done":step,f);
    else for(let r=s.first;r<=j;r++){
      const [,x,y,X,Y,mm]=events[r];
      if(!mm)continue;
      const end=r===j?x+(X-x)*f:X;
      for(let u=Math.min(x,X);u<Math.max(x,X);u++){
        const span=Math.max(0,Math.min(u+1,Math.max(x,end))-Math.max(u,Math.min(x,end)));
        for(let v=y;v<Y;v++)laid[(s.y+v)*nx+s.x+u]=mm*span*(1-.105*Math.cos(2*Math.PI*(v-y+.5)/(Y-y)));
      }
    }
    const pixels=new Uint32Array(frame.data.buffer);
    let sum=0;
    for(let i=0;i<laid.length;i++){
      if(truth[i]===-32768){pixels[i]=0;continue;}
      sum+=laid[i];
      if(mode==="positions"){
        const c=Math.floor((i%nx)/w)+Math.floor(i/nx/h);
        pixels[i]=laid[i]>.01?0xff82702b:c%2?0xff674633:0xff563827;
      }else if(mode==="left"){
        const v=d.plane-truth[i]/100-laid[i];
        pixels[i]=diff[Math.max(0,Math.min(1024,Math.round((v+1)*512)))];
      }else{
        const v=mode==="target"?target[i]/100:laid[i];
        pixels[i]=dose[Math.min(1024,Math.max(0,Math.round(v*64)))];
      }
    }
    map.putImageData(frame,0,0);
    ctx.clearRect(0,0,canvas.width,canvas.height);
    ctx.save();ctx.translate(0,canvas.height);ctx.scale(2,-2);ctx.drawImage(buffer,0,0);
    if(mode==="positions"||!done){
      for(const [k,p] of stops.entries()){
        if(mode!=="positions"&&k!==idx)continue;
        ctx.strokeStyle=k===idx?"#fff1a6":"#b3cadf77";ctx.lineWidth=k===idx?2.5:1;
        ctx.strokeRect(p.x+1,p.y+1,w-2,h-2);
        if(mode==="positions"){
          ctx.save();ctx.translate(p.x+18,p.y+17);ctx.scale(1,-1);
          ctx.fillStyle="#101b29";ctx.beginPath();ctx.arc(0,0,12,0,Math.PI*2);ctx.fill();
          ctx.font="bold 13px sans-serif";ctx.textAlign="center";ctx.fillStyle="#fff";ctx.fillText(k+1,0,4);ctx.restore();
        }
      }
    }
    if(!done&&step==="blade"){
      ctx.fillStyle="#e0e9f1";ctx.fillRect(s.x,s.y+h*f-2,w,4);
    }
    if(!done&&step==="apply"){
      ctx.fillStyle="white";ctx.fillRect(s.x+e[1]+(e[3]-e[1])*f-1,s.y+e[2],2,e[4]-e[2]);
    }
    for(const [a,b,c,h] of d.openings)ctx.clearRect(a,b,c-a,h-b);
    ctx.restore();
    if(three){
      viewer.place((sx+w/2-nx/2)*cell,(sy+h/2)*cell-240);
      viewer.show(d,t,step==="apply"&&!done,false,42,truth,laid);
    }
    buttons.forEach((b,k)=>{press(b,idx===k);b.classList.toggle("finished",k<idx||done);});
    $("station").textContent="Позиция "+(idx+1)+" · итог "+fmt(s.litres)+" л · в допуске "+fmt(s.within)+"%";
    $("stage").textContent=done?"Готово":actions[step]+" · "+(idx+1)+" / "+stops.length;
    $("clock").textContent=time(t)+" / "+time(d.duration);
    $("volume").textContent="На стене "+fmt(sum*cell*cell/1e6)+" л";
    $("timeline").value=t;
    $("next").disabled=idx===stops.length-1;
  }
  function stop(){
    playing=false;cancelAnimationFrame(raf);$("play").textContent="▶ Пуск";
  }
  function tick(now){
    if(!playing)return;
    if(now-last>32){
      draw(t+Math.min(.3,(now-last)/1000)*Number($("rate").value));last=now;
      if(t>=d.duration)stop();
    }
    if(playing)raf=requestAnimationFrame(tick);
  }
  function seek(t){stop();draw(t);}
  $("play").onclick=()=>{
    if(!d)return;
    if(playing){stop();return;}
    if(t>=d.duration){mode="laid";choose();draw(0);}
    playing=true;last=performance.now();$("play").textContent="Ⅱ Пауза";
    raf=requestAnimationFrame(tick);
  };
  $("next").onclick=()=>d&&seek(d.stops[idx+1]?.start??d.duration);
  $("timeline").oninput=e=>seek(Number(e.target.value));
  $("reset").onclick=()=>seek(0);
  $("finish").onclick=()=>{if(d){mode="left";choose();seek(d.duration);}};
  document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
  function choose(){
    document.querySelectorAll("[data-mode]").forEach(b=>press(b,b.dataset.mode===mode));
    const left=mode==="left",pos=mode==="positions";
    $("min").textContent=pos?"Участки работы":left?"Избыток ≥1 мм":"0 мм";
    $("max").textContent=pos?"Нанесено":left?"Недобор ≥1 мм":"16 мм";
    $("gradient").style.background=pos?"linear-gradient(90deg,#334667,#2b7082)":left?
      "linear-gradient(90deg,#ff6158,#ffc06a,#4de0b0,#38aff6,#4653d8)":
      "linear-gradient(90deg,#1a2b3c,#2154ab,#31bed9,#5ce9b8,#ffdb76)";
  }
  document.querySelectorAll("[data-mode]").forEach(b=>b.onclick=()=>{mode=b.dataset.mode;choose();draw(t);});
  function display(on){
    three=on&&!!viewer;
    $("wall").hidden=three;$("scene").hidden=$("home").hidden=!three;
    $("probe").hidden=true;press($("robot"),three);press($("flat"),!three);
    if(three)viewer.fit();draw(t);
  }
  $("robot").onclick=()=>display(true);
  $("flat").onclick=()=>display(false);
  $("home").onclick=()=>viewer.home();
  function point(e){
    const r=canvas.getBoundingClientRect();
    const x=Math.floor(d.nx*(e.clientX-r.left)/r.width),y=d.ny-1-Math.floor(d.ny*(e.clientY-r.top)/r.height);
    return {x,y,i:y*d.nx+x};
  }
  canvas.onclick=e=>{
    if(!d)return;
    const {x,y,i}=point(e);
    const p=d.stops.find(s=>x>=s.x&&x<s.x+d.w&&y>=s.y&&y<s.y+d.h);
    if(p&&truth[i]!==-32768)seek(p.start);
  };
  canvas.onpointermove=e=>{
    if(!d)return;
    const {i}=point(e),tip=$("probe"),box=$("map").getBoundingClientRect();
    tip.hidden=false;
    tip.textContent=truth[i]===-32768?"Проём":"План "+fmt(target[i]/100)+" мм\nСлой "+fmt(laid[i])+" мм\nОстаток "+fmt(d.plane-truth[i]/100-laid[i])+" мм";
    tip.style.left=Math.max(0,Math.min(box.width-160,e.clientX-box.left+12))+"px";
    tip.style.top=Math.max(0,e.clientY-box.top-75)+"px";
  };
  canvas.onpointerleave=()=>{$("probe").hidden=true;};
  async function load(){
    stop();request?.abort();
    const controller=request=new AbortController(),msg=$("loading");
    msg.hidden=false;msg.textContent="Строю маршрут по стене…";
    const form=new FormData($("params"));
    form.set("rule",String($("rule").checked));
    $("seams").disabled=!$("rule").checked;
    form.set("seams",String($("seams").checked&&$("rule").checked));
    try{
      const response=await fetch("/rawshan/api/plaster-sim/whole?"+new URLSearchParams(form),{signal:controller.signal});
      if(!response.ok)throw Error();
      const result=await response.json();
      if(controller!==request)return;
      const fraction=d?t/d.duration:.39;
      d=result;
      truth=decode(d.truth);target=decode(d.target);final=decode(d.final);
      laid=new Float32Array(truth.length);
      buffer.width=d.nx;buffer.height=d.ny;frame=map.createImageData(d.nx,d.ny);
      $("timeline").max=d.duration;
      $("route").replaceChildren();
      buttons=d.stops.map((s,k)=>{
        s.wet=decode(s.wet);s.settled=decode(s.settled);
        const b=document.createElement("button");b.textContent=k+1;
        b.style.gridColumn=1+s.x/d.w;b.style.gridRow=(d.ny-s.y)/d.h;
        b.title="Позиция "+(k+1)+" · "+fmt(s.litres)+" л";
        b.onclick=()=>seek(s.start);$("route").append(b);return b;
      });
      const b=d.balance;
      const sizes=new Set(d.openings.map(([x,y,X,Y])=>(y?"Окно ":"Дверь ")+(X-x)*d.cell+" × "+(Y-y)*d.cell+" мм"));
      $("geometry").textContent=[...sizes].join(" · ")||"Сплошная поверхность";
      $("moves").textContent=(d.stops.length-1)+" перестановок";
      $("area").textContent=fmt(d.area,3);$("actual").textContent=fmt(b.retained);
      $("percent").textContent=fmt(d.within)+"%";
      $("joint").textContent="На 95% площади отклонение до "+fmt(d.p95,2)+" мм. В 95% точек на стыках перепад до "+fmt(d.seam,2)+" мм.";
      $("balance").textContent="Подано "+fmt(b.feed,3)+" л. Стекло "+fmt(b.lost,3)+" л, снято "+fmt(b.removed,3)+" л. Время "+time(d.duration)+". Пик скорости суставов "+fmt(d.jointLoad)+"% лимита.";
      draw(d.duration*fraction);msg.hidden=true;
    }catch(e){
      if(controller===request){console.error(e);msg.textContent="Не удалось построить маршрут. Измените настройки или обновите страницу.";}
    }
  }
  $("params").onchange=load;choose();display(three);load();
})();
