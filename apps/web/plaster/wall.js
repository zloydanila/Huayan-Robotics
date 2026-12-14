"use strict";
(()=>{
  const $=id=>document.getElementById(id);
  const fmt=(n,d=2)=>Number(n).toLocaleString("ru-RU",{maximumFractionDigits:d});
  const time=t=>Math.floor(t/60)+":"+String(Math.floor(t%60)).padStart(2,"0");
  const canvas=$("wall"), ctx=canvas.getContext("2d");
  const buffer=document.createElement("canvas"), map=buffer.getContext("2d");
  const decode=s=>new Int16Array(Uint8Array.from(atob(s),x=>x.charCodeAt(0)).buffer);
  const dose=["#17283a","#2154ab","#31bed9","#5ce9b8","#ffdb76"];
  const diverge=["#ff6158","#ffc06a","#4de0b0","#38aff6","#4653d8"];
  let data, target, relief, laid, frame, duration, current=0, mode="laid", running=false;
  let table, min, max, probe=null, sequence=0, last=0, timer;
  function scale(){
    const left=mode==="left", wall=mode==="relief";
    min=left?-1:wall?-6:0;
    max=left?1:wall?6:Math.ceil(data.peak);
    const colors=left?diverge:wall?[...diverge].reverse():dose;
    $("gradient").style.background="linear-gradient(90deg,"+colors.join(",")+")";
    $("min").textContent=left?"Избыток ≥1 мм":wall?"Впадина −6 мм":"0 мм";
    $("max").textContent=left?"Недобор ≥1 мм":wall?"Бугор +6 мм":max+" мм";
    const rgb=colors.map(s=>s.slice(1).match(/../g).map(x=>parseInt(x,16)));
    table=new Uint32Array(1025);
    for(let i=0;i<table.length;i++){
      const f=i/256,j=Math.min(3,Math.floor(f));
      const [r,g,b]=rgb[j].map((x,k)=>Math.round(x+(rgb[j+1][k]-x)*(f-j)));
      table[i]=r|(g<<8)|(b<<16)|(255<<24);
    }
  }

  function showProbe(){
    if(probe===null)return;
    const i=probe;
    $("probe").textContent=target[i]===-32768?"Вне рабочей области":
      "План  "+fmt(target[i]/100)+" мм\nНанесено  "+fmt(laid[i])+" мм\nОстаток  "+fmt(target[i]/100-laid[i])+" мм";
  }
  canvas.onpointermove=e=>{
    if(!data)return;
    const r=canvas.getBoundingClientRect(), box=$("map").getBoundingClientRect();
    const x=Math.floor(data.nx*(e.clientX-r.left)/r.width);
    const y=data.ny-1-Math.floor(data.ny*(e.clientY-r.top)/r.height);
    if(x<0||x>=data.nx||y<0||y>=data.ny)return;
    probe=y*data.nx+x;
    const tip=$("probe");
    tip.hidden=false;
    tip.style.left=Math.max(0,Math.min(box.width-175,e.clientX-box.left+12))+"px";
    tip.style.top=Math.max(0,e.clientY-box.top-84)+"px";
    showProbe();
  };
  canvas.onpointerleave=()=>{probe=null;$("probe").hidden=true;};

  // Rebuild from stroke contributions on seek. Dry transfers never add material.
  function draw(t){
    if(!data)return;
    current=Math.min(duration,Math.max(0,t));
    const {events,nx,ny,cell}=data;
    laid.fill(0);
    let at=0, k=1, active, x, y, startX, startY;
    for(const [end,x0,y0,x1,y1,mm,pass] of events){
      const frac=Math.min(1,Math.max(0,(current-at)/(end-at)));
      x=x0+(x1-x0)*frac;
      y=mm?(y0+y1)/2:y0+(y1-y0)*frac;
      startX=x0; startY=y0;
      k=pass;active=mm>0;
      if(active){
        // Integrate the swept width, including a partially covered column.
        for(let col=Math.min(x0,x1);col<Math.max(x0,x1);col++){
          const amount=mm*Math.max(0,Math.min(col+1,Math.max(x0,x))-Math.max(col,Math.min(x0,x)));
          for(let row=y0;row<y1;row++){
            const i=row*nx+col;
            if(target[i]!==-32768)laid[i]+=amount;
          }
        }
      }
      if(end>=current)break;
      at=end;
    }
    const pixels=new Uint32Array(frame.data.buffer), factor=1024/(max-min);
    let sum=0;
    for(let i=0;i<target.length;i++){
      if(target[i]===-32768){pixels[i]=0xff57483b;continue;}
      sum+=laid[i];
      const v=mode==="left"?target[i]/100-laid[i]:mode==="laid"?laid[i]:mode==="relief"?relief[i]/100:target[i]/100;
      pixels[i]=table[Math.min(1024,Math.max(0,Math.round((v-min)*factor)))];
    }
    map.putImageData(frame,0,0);
    ctx.save();ctx.translate(0,canvas.height);ctx.scale(cell,-cell);
    ctx.drawImage(buffer,0,0);
    const done=current>=duration;
    if(!done&&["laid","left"].includes(mode)){
      ctx.strokeStyle="#fff";ctx.lineWidth=1.6;
      ctx.shadowColor="#102335";ctx.shadowBlur=6;
      ctx.beginPath();
      if(active){
        const h=data.pitch/(2*cell);
        ctx.moveTo(x,y-h);ctx.lineTo(x,y+h);
      }else{
        ctx.setLineDash([3,3]);ctx.moveTo(startX,startY);ctx.lineTo(x,y);
      }
      ctx.stroke();
      ctx.beginPath();ctx.arc(x,y,4.2,0,Math.PI*2);ctx.fillStyle="white";ctx.fill();
    }
    ctx.restore();
    $("volume").textContent=fmt(sum*cell*cell/1e6)+" л · план "+fmt(data.planned)+" л";
    $("stage").textContent=done?"Итог":(active?"Нанесение":"Переезд")+" · "+k+" / "+data.passes;
    $("clock").textContent=time(current)+" / "+time(duration);
    $("timeline").value=current;
    showProbe();
  }
  function view(next){
    mode=next;
    document.querySelectorAll("[data-mode]").forEach(b=>b.setAttribute("aria-pressed",b.dataset.mode===mode));
    if(data){scale();draw(current);}
  }
  function stop(){
    cancelAnimationFrame(timer);running=false;$("play").textContent="▶ Пуск";
  }
  function tick(now){
    if(!running)return;
    if(now-last>=30){
      draw(current+Math.min(.2,(now-last)/1000)*Number($("rate").value));
      last=now;
      if(current>=duration)stop();
    }
    if(running)timer=requestAnimationFrame(tick);
  }
  function seek(t){
    if(!data)return;
    stop();
    if(mode==="relief"||mode==="target")view("laid");
    draw(t);
  }
  $("play").onclick=()=>{
    if(!data)return;
    if(running){stop();return;}
    seek(current>=duration?0:current);
    running=true;last=performance.now();$("play").textContent="Ⅱ Пауза";
    timer=requestAnimationFrame(tick);
  };
  $("reset").onclick=()=>seek(0);
  $("timeline").oninput=e=>seek(Number(e.target.value));
  $("end").onclick=()=>{if(data){seek(duration);view("left");}};
  $("pass").onclick=()=>{
    if(!data)return;
    const e=data.events.find((row,i,a)=>row[0]>current+.001&&row[6]!==a[i+1]?.[6]);
    seek(e?e[0]:duration);
  };
  document.querySelectorAll("[data-mode]").forEach(b=>b.onclick=()=>{stop();view(b.dataset.mode);});
  document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
  async function load(){
    stop();
    const ticket=++sequence, form=new FormData($("params"));
    const fraction=data?current/duration:.57;
    const msg=$("loading");msg.hidden=false;msg.textContent="Строю карту стены…";
    try{
      const response=await fetch("/rawshan/api/plaster-sim?"+new URLSearchParams(form));
      if(!response.ok)throw Error();
      const d=await response.json();
      if(ticket!==sequence)return;
      data=d;
      duration=d.events.at(-1)[0];
      target=decode(d.target); relief=decode(d.relief); laid=new Float32Array(target.length);
      buffer.width=d.nx;buffer.height=d.ny;
      frame=map.createImageData(d.nx,d.ny);
      $("timeline").max=duration;
      $("plan").textContent=fmt(d.planned);
      $("actual").textContent=fmt(d.deposited);
      $("percent").textContent=fmt(d.within)+"%";
      $("thin").textContent="Недобор "+fmt(d.missing,3)+" л";
      $("thick").textContent="Избыток "+fmt(d.excess,3)+" л";
      $("paramsNote").textContent=fmt(d.area,3)+" м² · шаг "+d.pitch+" мм · полос "+d.strokes;
      $("result").textContent="На 95% площади отклонение до "+fmt(d.p95,3)+" мм. Время движения "+time(duration)+". Выдержка "+fmt(d.wait/60)+" мин.";
      current=duration*fraction;
      view(mode);msg.hidden=true;
    }catch(e){if(ticket===sequence)msg.textContent="Не удалось пересчитать стену. Измените параметр или обновите страницу.";}
  }
  $("params").onchange=load;
  load();
})();
