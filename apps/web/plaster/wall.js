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
  let data, target, relief, truth, check, laid, frame, duration, current=0, mode, running=false;
  let choice="auto", viewer, three=true, tileIndex, request;
  const labels=["Сканирование","Нанесение","Повторный скан","Коррекция"];
  const press=(el,on)=>el.setAttribute("aria-pressed",String(on));
  try{
    viewer=new WallScene($("scene"),$("probe"));
    viewer.init(canvas);
  }catch(e){
    console.warn(e);
    viewer=null;three=false;$("robot").disabled=true;$("robot").textContent="3D недоступно";
  }
  let table, min, max, probe=null, sequence=0, last=0, timer;
  function scale(){
    const left=mode==="left"||mode==="check", wall=mode==="relief";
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
      "Скан  "+fmt(relief[i]/100)+" мм\nПлан  "+fmt(target[i]/100)+" мм\nНанесено  "+fmt(laid[i])+
      " мм\nЗамер  "+fmt(check[i]/100)+" мм\nОстаток  "+fmt(data.plane-truth[i]/100-laid[i])+" мм";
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
    tip.style.left=Math.max(0,Math.min(box.width-186,e.clientX-box.left+12))+"px";
    tip.style.top=Math.max(0,e.clientY-box.top-110)+"px";
    showProbe();
  };
  canvas.onpointerleave=()=>{probe=null;$("probe").hidden=true;};

  // Scrubbing uses the last completed lift and the current set of strokes.
  function layerState(t){
    const phases=data.material||[];
    const p=phases.findLast(item=>t>=item.start);
    if(!p){laid.fill(0);return {from:-1};}
    const flow=t<p.settledAt, blade=!flow&&t<p.end;
    const frac=flow?(t-p.start)/(p.settledAt-p.start):blade?(t-p.settledAt)/(p.end-p.settledAt):1;
    const line=Math.floor(frac*data.ny)*data.nx;
    for(let i=0;i<laid.length;i++){
      laid[i]=p.final[i]===-32768?0:(flow?p.wet[i]+frac*(p.settled[i]-p.wet[i]):
        blade&&i>=line?p.settled[i]:p.final[i])/100;
    }
    return {from:p.end,flow,blade,frac};
  }
  // Rebuild from stroke contributions on seek. Dry transfers never add material.
  function draw(t){
    if(!data)return;
    current=Math.min(duration,Math.max(0,t));
    const {events,nx,ny,cell}=data;
    const state=layerState(current);
    let at=0,k=1,active,x,y,startX,startY,stage=0,capture=-1,seen=-1;
    const done=current>=duration;
    for(const [end,x0,y0,x1,y1,mm,pass,phase,tile] of events){
      stage=phase;capture=tile;
      if(tile>=0)seen=tile;
      else if(phase===2&&pass===0&&at===data.stages[2])seen=-1;
      const frac=Math.min(1,Math.max(0,(current-at)/(end-at)));
      x=x0+(x1-x0)*frac;
      y=mm?(y0+y1)/2:y0+(y1-y0)*frac;
      startX=x0; startY=y0;
      k=pass;active=mm>0;
      if(active&&end>state.from){
        // Integrate the swept width, including a partially covered column.
        for(let col=Math.min(x0,x1);col<Math.max(x0,x1);col++){
          const amount=mm*Math.max(0,Math.min(col+1,Math.max(x0,x))-Math.max(col,Math.min(x0,x)));
          for(let row=y0;row<y1;row++){
            const i=row*nx+col;
            if(target[i]!==-32768)laid[i]+=amount*(data.material?data.ribs.get(y1-y0)[row-y0]:1);
          }
        }
      }
      if(end>current)break;
      at=end;
    }
    const scanning=stage===0||stage===2;
    const next=choice==="auto"?(done?"left":["relief","laid","check","left"][stage]):choice;
    if(next!==mode){mode=next;scale();}
    const reveal=scanning&&choice==="auto"&&!done;
    const pixels=new Uint32Array(frame.data.buffer), factor=1024/(max-min);
    let sum=0;
    for(let i=0;i<target.length;i++){
      if(target[i]===-32768){pixels[i]=0;continue;}
      sum+=laid[i];
      if(reveal&&tileIndex[i]>seen){pixels[i]=0xff49382b;continue;}
      const v=mode==="check"?check[i]/100:mode==="left"?data.plane-truth[i]/100-laid[i]:mode==="laid"?laid[i]:mode==="relief"?relief[i]/100:target[i]/100;
      pixels[i]=table[Math.min(1024,Math.max(0,Math.round((v-min)*factor)))];
    }
    map.putImageData(frame,0,0);
    ctx.clearRect(0,0,canvas.width,canvas.height);
    ctx.save();ctx.translate(0,canvas.height);ctx.scale(cell,-cell);
    ctx.drawImage(buffer,0,0);
    if(state.blade){
      ctx.fillStyle="#a5b7cd";ctx.fillRect(0,ny*state.frac-4,nx,8);
      ctx.fillStyle="white";ctx.fillRect(0,ny*state.frac+3,nx,1.5);
    }else if(!done&&capture>=0){
      const [a,b,A,B]=data.tiles[capture];
      ctx.strokeStyle="#acfcff";ctx.lineWidth=2;ctx.strokeRect(a,b,A-a,B-b);
    }else if(!done&&!scanning&&!state.flow&&["laid","left"].includes(mode)){
      ctx.strokeStyle="#fff";ctx.lineWidth=1.6;
      ctx.shadowColor="#102335";ctx.shadowBlur=6;
      ctx.beginPath();
      if(active){
        const h=data.pitches[stage===3?1:0]/(2*cell);
        ctx.moveTo(x,y-h);ctx.lineTo(x,y+h);
      }else{
        ctx.setLineDash([3,3]);ctx.moveTo(startX,startY);ctx.lineTo(x,y);
      }
      ctx.stroke();
      ctx.beginPath();ctx.arc(x,y,4.2,0,Math.PI*2);ctx.fillStyle="white";ctx.fill();
    }
    ctx.restore();
    if(three)viewer.show(data,current,active&&!done,capture>=0&&!done,data.pitches[stage===3?1:0],truth,laid);
    document.querySelectorAll("[data-step]").forEach(b=>press(b,!done&&Number(b.dataset.step)===stage));
    press($("prior"),current===data.stages[3]&&mode==="left");
    press($("final"),done&&mode==="left");
    $("volume").textContent=fmt(sum*cell*cell/1e6)+" л · план "+fmt(data.planned)+" л";
    const detail=scanning?(Math.max(0,seen+1)+" / "+data.tiles.length):active?(stage===1?k+" / "+data.passes:"добавление"):"переезд";
    $("stage").textContent=done?"Итог":state.flow?"Растекание · "+fmt(state.frac*100,0)+"%":
      state.blade?"Правило · "+fmt(state.frac*100,0)+"%":labels[stage]+" · "+detail;
    $("clock").textContent=time(current)+" / "+time(duration);
    $("timeline").value=current;
    showProbe();
  }
  function view(next){
    choice=next;mode=null;
    document.querySelectorAll("[data-mode]").forEach(b=>press(b,b.dataset.mode===choice));
    if(data)draw(current);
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

    draw(t);
  }
  $("play").onclick=()=>{
    if(!data)return;
    if(running){stop();return;}
    if(current>=duration){current=0;view("auto");}
    seek(current);
    running=true;last=performance.now();$("play").textContent="Ⅱ Пауза";
    timer=requestAnimationFrame(tick);
  };
  function jump(t,layer){
    if(!data)return;
    stop();current=t;view(layer);
  }
  $("reset").onclick=()=>jump(0,"auto");
  $("prior").onclick=()=>data&&jump(data.stages[3],"left");
  $("final").onclick=()=>jump(duration,"left");
  document.querySelectorAll("[data-step]").forEach(b=>b.onclick=()=>data&&jump(data.stages[Number(b.dataset.step)],"auto"));
  function display(on){
    three=on&&!!viewer;
    $("wall").hidden=three;$("scene").hidden=$("home").hidden=!three;
    $("probe").hidden=true;probe=null;
    press($("robot"),three);press($("flat"),!three);
    if(three)viewer.fit();
    draw(current);
  }
  $("robot").onclick=()=>display(true);
  $("flat").onclick=()=>display(false);
  $("home").onclick=()=>viewer.home();
  display(three);
  $("timeline").oninput=e=>seek(Number(e.target.value));
  $("end").onclick=$("final").onclick;
  $("pass").onclick=()=>{
    if(!data)return;
    const e=data.events.find((row,i,a)=>row[0]>current+.001&&row[6]>0&&row[6]!==a[i+1]?.[6]);
    // Keep the last deposited band visible before the following scan starts.
    seek(e&&e[0]<duration?e[0]-.000001:duration);
  };
  document.querySelectorAll("[data-mode]").forEach(b=>b.onclick=()=>{stop();view(b.dataset.mode);});
  document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
  function ranking(d){
    const root=$("ranking");
    $("variants").hidden=d.scores.length===1;
    root.replaceChildren();
    function row(el,labels){
      for(const value of labels){
        const span=document.createElement("span");span.textContent=value;el.append(span);
      }
      root.append(el);
    }
    row(document.createElement("div"),["мм","мм/с","±0,5 мм","ход"]);
    for(const s of [...d.scores].sort((a,b)=>b.within-a.within)){
      const b=document.createElement("button");
      press(b,s.width===d.selected.width&&s.speed===d.selected.speed);
      row(b,[s.width,s.speed,fmt(s.within)+"%",time(s.seconds)]);
      b.onclick=()=>{
        const f=$("params").elements;
        f.width.value=s.width;f.speed.value=s.speed;
        load(false,d.scores);
      };
    }
  }
  function report(d){
    const a=d.before,b=d.after,s=d.selected;
    $("before").textContent=fmt(a.within)+"%";
    $("percent").textContent=fmt(b.within)+"%";
    $("extra").textContent=fmt(d.extra*1000,1)+" мл";
    $("thin").textContent="Недобор "+fmt(a.missing,3)+" → "+fmt(b.missing,3)+" л";
    $("thick").textContent="Избыток "+fmt(a.excess,3)+" → "+fmt(b.excess,3)+" л";
    $("paramsNote").textContent=(d.scores.length>1?"Выбрано · ":"")+s.width+" мм · "+s.speed+" мм/с · шаг "+d.pitches[0]+" мм · "+d.strokes+" мазков";
    $("errors").textContent="Камера · 2 × "+d.tiles.length+" кадров. Ошибка на 95% площади до "+fmt(d.scanError,3)+" мм при первом и "+fmt(d.rescanError,3)+" мм при повторном скане.";
    $("result").textContent=fmt(d.area,3)+" м² · план "+fmt(d.planned,3)+" л · нанесено "+fmt(b.deposited,3)+" л. Отклонение на 95% площади до "+fmt(a.p95,3)+" → "+fmt(b.p95,3)+" мм. Цикл без межслойных пауз "+time(duration)+", выдержка "+fmt(d.wait/60)+" мин. Пик скорости суставов "+fmt(d.jointLoad)+"% лимита.";
    document.querySelector('[data-step="3"]').disabled=d.stages[3]===duration;
    const phases=d.material||[];
    $("physics").hidden=!phases.length;
    $("rest").disabled=$("rule").disabled=!phases.length;
    if(phases.length){
      const p=phases.findLast(r=>r.stage===1);
      $("wet").onclick=()=>jump(p.start,"left");
      $("sag").onclick=()=>jump(p.settledAt-.00001,"left");
      $("blade").disabled=p.end===p.settledAt;
      $("blade").onclick=()=>jump(p.end-.000001,"left");
      const litres=key=>phases.reduce((v,r)=>v+r.balance[key],0);
      $("balance").textContent="За весь цикл подано "+fmt(litres("feed"),3)+" л, на стене "+fmt(b.deposited,3)+
        " л. Стекло "+fmt(litres("lost")*1000,1)+" мл, снято "+fmt(litres("removed")*1000,1)+
        " мл. Правило перенесло во впадины "+fmt(litres("reused")*1000,1)+" мл.";
    }
    ranking(d);
  }
  async function load(auto=false,previous=null){
    stop();
    request?.abort();request=new AbortController();
    const ticket=++sequence, form=new FormData($("params"));
    form.set("auto",String(auto));
    form.set("rule",String($("rule").checked));
    const oldStage=data?data.stages.findLastIndex(t=>t<=current):0;
    const fraction=data?(current-data.stages[oldStage])/((data.stages[oldStage+1]??duration)-data.stages[oldStage]||1):.28;
    const msg=$("loading");msg.hidden=false;
    msg.textContent=auto?"Сравниваю 9 вариантов по скану…":"Собираю сканы и рассчитываю движение…";
    $("optimize").disabled=true;
    try{
      const response=await fetch("/rawshan/api/plaster-sim/cycle?"+new URLSearchParams(form),{signal:request.signal});
      if(!response.ok)throw Error();
      const d=await response.json();
      if(ticket!==sequence)return;
      if(previous)d.scores=previous;
      for(const p of d.material||[])for(const field of ["wet","settled","final"])p[field]=decode(p[field]);
      d.ribs=new Map();
      for(const pitch of d.pitches){
        const n=pitch/d.cell;
        d.ribs.set(n,Array.from({length:n},(_,i)=>1-.105*Math.cos(2*Math.PI*(i+.5)/n)));
      }
      data=d;
      duration=d.events.at(-1)[0];
      target=decode(d.target);relief=decode(d.relief);truth=decode(d.truth);check=decode(d.check);
      laid=new Float32Array(target.length);
      tileIndex=new Uint8Array(target.length).fill(255);
      d.tiles.forEach(([x,y,X,Y],j)=>{
        for(let v=y;v<Y;v++)for(let u=x;u<X;u++){
          const i=v*d.nx+u;tileIndex[i]=Math.min(j,tileIndex[i]);
        }
      });
      buffer.width=d.nx;buffer.height=d.ny;
      frame=map.createImageData(d.nx,d.ny);
      $("timeline").max=duration;
      $("params").elements.width.value=d.selected.width;
      $("params").elements.speed.value=d.selected.speed;
      report(d);
      if(auto)$("variants").open=true;
      current=d.stages[oldStage]+fraction*((d.stages[oldStage+1]??duration)-d.stages[oldStage]);
      view(choice);msg.hidden=true;
    }catch(e){
      if(ticket===sequence){
        console.error(e);msg.textContent="Не удалось пересчитать стену. Измените параметр или обновите страницу.";
      }
    }finally{if(ticket===sequence)$("optimize").disabled=false;}
  }
  $("material").onchange=$("params").onchange=()=>load();
  $("optimize").onclick=()=>load(true);
  load();
})();
