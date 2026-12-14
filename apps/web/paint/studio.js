"use strict";
function locate(rows,t){
  let a=0,b=rows.length-1;
  while(a<b){
    const i=(a+b)>>1;
    if(rows[i][0]<t)a=i+1;else b=i;
  }
  return a;
}
(()=>{
  const $=id=>document.getElementById(id);
  const api="/rawshan/api/paint-sim/";
  const fmt=(n,d=1)=>Number(n).toLocaleString("ru-RU",{maximumFractionDigits:d});
  const time=t=>Math.floor(t/60)+":"+String(Math.floor(t%60)).padStart(2,"0");
  const press=(attr,value)=>document.querySelectorAll("[data-"+attr+"]").forEach(el=>
    el.setAttribute("aria-pressed",String(el.dataset[attr]===value)));
  let viewer,data,plan,scene,playing=false,at=0,duration=0,stamp=0,seq=0,pending=false;
  const demos={},custom={};
  try { viewer=new PaintViewer($("canvas"),$("tip")); }
  catch(e) { $("loading").textContent="Не удалось открыть 3D. Проверьте поддержку WebGL и обновите страницу."; console.error(e);return; }

  function bands(){
    const canvas=$("bands"),w=canvas.width=canvas.clientWidth*2,h=canvas.height=48;
    const c=canvas.getContext("2d");
    c.clearRect(0,0,w,h);
    if(!plan?.moves)return;
    const x=t=>8+(w-16)*t/duration;
    let left=x(0);
    for(const [end,wet] of plan.moves){
      c.fillStyle=wet<0?"#495c72":"#41bfaa";
      c.fillRect(left,12,x(end)-left+1,24);
      left=x(end);
    }
    c.fillStyle="rgba(255,255,255,.25)";c.fillRect(8,12,x(at)-8,24);
    for(const [,reason] of plan.ik.issues){
      const i=commandIndex(reason);
      if(i>=0){c.fillStyle="#ffbf60";c.fillRect(x(plan.moves[i][0])-2,1,4,10);}
    }
  }

  function go(t){
    if (!plan) return;
    at=Math.min(duration,Math.max(0,t));
    const i=plan.moves?locate(plan.moves,at):0, move=plan.moves?.[i];
    const wet=move && move[1]>=0;
    $("seek").value=at;
    $("now").textContent=time(at);
    $("phase").className=wet?"wet":plan.blocked?"error":"";
    const total=viewer.layer&&$("final").checked;
    $("phase").textContent=plan.blocked?"Только расчёт":total?"Итоговый слой":at>=duration?"Завершено":wet?"Распыление":"Переезд";
    $("stripe").textContent=move&&!total&&at<duration?
      (move[2]<0?"":("Участок "+(move[2]+1)+(move[3]>=0?" · Полоса "+(move[3]+1):"")+" · "))+fmt(move[4],0)+" мм/с":"";
    $("final").disabled=plan.blocked;
    viewer.update(at,i,plan.blocked||$("final").checked||at>=duration);
    bands();
  }
  function seek(t){
    if (!plan?.moves) return;
    play(false);
    $("final").checked=false;
    go(t);
  }
  function play(on){
    playing=!!on && !!plan?.moves;
    if(playing){
      $("final").checked=false;
      go(at>=duration?0:at);
    }
    stamp=performance.now();
    $("playIcon").setAttribute("d",playing?"M6 4h4v16H6zM14 4h4v16h-4z":"M6 4v16l13-8Z");
    $("play").title=playing?"Пауза":"Воспроизвести";
  }
  function draw(now){
    if(playing){
      go(at+Math.max(0,Math.min(.1,(now-stamp)/1000))*Number($("rate").value));
      if(at>=duration)play(false);
    }
    stamp=now;viewer.render();requestAnimationFrame(draw);
  }
  requestAnimationFrame(draw);
  function commandIndex(reason){
    const match=/точка (\d+)/.exec(reason);
    return match&&plan.moves?.[+match[1]-1]?Number(match[1])-1:-1;
  }
  function setView(layer){
    if(!plan)return;
    viewer.mode(layer);
    press("view",layer?"layer":"robot");press("cam","iso");
    $("path").disabled=layer;
    $("help").textContent=plan.blocked?"Прогноз для непроходимого пути. Выберите другой вариант.":
      layer?"Наведите на деталь, чтобы узнать толщину. Нажмите ▶ для просмотра по проходам.":
      "Бирюзовый — распыление, серый — переезд. Вращайте сцену мышью, приближайте колесом.";
    if(layer){$("final").checked=true;play(false);}
    else $("final").checked=false;
    go(at);
  }
  function coverage(){
    if(!plan)return;
    const width=Number($("width").value);
    const band=plan.bands?.find(b=>b.width===width);
    $("percent").textContent=fmt(band?band.inside:plan.coverage,2)+"%";
    const score=v=>v.bands.find(b=>b.width===width)?.inside??v.coverage;
    const {level,best}=data.variants;
    const delta=level?score(level)-score(best):0;
    $("gain").hidden=!level||![level,best].includes(plan);
    $("gain").textContent=level?"До и после выравнивания · "+fmt(score(best),2)+" → "+fmt(score(level),2)+"% ("+(delta>0?"+":"")+fmt(delta,2)+" п. п.)":"";
    $("distribution").hidden=!band;
    if(band){
      $("thin").textContent="Тоньше · "+fmt(band.thin,2)+"%";
      $("thick").textContent="Толще · "+fmt(band.thick,2)+"%";
    }
  }
  $("width").onchange=coverage;
  function show(key){
    play(false);
    const keepMap=viewer.layer&&plan&&[data.variants.best,data.variants.level].includes(plan)&&["best","level"].includes(key);
    plan=data.variants[key];
    press("plan",key);
    $("issues").open=false;
    const c=plan.ik.counts, geo=plan.clearance;
    $("trials").textContent=data.trials+" положений";
    for(const el of document.querySelectorAll("[data-plan]")){
      const v=data.variants[el.dataset.plan], s=el.querySelector("span");
      el.hidden=!v;
      if(!v)continue;
      s.className=v.blocked?"bad":"";
      s.textContent=v.blocked?(v.ik.counts.bad?"Ошибки · "+v.ik.counts.bad:"Зазор"):"Без ошибок";
    }
    const [x,y]=plan.centre;
    $("shift").textContent="Центр X "+x+" · Y "+y+" мм"+(x!==550||y!==0?"   (Δ "+(x-550)+", +"+y+" мм)":"");
    if(!plan.bands)$("width").value="0";
    $("width").disabled=!plan.bands;
    coverage();
    $("target").textContent=fmt(data.target);
    $("stripes").textContent=plan.stats.stripes;
    $("issueTitle").textContent="Проверка · "+(c.warn||0)+" предупр. · "+(c.bad||0)+" ошибок IK";
    $("checks").replaceChildren();
    const line=message=>{let p=document.createElement("p");p.textContent=message;$("checks").append(p);};
    line("Минимальные зазоры до детали — корпус "+fmt(geo.body_mm)+" мм, сопло "+fmt(geo.tip_mm)+" мм. До стола "+fmt(geo.table_mm)+" мм.");
    line("Проверено "+((c.ok||0)+(c.warn||0)+(c.bad||0))+" команд. Шаг до 5 мм и 1°.");
    if(plan.links){
      line("Минимальные зазоры звеньев · "+plan.links.samples+" поз. Порог "+plan.links.gaps.table.limit+" мм.");
      for(const [k,label] of [["base","основание"],["part","деталь"],["table","стол"]]){
        const gap=plan.links.gaps[k], b=document.createElement("button");
        b.className=gap.ok?"clear":"bad";
        b.disabled=plan.blocked;
        b.textContent=gap.link+" → "+label+" · "+fmt(gap.mm)+" мм"+(plan.blocked?"":" ↗");
        if(!plan.blocked)b.onclick=()=>{setView(false);seek(plan.frames[gap.frame][0]);$("viewport").scrollIntoView({block:"nearest"});};
        $("checks").append(b);
      }
    }else if(c.bad)line("Полная проверка звеньев недоступна из-за ошибок кинематики.");
    if (!plan.blocked && c.warn)line("Нажмите на предупреждение, чтобы перейти к отрезку.");
    for(const [,reason] of plan.body.issues)line(reason);
    for(const [level,reason] of plan.ik.issues){
      const b=document.createElement("button"), i=commandIndex(reason);
      b.className=level;b.textContent=reason;b.disabled=i<0;
      if(i>=0)b.onclick=()=>{play(false);setView(false);go(plan.moves[i][0]);};
      $("checks").append(b);
    }
    $("blocked").hidden=!plan.blocked;
    $("blocked").textContent="Движение заблокировано проверкой. Доступен прогноз слоя.";
    for (const id of ["play","reset","next","seek","rate"])$(id).disabled=plan.blocked;
    document.querySelector('[data-view="robot"]').disabled=plan.blocked;
    duration=plan.moves?plan.moves[plan.moves.length-1][0]:0;
    $("duration").textContent=time(duration);$("seek").max=duration;
    viewer.set(data,plan);
    // Open on a wet pass so the preview shows the spray and a partially painted surface.
    const wet=plan.moves?.filter(m=>m[1]>=0);
    at=wet?.length ? wet[Math.floor(wet.length*.32)][0] : 0;
    setView(plan.blocked||!!keepMap);
    scale();

    $("loading").hidden=true;
  }
  function scale(){
    const spread=viewer.detail ? .2 : 1;
    $("scale").replaceChildren(...[-1,-.5,0,.5,1].map(k=>{
      const s=document.createElement("b");
      const limit=k===1?"≥":k===-1&&viewer.detail?"≤":"";
      s.textContent=limit+fmt((1+k*spread)*data.target,0);
      return s;
    }));
    $("detail").setAttribute("aria-pressed",viewer.detail);
    $("detail").textContent=viewer.detail?"±20%":"0–200%";
  }
  function note(text,error=false){
    $("notice").textContent=text;
    $("notice").className=error?"error":"";
  }
  async function get(url,opts){
    const r=await fetch(api+url,{cache:"no-store",...opts}), v=await r.json();
    if(!r.ok)throw new Error(typeof v.detail==="string"?v.detail:"Ошибка расчёта");
    return v;
  }
  function install(d){
    data=d;scene=d.name;
    press("scene",scene);
    for(const [k,v] of Object.entries(d.settings))$("form").elements[k].value=v;
    const {level,best}=data.variants;
    show(level&&!level.blocked&&(best.blocked||level.bands[1].inside>=best.bands[1].inside)?"level":"best");
    note("Автоподбор завершён. Выравнивание меняет скорость распыления на том же пути.");
  }
  function busy(value){
    pending=value;
    $("form").querySelectorAll("input,button").forEach(el=>el.disabled=value);
    $("calculate").textContent=value?"Идёт расчёт…":"Автоподбор";
  }
  async function load(name){
    const token=++seq;
    play(false);busy(true);press("scene",name);
    $("loading").hidden=false;$("loading").textContent="Загружаю модель…";
    try{
      const d=demos[name]||await get("demo/"+name);
      demos[name]=d;
      if(token===seq)install(custom[name]||d);
    }catch(e){
      if(token!==seq)return;
      $("loading").textContent="Ошибка загрузки. Выберите деталь ещё раз.";
      note(e.message,true);
    }finally{if(token===seq)busy(false);}
  }
  $("form").onsubmit=async e=>{
    e.preventDefault();if(!data||pending)return;
    const params={scene};
    for(const key of Object.keys(data.settings))params[key]=$("form").elements[key].valueAsNumber;
    for(const result of [demos[scene],custom[scene]]){
      if(result&&Object.keys(result.settings).every(k=>result.settings[k]===params[k])){
        if(result===demos[scene])delete custom[scene];
        install(result);
        return;
      }
    }
    const token=++seq;
    play(false);busy(true);note("Запускаю расчёт. Пока показан предыдущий вариант.");
    try{
      const job=await get("jobs",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(params)});
      while(token===seq){
        const d=await get("jobs/"+job.id);
        if(token!==seq)return;
        if(d.state==="error")throw new Error(d.stage);
        if(!d.state){custom[scene]=d;install(d);break;}
        note(d.stage+" · "+d.seconds+" с. Пока показан предыдущий вариант.");
        await new Promise(resolve=>setTimeout(resolve,900));
      }
    }catch(e){if(token===seq)note(e.message+" Показан предыдущий расчёт.",true);}
    finally{if(token===seq)busy(false);}
  };
  $("form").oninput=()=>note("Параметры изменены. Нажмите «Автоподбор», чтобы обновить расчёт.");
  $("defaults").onclick=()=>{delete custom[scene];load(scene||"hood");};
  document.querySelectorAll("[data-scene]").forEach(b=>b.onclick=()=>load(b.dataset.scene));
  document.querySelectorAll("[data-plan]").forEach(b=>b.onclick=()=>{if(data)show(b.dataset.plan);});
  document.querySelectorAll("[data-view]").forEach(b=>b.onclick=()=>setView(b.dataset.view==="layer"));
  document.querySelectorAll("[data-cam]").forEach(b=>b.onclick=()=>{press("cam",b.dataset.cam);viewer.view(b.dataset.cam);});
  $("path").onclick=()=>{
    viewer.showPath=!viewer.showPath;
    $("path").setAttribute("aria-pressed",viewer.showPath);
    if(viewer.route)viewer.route.visible=viewer.showPath&&!viewer.layer;
    viewer.dirty=true;
  };
  $("home").onclick=()=>{viewer.view("iso");press("cam","iso");};
  $("expand").onclick=()=>document.body.classList.toggle("wide");
  $("detail").onclick=()=>{
    if(!plan)return;
    viewer.detail=!viewer.detail;
    viewer.finished=false;
    scale();go(at);
  };
  $("seek").oninput=e=>seek(Number(e.target.value));
  $("final").onchange=()=>{if(viewer.layer)play(false);go(at);};
  $("play").onclick=()=>play(!playing);
  $("reset").onclick=()=>seek(0);
  $("next").onclick=()=>{
    if(!plan?.moves)return;
    play(false);
    const rows=plan.moves;
    const next=rows.findIndex((m,i)=>i>0&&rows[i-1][0]>at+.01&&m[1]>=0&&rows[i-1][1]<0);
    seek(next<0?duration:rows[next-1][0]+.011);
  };
  document.addEventListener("keydown",e=>{
    if(e.key==="Escape")document.body.classList.remove("wide");
    if(e.target.closest("input,select,button,summary"))return;
    if(e.code==="Space"){e.preventDefault();play(!playing);}
    if(e.key==="ArrowLeft"||e.key==="ArrowRight"){e.preventDefault();seek(at+(e.key==="ArrowRight"?1:-1));}
  });
  document.addEventListener("visibilitychange",()=>{if(document.hidden)play(false);});
  new ResizeObserver(bands).observe($("track"));
  const initial=new URLSearchParams(location.search).get("scene");
  load(["hood","box","low"].includes(initial)?initial:"hood");
})();
