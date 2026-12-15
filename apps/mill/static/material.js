"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const fmt = (n,k=2) => n.toLocaleString("ru-RU",{minimumFractionDigits:k,maximumFractionDigits:k});
  let program,view,model,cfg,shown,pending=false,playing=false,timer,dirty=false;
  let clock=0,duration=0,entries=[],profile,framePixels,lastTick,target=null;
  let reel=null,highlight,review;
  const close=()=>parent.postMessage("close-material",location.origin);
  if(parent!==window){$("close").hidden=false;$("close").onclick=close;}
  function stop(){
    if(reel) {
      reel=null;
      $("cinema").setAttribute("aria-pressed","false");
      $("pace").disabled=false;
      $("reelSpeed")?.remove();
      $("pace").value=savedPace;
      if($("macro").getAttribute("aria-pressed")==="true")$("macro").click();
      $("robotFit").click();
    }
    playing=false;view?.freeze();
    cancelAnimationFrame(timer);
    $("play").classList.remove("playing");
    $("play").title="Воспроизвести (пробел)";
    $("play").setAttribute("aria-label","Воспроизвести");
  }
  function drawer(on) {
    if(on) stop();
    $("drawer").hidden=$("shade").hidden=!on;
    document.querySelector(".work").inert=on;
    $("settings").setAttribute("aria-expanded",String(on));
    (on?$("dismiss"):$("settings")).focus({preventScroll:true});
  }
  $("settings").onclick=()=>drawer($("drawer").hidden);
  $("alert").onclick=()=>drawer(true);
  $("shade").onclick=$("dismiss").onclick=()=>drawer(false);
  document.addEventListener("keydown",e=>{
    if(e.key==="Escape"){
      if(!$("drawer").hidden) drawer(false);
      else if(review?.opened()) review.close();
      else if($("split").classList.contains("expanded")) $("expandArm").click();
      else if(parent!==window) close();
      return;
    }
    if(!view || !$("drawer").hidden || e.target.matches("input,select,textarea") || e.altKey || e.ctrlKey || e.metaKey) return;
    if(e.code==="Space"){e.preventDefault();if(!e.repeat)$("play").click();}
    if(e.key==="ArrowLeft" || e.key==="ArrowRight"){
      e.preventDefault();seekTime(clock+(e.key==="ArrowRight"?1:-1)*(e.shiftKey?10:1));
    }
  });
  const stamp=t=>[Math.floor(t/3600),Math.floor(t%3600/60),Math.floor(t%60)].slice(duration>=3600?0:1)
    .map(v=>String(v).padStart(2,"0")).join(":");
  function paintTime(){
    const c=$("wave"),ctx=c.getContext("2d"),ratio=Math.min(devicePixelRatio||1,2);
    const w=c.width=Math.round(c.clientWidth*ratio), h=c.height=Math.round(c.clientHeight*ratio);
    if(!profile || !w || !h)return;
    const scores=review?.signal(),bars=scores||profile;
    const max=scores?255:Math.max(.001,...profile),f=duration?clock/duration:1;
    const n=Math.min(profile.length, Math.max(1,Math.floor(w/(ratio*3.2))));
    ctx.fillStyle="#394a54";ctx.fillRect(0,h-2,w,2);
    ctx.fillStyle="#6de6c9";ctx.fillRect(0,h-2,w*f,2);
    for(let i=0;i<n;i++){
      let d=0;
      for(let j=Math.floor(i*profile.length/n);j<(i+1)*profile.length/n;j++)d=Math.max(d,bars[j]);
      const x=Math.round(i*w/n),y=(h-5)*(.13+.78*d/max);
      ctx.fillStyle=scores?(d>225?"#ff765f":d>194?"#ecb26c":i/n<f?"#52cbd2":"#42758b"):i/n<f?"#65dac0":"#475d6b";
      ctx.fillRect(x,h-y,Math.max(1,Math.floor(w/n-ratio)),y);
    }
    $("head").style.left=100*f+"%";
    $("elapsed").textContent=stamp(clock);
    $("totalTime").textContent="/ "+stamp(duration);
    $("pct").textContent=fmt(f*100,1)+"%";
  }
  new ResizeObserver(paintTime).observe($("scrub"));
  $("scrub").onpointermove=e=>{
    const rect=$("scrub").getBoundingClientRect(),t=Math.max(0,Math.min(1,(e.clientX-rect.left)/rect.width));
    $("timeHover").hidden=false;$("timeHover").style.left=100*t+"%";$("timeHover").textContent=stamp(t*duration);
  };
  $("scrub").onpointerleave=()=>{$("timeHover").hidden=true;};
  function message(text) {
    $("loading").hidden=!text;
    $("loading").textContent=text;
  }
  function failure(error) {
    stop(); pending=false;
    if(model) model.terminate();
    review?.invalidate();
    model=null;
    $("cinema").disabled=$("save").disabled=$("play").disabled=true;
    message(error.message || String(error));
  }
  let surface;
  function heat(on,relief=false) {
    view.heat(on,relief);
    $("legend").hidden=!on && !relief;
    $("minimum").textContent=relief?fmt(surface.lo,3):"0";
    $("range").textContent=relief?fmt(surface.hi,3)+" мм":$("range").dataset.depth;
    $("wood").classList.toggle("selected",!on && !relief);
    $("heat").classList.toggle("selected",on);
    $("relief").classList.toggle("selected",relief);
  }
  function setupPanel(){
    const s=program.setup, m=s.surface;
    surface=materialSurface(s);
    $("install").textContent=(!s.measured?"Демо · стена":Math.abs(s.rotation[2][2])<.2?"Стена · UCS":
         s.rotation[2][2]>.98?"Стол · UCS":"Наклонная UCS")+(s.archive?" · архив":"");
    $("mapKind").textContent=m?(m.kind==="twist"?"4 касания":((s.mode==="auto"||s.mode==="scan")?"Ferret ":"Сетка ")+m.x.length+" × "+m.y.length):"Плоскость";
    $("mapSpan").textContent=m?"Высота от "+fmt(surface.lo,3)+" до "+fmt(surface.hi,3)+" мм":"Поправки Z нет";
    const note=[];
    if(!s.measured) note.push("Для привязки робота задайте UCS.");
    if(s.notice)note.push(s.notice);
    if(s.ucsZero)note.push("Виртуальный ноль в точке 1.");
    else if(s.measured) note.push("Ноль XYZ в UCS · "+s.zero.map(v=>fmt(v,3)).join(" / ")+" мм.");
    if(s.estimated)note.push("Ориентация фланца оценочная.");
    $("mapNote").textContent=note.join(" ");
    $("relief").hidden=!m;
    $("followLabel").hidden=!m || !!program.playback?.lift;
    const narrow=window.matchMedia("(max-width:760px)");
    narrow.addEventListener("change",()=>{
      $("split").classList.remove("expanded","single");
      $("robotViewport").hidden=false;
      $("toggleArm").setAttribute("aria-pressed","true");
      $("expandArm").setAttribute("aria-pressed","false");
    });
    $("expandArm").onclick=()=>{
      const wide=$("split").classList.toggle("expanded");
      $("expandArm").setAttribute("aria-pressed",String(wide));
    };
    $("toggleArm").onclick=()=>{
      $("split").classList.remove("expanded");$("expandArm").setAttribute("aria-pressed","false");
      const hidden=$("split").classList.toggle("single");
      $("robotViewport").hidden=hidden;
      $("toggleArm").setAttribute("aria-pressed",String(!hidden));
    };
    $("compensate").onchange=()=>{
      $("mapTest").hidden=$("compensate").checked;
      compute();
    };
  }
  function setView(mode) {
    view.setView(mode);
    $("topView").classList.toggle("selected",mode==="top");
    $("oblique").classList.toggle("selected",mode!=="top");
  }
  function updateTool() {
    const v=$("kind").value==="v";
    document.querySelectorAll(".v").forEach(el=>{
      el.hidden=!v;el.querySelector("input").disabled=!v;
    });
    const spec=program && program.tool;
    $("source").textContent=spec && v && +$("angle").value===spec.angle && +$("tip").value===spec.tip ?
       "Угол и кончик из файла":"Проверьте размеры";
  }
  function markDirty(){
    stop(); dirty=true;review.invalidate();
    updateTool();
    $("apply").textContent="Пересчитать изменения";
    $("warnings").textContent="Показан предыдущий расчёт. Примените изменения.";
    $("cinema").disabled=$("save").disabled=$("play").disabled=true;
    $("position").disabled=$("line").disabled=$("end").disabled=$("previous").disabled=$("next").disabled=true;
  }
  function defaults(){
    const [lo,hi]=program.bounds;
    if (program.tool) {
      $("angle").value=program.tool.angle;$("tip").value=program.tool.tip;
      if(program.tool.tip>3.175) $("diameter").value=program.tool.tip;
    }
    const pad=5;
    ["X","Y"].forEach((axis,i)=>{
      const offset=lo[i]<0 ? Math.ceil(-lo[i]+pad):0;
      $("origin"+axis).value=offset;
      $(i?"height":"width").value=Math.max(1,Math.ceil(hi[i]+offset+pad));
      if(offset) $("offsets").open=true;
    });
    if(program.setup.surface?.kind==="twist"){
      // For a corner setup the sheet starts at UCS point 1, even if program zero shifted.
      $("originX").value=program.setup.zero[0]; $("originY").value=program.setup.zero[1];
      if(program.setup.zero[0] || program.setup.zero[1]) $("offsets").open=true;
    }
    $("line").max=program.lines;
    $("lines").textContent="/ "+fmt(program.lines,0);
    if(!+$("originX").value && !+$("originY").value && /A4/i.test(program.name) &&
        lo[0]>=0 && lo[1]>=0 && hi[0]<=210 && hi[1]<=297){
      $("width").value=210;$("height").value=297;
    }
    updateTool();
  }
  function compute(){
    stop();
    if(!$("parameters").reportValidity()) return;
    if(model) model.terminate();
    cfg={compensate:$("compensate").checked,kind:$("kind").value,maxTexture:view.maxTexture};
    for (const id of ["width","height","thickness","originX","originY","diameter","tip","angle","pitch","clampOffset","camX","camY","camZ"])
      cfg[id]=+$(id).value;
    dirty=false;
    const line=shown??program.lines;
    shown=null;pending=false;target=null;framePixels=null;
    const plan=cfg.compensate && program.playback;
    review.start(cfg,plan);
    $("sourceMode").textContent=plan?(review.alternative()?"Оптимизация · ":"ServoEsJ · ")+plan.period+" мс"+(plan.lift?" · +"+plan.lift+" мм":""):"G-code";
    $("planNote").textContent=plan?"План потока с подводом, без ожидания оператора. Подача "+plan.speed+
      "%. "+(plan.liveStart?"Начало по снимку позы.":"Условная начальная поза."):"Время по подачам G-code, без подвода и разгонов.";
    $("stockSpec").textContent=[cfg.width,cfg.height,cfg.thickness].map(n=>fmt(n,1).replace(/,0$/,"")).join(" × ")+" мм";
    $("cutterSpec").textContent=(cfg.kind==="v"?"V"+cfg.angle+"°":cfg.kind==="ball"?"Сфера":"Плоская")+" · Ø "+fmt(cfg.diameter,3)+" мм";
    $("apply").textContent="Пересчитать";
    $("cinema").disabled=$("save").disabled=$("play").disabled=true;
    $("alert").hidden=true;
    $("warnings").textContent="";
    message("Строим поверхность…");
    const inline=$("worker-source");
    const path=inline?URL.createObjectURL(new Blob([inline.textContent],{type:"text/javascript"})):"material-worker.js?v=3";
    const worker=new Worker(path);
    model=worker;
    if(inline) URL.revokeObjectURL(path);
    worker.onerror=e=>{if(worker===model)failure(Error(e.message||"Не удалось загрузить расчёт фрезы"));};
    worker.onmessage=({data})=>{
      if(worker!==model) return;
      pending=false;
      if(data.error) return failure(Error(data.error));
      try {
        if(data.profile){profile=data.profile;entries=data.entries;duration=data.duration;highlight=data.highlight;}
        if(data.patch){
          const [x,y,w,h]=data.patch;
          for(let j=0;j<h;j++) framePixels.set(data.pixels.subarray(j*w,(j+1)*w),(j+y)*data.nx+x);
          data.pixels=framePixels;
        }else framePixels=data.pixels;
        // Apply every patch in sequence even if the operator has already sought further.
        if(dirty){message("");return;}
        if(target){send();return;}
        show(data);
        if(playing && clock>=duration)stop();
        else if(playing)timer=requestAnimationFrame(advance);
      } catch(e){failure(e);}
    };
    pending=true;
    const playback=plan?{data:plan.data,count:plan.count,period:plan.period}:null;
    worker.postMessage({program:{...program,playback},cfg,line});
  }
  function send(){
    if(!target||pending||dirty||!model)return;
    pending=true;
    if(!playing){
      $("save").disabled=true;
      $("cinema").disabled=$("play").disabled=true;
      const worker=model;
      setTimeout(()=>{if(worker===model && pending && !playing)message("Обновляем поверхность…");},300);
    }
    model.postMessage(target);target=null;
  }
  function seekTime(time){
    if(!Number.isFinite(time)||dirty||!model||!duration)return;
    stop();
    target={clock:Math.max(0,Math.min(duration,time)),line:0};
    $("position").value=target.clock/duration;
    send();
  }
  let savedPace;
  function cinema(){
    if(review.opened())review.close();
    if(reel){stop();return;}
    stop();
    if($("robotViewport").hidden)$("toggleArm").click();
    if($("split").classList.contains("expanded"))$("expandArm").click();
    $("wood").click();$("oblique").click();$("robotFit").click();
    const cut=highlight || {from:.45*duration,to:.55*duration};
    const centre=(cut.from+cut.to)/2;
    const half=Math.min(6,(cut.to-cut.from)*.46);
    const start=centre-half, end=centre+half;
    reel={time:0,start,end,scene:0};
    savedPace=$("pace").value;
    const opt=new Option("Авто","auto",true,true);opt.id="reelSpeed";$("pace").add(opt);
    $("pace").disabled=true;$("cinema").setAttribute("aria-pressed","true");
    playing=true;
    $("play").classList.add("playing");
    $("play").setAttribute("aria-label","Пауза");
    $("play").title="Остановить показ";
    target={clock:0,line:0};lastTick=performance.now();send();
  }
  function reelTime(dt) {
    const t=reel.time=Math.min(30,reel.time+dt);
    // Keep an identical clock for both canvases, including slow detail shots.
    const shot=t<11?0:t<14?1:t<18?2:3;
    if(shot!==reel.scene){
      if(shot===1&&!$("toolCam").disabled)$("toolCam").click();
      if(shot===2)$("macro").click();
      if(shot===3){$("robotFit").click();$("oblique").click();}
      reel.scene=shot;
    }
    return t<11?reel.start*t/11:t<18?reel.start+(reel.end-reel.start)*(t-11)/7:
      t>=30?duration:reel.end+(duration-reel.end)*(t-18)/12;
  }
  function advance(t){
    if(!playing || pending || dirty || !model)return;
    const dt=Math.max(.001,Math.min(.5,(t-lastTick)/1000));
    lastTick=t;
    target={clock:reel?reelTime(dt):Math.min(duration,clock+dt*Number($("pace").value)),line:0};
    send();
  }
  function seek(n){
    stop();
    if(!Number.isFinite(n)||dirty||!model)return;
    target={line:Math.max(0,Math.min(program.lines,Math.round(n)))};
    send();
  }
  function show(r) {
    shown=r.line;clock=r.elapsed;
    view.setData(r,cfg,playing);
    review.ready();
    message("");
    $("position").value=duration?clock/duration:1;
    if(document.activeElement!==$("line") || playing)$("line").value=r.line;
    $("cinema").disabled=$("play").disabled=!duration;
    $("save").disabled=false;
    $("position").disabled=$("line").disabled=$("end").disabled=false;
    $("previous").disabled=$("next").disabled=!entries.length;
    $("rate").textContent=fmt(r.speed,1)+" мм/с";
    paintTime();
    $("depth").textContent=fmt(r.peak)+" мм";
    $("volume").textContent=r.volume>=1000?fmt(r.volume/1000)+" см³":fmt(r.volume)+" мм³";
    $("groove").textContent=fmt(r.toolWidth,3)+" мм";
    $("area").textContent=fmt(r.area/100)+" см²";

    $("range").dataset.depth=fmt(r.ceiling)+" мм";
    if(!$("relief").classList.contains("selected")) $("range").textContent=$("range").dataset.depth;
    if(r.pose){
      const [line,rapid,,,,x,y,z]=r.pose;
      const dz=surface.height(x,y), known=surface.inside(x,y);
      $("motion").classList.toggle("rapid",!!rapid);
      $("motion").textContent=(line?(rapid?"Холостой ход":"Рабочий ход"):(clock>0?"Подвод":"Начало"))+
        (known?" · "+(z<dz?"Рез ":"Зазор ")+fmt(Math.abs(z-dz),3)+" мм":" · Вне замеров");
      $("toolXYZ").textContent="X "+fmt(x)+"   Y "+fmt(y)+"   Z в UCS "+fmt(z,3)+" мм";
    }
    $("resolution").textContent=fmt(r.nx,0)+" × "+fmt(r.ny,0)+" · шаг "+fmt(Math.max(r.dx,r.dy),3)+" мм";
    const warnings=[];
    if(surface.oz)warnings.push("Смещение нуля Z на "+fmt(surface.oz,3)+" мм учтено в резе");
    if(r.uncovered)warnings.push("Строка "+r.uncovered+" · След за границей замеров. Объём только в измеренной зоне");
    if(r.outside)warnings.push("Строка "+r.outside+" · След за краем заготовки");
    if(r.through)warnings.push("Строка "+r.through+" · Сквозной рез");
    if(r.rapid)warnings.push("Строка "+r.rapid+" · G0 в материале. Холостые ходы исключены");
    if(r.narrow)warnings.push("Есть следы уже шага сетки. Увеличьте детализацию");
    if(!r.area && !program.playback?.lift && r.line===program.lines)warnings.push("Материал не снят. Проверьте Z, XY и шаг сетки");
    $("warnings").textContent=warnings.join("\n");
    if(program.setup.notice)warnings.push(program.setup.notice);
    $("alert").hidden=!warnings.length;
    $("alert").textContent="Замечания · "+warnings.length;
    $("alert").title=warnings.join("\n");
  }
  async function init(){
    const embedded=$("program-data");
    if(embedded) program=JSON.parse(embedded.textContent);
    else {
      const params=new URLSearchParams(location.search);
      if(!params.has("name")||!params.has("digest"))throw Error("Откройте программу во фрезеровщике");
      const res=await fetch("/mill/api/material?"+params,{cache:"no-store"});
      program=await res.json();
      if(!res.ok || program.error || program.digest!==params.get("digest"))
        throw Error(program.error||"Программа изменилась. Откройте файл заново");
    }
    $("fileName").textContent=program.name;
    document.title=program.name+" · Симулятор 3D";
    setupPanel();defaults();
    try {view=materialView($("scene"),$("coords"),$("scale"),program.setup);}
    catch(e){throw Error("Не удалось открыть WebGL. Проверьте аппаратное ускорение браузера. "+e.message);}
    review=motionReview({program,view,stop,seekTime,compute,paintTime,fmt,stamp});
    $("parameters").oninput=markDirty;
    $("parameters").onsubmit=e=>{e.preventDefault();drawer(false);compute();};
    $("a4").onclick=()=>{
      $("width").value=210;$("height").value=297;
      $("originX").value=$("originY").value=0;
      markDirty();
    };
    $("topView").onclick=()=>setView("top");
    $("oblique").onclick=()=>setView("oblique");
    $("plus").onclick=()=>view.zoom(1.45);
    $("minus").onclick=()=>view.zoom(1/1.45);
    $("fit").onclick=()=>setView($("topView").classList.contains("selected")?"top":"oblique");
    $("wood").onclick=()=>heat(false);$("heat").onclick=()=>heat(true);
    $("relief").onclick=()=>heat(false,true);
    $("save").onclick=()=>{stop();view.save(program.name+"-"+shown+".png");};
    $("position").oninput=e=>seekTime(+e.target.value*duration);
    $("line").onchange=e=>{seek(+e.target.value);e.target.blur();};
    $("end").onclick=()=>seek(program.lines);
    $("previous").onclick=()=>seekTime(entries.findLast(t=>t<clock-.05)??0);
    $("next").onclick=()=>seekTime(entries.find(t=>t>clock+.001)??duration);
    $("cinema").onclick=cinema;
    $("play").onclick=()=>{
      if(playing)return stop();
      playing=true;
      $("play").classList.add("playing");
      $("play").title="Пауза (пробел)";
      $("play").setAttribute("aria-label","Пауза");
      lastTick=performance.now();
      if(clock>=duration){target={line:0,clock:0};send();}
      else timer=requestAnimationFrame(advance);
    };
    document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
    $("apply").disabled=false;
    compute();
  }
  init().catch(failure);
})();
