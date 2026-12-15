"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const fmt = (n,k=2) => n.toLocaleString("ru-RU",{minimumFractionDigits:k,maximumFractionDigits:k});
  let program, view, model, cfg, shown, requested, pending=false, playing=false, timer, dirty=false;
  const close=()=>parent.postMessage("close-material",location.origin);
  if (parent!==window) {
    $("close").hidden=false;
    $("close").onclick=close;
    document.addEventListener("keydown",e=>{if(e.key==="Escape") close();});
  }
  function stop(){
    playing=false;
    clearTimeout(timer);
    $("play").textContent="▶ Показать ход";
  }
  function message(text) {
    $("loading").hidden=!text;
    $("loading").textContent=text;
  }
  function failure(error) {
    stop(); pending=false;
    if(model) model.terminate();
    model=null;
    $("save").disabled=$("play").disabled=true;
    message(error.message || String(error));
  }
  let surface, midSegment=false;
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
    $("relief").hidden=$("followLabel").hidden=!m;
    $("toggleArm").onclick=()=>{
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
    stop(); dirty=true;
    updateTool();
    $("apply").textContent="Пересчитать изменения";
    $("warnings").textContent="Показан предыдущий расчёт. Примените изменения.";
    $("save").disabled=$("play").disabled=true;
    $("position").disabled=$("line").disabled=$("end").disabled=true;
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
    $("position").max=$("line").max=program.lines;
    $("lines").textContent="/ "+fmt(program.lines,0);
    requested=program.lines;
    updateTool();
  }
  function compute(){
    stop();
    if(!$("parameters").reportValidity()) return;
    if(model) model.terminate();
    cfg={compensate:$("compensate").checked,kind:$("kind").value,maxTexture:view.maxTexture};
    for (const id of ["width","height","thickness","originX","originY","diameter","tip","angle","pitch"])
      cfg[id]=+$(id).value;
    dirty=false;
    shown=null; pending=false;
    $("apply").textContent="Пересчитать";
    $("save").disabled=$("play").disabled=true;
    $("warnings").textContent="";
    message("Строим поверхность…");
    const inline=$("worker-source");
    const path=inline?URL.createObjectURL(new Blob([inline.textContent],{type:"text/javascript"})):"material-worker.js?v=2";
    const worker=new Worker(path);
    model=worker;
    if(inline) URL.revokeObjectURL(path);
    worker.onerror=e=>{if(worker===model)failure(Error(e.message||"Не удалось загрузить расчёт фрезы"));};
    worker.onmessage=({data})=>{
      if(worker!==model) return;
      pending=false;
      if(data.error) return failure(Error(data.error));
      try {
        shown=data.line;
        midSegment=data.advanced && data.distance<data.length;
        if(playing) requested=shown;
        else if(data.advanced && requested===data.from)requested=shown;
        if(!dirty) show(data);
        else message("");
        if(!dirty && requested!==shown) schedule();
        else if(playing && data.distance>=data.length) stop();
        else if(playing) timer=setTimeout(()=>schedule(false,+$("pace").value),45);
      } catch(e) {failure(e);}
    };
    schedule(true);
  }
  function schedule(start=false,advance=0){
    if(!model || dirty || pending || (!advance && requested===shown && !midSegment)) return;
    pending=true;
    $("save").disabled=true;
    model.postMessage(start?{program,cfg,line:requested}:{line:requested,advance});
  }
  function seek(n){
    if(!Number.isFinite(n)||dirty||!model) return;
    requested=Math.max(0,Math.min(program.lines,Math.round(n)));
    $("position").value=$("line").value=requested;
    schedule();
  }
  function show(r) {
    view.setData(r,cfg);
    message("");
    $("position").value=$("line").value=r.line;
    $("play").disabled=false;
    $("save").disabled=false;
    $("position").disabled=$("line").disabled=$("end").disabled=false;
    $("depth").textContent=fmt(r.peak)+" мм";
    $("volume").textContent=r.volume>=1000?fmt(r.volume/1000)+" см³":fmt(r.volume)+" мм³";
    $("groove").textContent=fmt(r.toolWidth,3)+" мм";
    $("area").textContent=fmt(r.area/100)+" см²";
    $("pct").textContent=fmt(100*r.line/program.lines,0)+" %";
    $("range").dataset.depth=fmt(r.ceiling)+" мм";
    if(!$("relief").classList.contains("selected")) $("range").textContent=$("range").dataset.depth;
    if(r.pose){
      const [line,rapid,,,,x,y,z]=r.pose;
      const dz=surface.height(x,y), known=surface.inside(x,y);
      $("motion").classList.toggle("rapid",!!rapid);
      $("motion").textContent=(line?(rapid?"Холостой ход":"Рабочий ход"):"Начало")+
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
    if(!r.area && r.line===program.lines)warnings.push("Материал не снят. Проверьте Z, XY и шаг сетки");
    $("warnings").textContent=warnings.join("\n");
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
    document.title=program.name+" · Снятие материала";
    setupPanel();defaults();
    try {view=materialView($("scene"),$("coords"),$("scale"),program.setup);}
    catch(e){throw Error("Не удалось открыть WebGL. Проверьте аппаратное ускорение браузера. "+e.message);}
    $("parameters").oninput=markDirty;
    $("parameters").onsubmit=e=>{e.preventDefault();compute();};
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
    $("save").onclick=()=>view.save(program.name+"-"+shown+".png");
    $("position").oninput=e=>{stop();seek(+e.target.value);};
    $("line").onchange=e=>{stop();seek(+e.target.value);};
    $("end").onclick=()=>{stop();seek(program.lines);};
    $("play").onclick=()=>{
      if(playing) return stop();
      playing=true;$("play").textContent="Ⅱ Пауза";
      if(requested===program.lines && !midSegment)seek(0);
      else schedule(false,+$("pace").value);
    };
    $("apply").disabled=false;
    compute();
  }
  init().catch(failure);
})();
