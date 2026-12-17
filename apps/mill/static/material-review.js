/* Simulation only. The review endpoint computes a fresh snapshot; never combine two jobs. */
"use strict";
function motionReview({program,view,stop,seekTime,compute,paintTime,fmt,stamp}){
  const $=id=>document.getElementById(id);
  const panel=$("reviewPanel"), toggle=$("analyze"),status=$("revStatus");
  const original=program.playback;
  let cfg,plan,geometry,worker,task,loading=false,gaps=false,mode="turns",signal;
  const labels={turns:"Повороты",plunges:"Погружения",jerk:"Рывок XYZ",response:"Отклик"};
  const cell=(tag,text,cls="")=>{
    const el=document.createElement(tag);el.className=cls;el.textContent=text;return el;
  };
  function reset(){
    worker?.terminate();worker=null;geometry=null;signal=null;
    view.bounds(false);view.motionMap(null);$("heatKey").hidden=true;
  }
  function close(){
    reset();panel.hidden=true;toggle.setAttribute("aria-expanded","false");
    $("split").classList.remove("reviewing","showRig");paintTime();
  }
  function summary(){
    const {rows,best}=original.review,base=rows[0],other=rows[best],alt=plan!==original;
    $("optimal").disabled=!best;
    $("optimal").classList.toggle("selected",alt);
    $("original").classList.toggle("selected",!alt);
    const dst=$("revSummary");dst.replaceChildren();
    const changes=cell("div","", "compare");
    changes.append(cell("span","План"),cell("b","До"),cell("b",best?"После":"Без замены"),cell("span","Δ"));
    for(const [key,name] of [["seconds","Время"],["turns","Поворот"],["plunges","Врезание"],["jerk","Пик XYZ"]]){
      const format=v=>key==="seconds"?stamp(v):fmt(v,0);
      const delta=base[key]?100*(other[key]/base[key]-1):0;
      changes.append(cell("span",name),cell("b",format(base[key])),cell("b",format(other[key])),
        cell("b",(delta>0?"+":"")+fmt(delta,1)+"%",delta>0?"warm":delta<0?"cool":""));
    }
    dst.append(changes,cell("small","Рывок в мм/с³ · Разгон "+fmt((alt?other:base).acc,0)+" мм/с²"));
    dst.append(cell("div",best?(alt?"Плавнее на изломах · только модель":"Найден вариант · только модель"):
      "В пределах +3% исходный план лучше или равен", "verdict"));
  }
  function jump(row,btn){
    if(row.tick===undefined)return;
    for(const b of $("revRows").children)b.classList.toggle("picked",b===btn);
    if($("split").classList.contains("single"))$("toggleArm").click();
    if($("split").classList.contains("expanded"))$("expandArm").click();
    seekTime(row.tick*plan.period/1000);
  }
  function eventButton(e,left,right,tone){
    const btn=cell("button","","revEvent");
    const id=e.line?"L"+e.line:"Подвод";
    btn.append(cell("span",left),cell("small",id),cell("b",right,tone));
    btn.title="Перейти · "+id+" · "+stamp(e.tick*plan.period/1000)+" · такт "+e.tick;
    btn.onclick=()=>jump(e,btn);
    $("revRows").append(btn);
  }
  function dynamicList(){
    const list=$("revRows");list.replaceChildren();
    const events=plan.events[mode]||[];
    if(!events.length)list.append(cell("small","Нет подходящих участков"));
    events.forEach((e,i)=>{
      const t=e.tick*plan.period/1000;
      eventButton(e,stamp(t)+","+String(Math.floor(e.tick*plan.period/10)%100).padStart(2,"0"),
        mode==="response"?fmt(e.value,1)+"%":fmt(e.value,0),i===0?"hot":"warm");
    });
  }
  function clearanceList(){
    const {rows,missing,firstMissing,overlap,total}=geometry;
    const sub=$("revSub");
    sub.replaceChildren(cell("div",overlap?"Перекрытие габаритов · "+fmt(overlap,0)+" тактов":
      missing?"Проверка неполная":"Перекрытий в модели нет",overlap||missing?"warning":"verdict"));
    sub.append(cell("small",fmt(total-missing,0)+" из "+fmt(total,0)+" поз · габариты условные"));
    const list=$("revRows");list.replaceChildren();
    if(firstMissing)eventButton(firstMissing,"Нет позы",fmt(missing,0)+" шт.","hot");
    for(const row of rows)eventButton(row,row.part+" / "+row.obstacle,fmt(row.gap,2)+" мм",
      row.gap<=0?"hot":row.gap<15?"warm":"cool");
    list.append(cell("small","Отрицательное значение означает пересечение коробок. Параметры оснастки можно изменить в настройках."));
  }
  function check(){
    if(worker||geometry)return;
    const inline=$("clearance-source");
    const path=inline?URL.createObjectURL(new Blob([inline.textContent],{type:"text/javascript"})):"material-clearance.js?v=4";
    const w=worker=new Worker(path);
    if(inline)URL.revokeObjectURL(path);
    function fail(msg){
      if(worker!==w)return;
      w.terminate();worker=null;
      status.textContent=msg||"Не удалось проверить зазоры";
    }
    w.onerror=e=>fail(e.message);
    w.onmessage=({data})=>{
      if(worker!==w)return;
      if(data.error)return fail(data.error);
      if(data.progress!=null){
        status.textContent="Проверяем зазоры · "+fmt(data.progress*100,0)+"%";return;
      }
      w.terminate();worker=null;geometry=data;
      status.textContent=data.overlap?"Возможное столкновение · см. зазоры":
        data.missing?"Часть поз не рассчитана · см. зазоры":"";
      status.classList.toggle("alarm",!!(data.overlap||data.missing));
      if(gaps){signal=data.profile;clearanceList();paintTime();}
    };
    w.postMessage({setup:program.setup,cfg,plan:{data:plan.data,count:plan.count}});
  }
  function map(){
    const scores=atob(plan.heat), bytes=atob(plan.data);
    const raw=new Uint8Array(bytes.length);
    for(let i=0;i<bytes.length;i++)raw[i]=bytes.charCodeAt(i);
    const packed=new Int32Array(raw.buffer);
    const xyz=[],levels=[];
    signal=new Uint8Array(900);
    const peaks=new Int32Array(900).fill(-1);
    for(let i=0;i<scores.length;i++){
      const v=scores.charCodeAt(i),bin=Math.floor(i*signal.length/scores.length);
      if(v>signal[bin]){signal[bin]=v;peaks[bin]=i;}
    }
    function mark(i,level){
      xyz.push(packed[i*4+1]/1e4+cfg.originX-cfg.width/2,packed[i*4+2]/1e4+cfg.originY-cfg.height/2,packed[i*4+3]/1e4+.25);
      levels.push(level);
    }
    // One point per time bin, then emphasize the selected family of events.
    // The global reference stays fixed when toggling between the two timings.
    for(let j=0;j<peaks.length;j++)if(signal[j]>=75)mark(peaks[j],signal[j]/255);
    for(const point of plan.events[mode]||[])mark(point.tick,2);
    view.motionMap({xyz,levels});
  }
  function draw(){
    summary();
    $("dynamic").classList.toggle("selected",!gaps);
    $("clearance").classList.toggle("selected",gaps);
    $("heatKey").hidden=gaps;
    $("split").classList.toggle("showRig",gaps);
    view.bounds(gaps);
    const sub=$("revSub"), plot=$("revPlot");
    sub.replaceChildren();plot.replaceChildren();$("revRows").replaceChildren();
    if(gaps){
      view.motionMap(null);signal=geometry?.profile;
      plot.textContent="Минимальные зазоры · выбери пару";
      if(geometry)clearanceList();
    }else{
      map();
      const {rows,best}=original.review,base=rows[0],active=rows[plan===original?0:best];
      for(const [i,hz] of [8,14,22].entries()){
        const bar=cell("div","","modeBar"), ratio=active.peak_mm[i]/(base.peak_mm[i]||1);
        const rail=cell("div",""), value=cell("i","");
        value.style.width=Math.min(100,ratio*100)+"%";rail.append(value);
        bar.append(cell("span",hz+" Гц"),rail,cell("b",fmt(100*ratio,1)+"%"));plot.append(bar);
      }
      plot.prepend(cell("small","Пик модельного отклика · от исходного"));
      const filter=cell("select","");
      filter.setAttribute("aria-label","Тип пика");filter.id="peakType";
      for(const [key,title] of Object.entries(labels))filter.add(new Option(title,key));
      filter.value=mode;
      filter.onchange=()=>{mode=filter.value;draw();};
      sub.append(filter,cell("small",mode==="response"?"% от пика":"Время · строка · пик"));
      dynamicList();
    }
    check();paintTime();
  }
  async function open(){
    stop();panel.hidden=false;toggle.setAttribute("aria-expanded","true");
    $("split").classList.add("reviewing");
    status.classList.remove("alarm");
    $("revContent").hidden=true;
    if(!plan){
      status.textContent=cfg?.compensate===false?"Для анализа верните поправку Z.":
        "Нужен план ServoEsJ. Выберите поток в панели фрезеровщика и откройте симулятор заново.";
      return;
    }
    try{
      if(!original.review){
        if($("program-data"))throw Error("Пересоберите автономный файл с анализом");
        status.textContent="Сравниваем варианты на всём пути…";
        if(!loading){
          loading=true;
          const params=new URLSearchParams(location.search);
          params.set("review","true");
          task=fetch("/mill/api/material?"+params,{cache:"no-store"}).then(async r=>{
            const data=await r.json();
            if(!r.ok||!data.playback?.review)throw Error(data.error||data.setup?.notice||"План недоступен");
            if(data.digest!==program.digest || JSON.stringify(data.setup)!==JSON.stringify(program.setup) ||
              data.playback.period!==original.period || data.playback.data!==original.data)
              throw Error("Установка или план изменились. Откройте просмотр заново.");
            Object.assign(original,data.playback);
          }).finally(()=>{loading=false;});
        }
        await task;
      }
      if(panel.hidden||!plan)return;
      status.textContent="";
      $("revContent").hidden=false;
      draw();
    }catch(e){status.textContent=e.message;}
  }
  toggle.onclick=()=>panel.hidden?open():close();
  $("revClose").onclick=close;
  $("dynamic").onclick=()=>{gaps=false;draw();};
  $("clearance").onclick=()=>{gaps=true;draw();};
  for(const id of ["original","optimal"])$(id).onclick=()=>{
    const choice=id==="original"?original:original.review.alternative;
    if(!choice||choice===program.playback)return;
    program.playback=choice;compute();
  };
  return {close,opened:()=>!panel.hidden,signal:()=>signal,alternative:()=>program.playback!==original,
    invalidate(){toggle.disabled=true;close();},
    start(config,p){
      cfg=config;plan=p;reset();toggle.disabled=true;
      if(!panel.hidden){$("revContent").hidden=true;status.textContent="Пересчёт…";}
    },
    ready(){
      if(original?.period===40){
        toggle.disabled=true;
        toggle.title="Частотное сравнение доступно для 10 и 20 мс";
        return;
      }
      if(toggle.disabled){toggle.disabled=false;if(!panel.hidden)open();}
    }};
}
