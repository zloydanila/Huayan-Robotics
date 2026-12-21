/* Preparation and Ferret overlays. Expansion requires confirmation. Motion starts separately. */
window.MillPrep = function (actions) {
  "use strict";
  const {api, send, open, list, setTab} = actions;
  const $ = id => document.getElementById(id);
  const fmt = (n, digits=1) => Number(n).toFixed(digits).replace(".", ",");
  let program, comparison, saved, comparing = false, blocked = true;
  let photo, observation, stockRev, requestId = 0, stockLoading = false;

  function note(id, text, cls="") {
    $(id).textContent = text;
    $(id).className = cls;
  }
  function metrics(id, entries) {
    $(id).hidden = !entries.length;
    $(id).replaceChildren(...entries.map(([value, name]) => {
      const row = document.createElement("div"), b = document.createElement("b");
      b.textContent = value;
      row.append(b, name);
      return row;
    }));
  }
  function cuts(ctx, project, color, width) {
    if (!program || !program.ok) return;
    ctx.beginPath();
    for (const path of program.paths) {
      if (path.kind !== "cut") continue;
      path.pts.forEach(([x, y], i) => {
        const [u,v] = project(x,y);
        if (!i) ctx.moveTo(u,v);
        else ctx.lineTo(u,v);
      });
    }
    ctx.lineWidth = width;
    ctx.strokeStyle = color;
    ctx.stroke();
  }
  // Cache only the cut lines. Heights and contact markers can change on each poll.
  let ink, inkKey;
  function outline(ctx, p, zero, w, h) {
    const row = $("sf-outline-row");
    row.hidden = !(p.scan && program && program.ok && program.digest && program.digest === p.digest &&
      program.paths && program.thinned === 1 && zero && zero.length >= 2 && p.views);
    if (row.hidden || !$("sf-outline").checked) return;
    const dx = p.x[1]-p.x[0], dy = p.y[1]-p.y[0];
    const key = [p.digest,zero[0],zero[1],p.x[0],p.y[0],dx,dy,w,h].join("/");
    if (key !== inkKey) {
      ink = document.createElement("canvas");
      ink.width = ctx.canvas.width;
      ink.height = ctx.canvas.height;
      cuts(ink.getContext("2d"), (x,y) => [
        68 + ((x + zero[0] - p.x[0])/dx + .5)*w,
        31 + (p.y.length - .5 - (y + zero[1] - p.y[0])/dy)*h
      ], "rgba(255,255,255,.82)", 1.15);
      inkKey = key;
    }
    ctx.drawImage(ink,0,0);
  }
  function route(id, edges, color) {
    const canvas = $(id), ctx = canvas.getContext("2d");
    ctx.clearRect(0,0,canvas.width,canvas.height);
    if (!program || !program.ok || !edges) {
      ctx.fillStyle = "#90a8be"; ctx.font = "24px sans-serif"; ctx.textAlign = "center";
      ctx.fillText(!program ? "Нет файла" : "Нет сравнения",270,220);
      return;
    }
    const [[a,b],[c,d]] = program.cut_bounds || program.bounds;
    const k = Math.min(484/Math.max(c-a,1),410/Math.max(d-b,1));
    const xy = (x,y) => [270+k*(x-(a+c)/2),230-k*(y-(b+d)/2)];
    cuts(ctx,xy,"#b2d1f87d",1.3);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.7;
    ctx.beginPath();
    for (const [x0,y0,x1,y1] of edges) {
      ctx.moveTo(...xy(x0,y0)); ctx.lineTo(...xy(x1,y1));
    }
    ctx.stroke();
  }
  function comparePlots() {
    const m = comparison && comparison.metrics;
    $("opt-a").textContent = m ? "До · " + fmt(m.before_mm) + " мм" : "Исходный";
    $("opt-b").textContent = m ? "После · " + fmt(m.after_mm) + " мм" : "Предложенный";
    route("opt-before", comparison ? comparison.before : [], "#ffb065");
    route("opt-after", comparison && comparison.after, "#54efcc");
    metrics("opt-result", m ? [["−"+fmt(m.saved_pct)+"%", "Холостой путь XY"],
      [fmt(m.saved_mm)+" мм","Сокращение пути"],[m.strokes,"Штрихов"]] : []);
  }

  $("prep-upload").onclick = () => $("file").click();
  $("prep-a4").onclick = () => open("Gerb_A4_V30.nc",false);
  async function optimize(save) {
    const original = program;
    if (blocked || comparing || !original || !original.ok) return;
    const body = {name:original.name,digest:original.digest};
    if (save) {
      if (!comparison || !comparison.metrics.changed || saved) return;
      if (!window.confirm("Это однопроходная гравировка с независимыми штрихами? Проверьте, что вся плоскость переходов Z " +
          fmt(comparison.metrics.clearance_mm,3)+" мм свободна с учётом фрезы и оснастки. Сохранить отдельный файл?")) return;
      body.confirmed = true;
      body.candidate = comparison.candidate;
    }
    comparing = true;
    note("opt-note", save ? "Перепроверяю исходник и копию…" : "Сравниваю порядок штрихов и проверяю все резы…");
    try {
      const d = await api("POST","/optimize",body);
      if (d.error) throw new Error(d.error);
      if (program !== original) return;
      if (save) {
        saved = d;
        list();
        note("opt-note", "Создан файл «"+saved.name+"». Исходная программа по-прежнему выбрана. После смены файла заново измерьте Z и проверьте путь.", "good");
      } else {
        comparison = d;
        saved = null;
        comparePlots();
        note("opt-note", d.metrics.changed ?
          "Перемещено штрихов " + d.metrics.moved + ". Цветом показаны холостые переходы между ними. Процент относится к длине XY, время цикла зависит от разгона и торможения." :
          "Более короткий порядок не найден. Копия не нужна.");
      }
    } catch (e) {
      if (program === original) {
        comparison = null;
        comparePlots();
        note("opt-note",e.message,"problem");
      }
    } finally { comparing = false; }
  }
  $("opt-preview").onclick = () => optimize(false);
  $("opt-save").onclick = () => optimize(true);
  $("opt-open").onclick = () => {
    if (!saved || blocked) return;
    const copy = saved;
    if (!window.confirm("При открытии копии карта Z и проверка пути будут сброшены. Открыть «"+copy.name+"»?")) return;
    open(copy.name, false, copy.digest);
    setTab("mill");
  };

  // Show the framing examples in place of the first image, then keep them
  // available without covering the real photograph or the failure message.
  const guide = document.createElement("span");
  guide.className = "stock-guide";
  guide.innerHTML = `
    <strong>Как снять заготовку</strong>
    <span class="stock-examples">
      <span class="good">✓ Все 4 края</span>
      <span class="problem">× Нет фона</span>
      <span class="problem">× Один край</span>
    </span>
    <span>Один прямоугольник выступает над подложкой минимум на <b>5 мм</b>. Вокруг видна полоса плоской подложки со всех сторон.</span>`;
  $("stock-placeholder").replaceChildren(guide);
  $("stock-setup").textContent = "Пропустить → UCS";
  const framing = document.createElement("details");
  framing.className = "stock-help";
  framing.innerHTML = "<summary>Как снять заготовку</summary>";
  framing.hidden = true;
  $("stock-view").parentElement.after(framing);

  function drawStock() {
    const canvas = $("stock-view"), ctx = canvas.getContext("2d");
    ctx.clearRect(0,0,canvas.width,canvas.height);
    $("stock-placeholder").hidden = !!photo;
    if (observation) {
      if (guide.parentElement !== framing) framing.append(guide);
      framing.hidden = !!observation.busy;
      $("stock-setup").textContent = photo && observation.result ? "К настройке UCS →" : "Пропустить → UCS";
    }
    note("stock-fit", "");
    if (!photo) return;
    canvas.width = photo.naturalWidth;
    canvas.height = photo.naturalHeight;
    ctx.drawImage(photo,0,0);
    const d = observation.result;
    if (!d) return;
    const corners = d.corners_px;
    const scale = canvas.width/960;
    ctx.lineWidth = 3*scale;
    ctx.strokeStyle = "#52ffcb";
    ctx.beginPath();
    corners.forEach(([u,v],i) => i ? ctx.lineTo(u,v) : ctx.moveTo(u,v));
    ctx.closePath(); ctx.stroke();
    if (program && program.ok && program.cut_bounds) {
      const [[x0,y0],[x1,y1]] = program.cut_bounds;
      const w = x1-x0, h = y1-y0;
      const margin = (w,h) => Math.min(d.width_mm-w,d.height_mm-h)/2;
      const rotate = margin(h,w) > margin(w,h);
      const gap = rotate ? margin(h,w) : margin(w,h);
      if (gap < 0) {
        note("stock-fit", "Габариты резания превышают размеры детали даже с поворотом на 90°.", "problem");
      } else {
        // Interpolate on the measured plane, then project perspectively via the corner depths.
        cuts(ctx, (x,y) => {
          const X = x-(x0+x1)/2, Y = y-(y0+y1)/2;
          const u = .5+(rotate ? -Y : X)/d.width_mm, v = .5+(rotate ? X : Y)/d.height_mm;
          const weights = [(1-u)*(1-v),u*(1-v),u*v,(1-u)*v].map((k,i)=>k*d.corners_camera_mm[i][2]);
          const sum = weights.reduce((s,n)=>s+n,0);
          return [0,1].map(a=>weights.reduce((s,k,i)=>s+corners[i][a]*k,0)/sum);
        }, "#042f52", 1.55*scale);
        note("stock-fit", "Примерка по центру"+(rotate ? " с поворотом на 90°" : "")+
          ". До кромки от оси фрезы ≈ "+fmt(gap)+" мм. Радиус и прижимы не учтены. Положение программы не меняется.");
      }
    }
    const order = observation.base ? observation.base.corner_indices : [0,1,2,3];
    order.forEach((j,i) => {
      const [x,y] = corners[j];
      ctx.fillStyle = "#53ffcc"; ctx.beginPath(); ctx.arc(x,y,15*scale,0,Math.PI*2); ctx.fill();
      ctx.fillStyle = "#102332"; ctx.font = "bold "+18*scale+"px sans-serif";
      ctx.textBaseline = "middle"; ctx.textAlign = "center"; ctx.fillText([1,2,4,3][i],x,y);
    });
  }

  function showStock(data) {
    const ticket = ++requestId;
    observation = data;
    photo = null;
    drawStock();
    metrics("stock-values",[]);
    const d = data.result, b = data.base;
    $("stock-source").textContent = data.example ? "Модель А4" : "Ferret · снимок";
    $("stock-source").className = "rs-tag "+(data.example ? "warn" : "info");
    $("stock-placeholder").textContent = data.busy ? "Сбор глубины и ИК…" : "Кадр отсутствует";
    if (data.busy) { note("stock-note","Не двигайте руку и деталь. Для отмены нажмите СТОП."); return; }
    note("stock-note", data.error || "", data.error ? "problem" : "");
    if (!data.image && !data.jpeg) return;
    const img = new Image();
    img.onload = function() {
      if (ticket !== requestId) return;
      photo = img;
      drawStock();
      if (!d) return;
      metrics("stock-values",[[fmt(d.width_mm)+" × "+fmt(d.height_mm),"Стороны в кадре, мм"],
        [fmt(d.angle_deg)+"°","Угол в кадре"],[fmt(d.tilt_deg)+"°","Наклон к камере"],
        [fmt(d.coverage_pct)+"%","Глубина в контуре"],[fmt(d.relief_mm,2)+" мм","Рельеф P95−P5"],[fmt(d.step_mm)+" мм","Над фоном"]]);
      const base = b ? ({wall:"Стена",table:"Пол или стол",inclined:"Наклонная плоскость"})[b.kind] +
        ". Угол относительно осей детали " + fmt(b.angle_deg) + "°. " : (data.base_error || "Углы пронумерованы относительно кадра")+". ";
      note("stock-note",base+"Сверьте контур. Это оценка по снимку, без записи UCS и нуля."+
        (b ? " Размеры по осям детали ≈ "+fmt(b.width_mm)+" × "+fmt(b.height_mm)+" мм. Поворот листа не переносится в мастер автоматически." : ""));
    };
    img.onerror = () => { if (ticket === requestId) note("stock-note","Снимок недоступен. Повторите съёмку.","problem"); };
    img.src = data.jpeg || "/mill/api/stock/"+data.rev+".jpg";
  }
  $("stock-capture").onclick = () => {
    if (blocked) return;
    send("stock_capture");
  };
  $("stock-demo").onclick = async () => {
    const ticket = ++requestId;
    stockLoading = true;
    try {
      const d = await api("GET","/demo/stock");
      if (ticket === requestId) showStock(d);
    } catch (e) { if (ticket === requestId) note("stock-note",e.message,"problem"); }
    finally { stockLoading = false; }
  };

  const validXY = a => Array.isArray(a) && a.length === 2 && a.every(Number.isFinite);
  function fullPreview(p, zero) {
    return Number.isSafeInteger(p.rev) && Array.isArray(zero) && zero.length === 3 && zero.every(Number.isFinite) &&
      program && program.ok && p.digest && p.digest === program.digest && program.thinned === 1 &&
      Array.isArray(program.paths) && program.paths.some(path=>path.kind === "cut" && path.pts.length > 1);
  }
  function matches(p, zero, fit) {
    return fullPreview(p, zero) && Array.isArray(fit.zero) && fit.zero.length === 3 &&
      zero.every((value,i)=>value === fit.zero[i]);
  }
  function extensionFor(fit) {
    const ext = fit.extension;
    if (!ext || fit.status !== "preview" || fit.inside_ucs !== false || !fit.grid ||
        !validXY(fit.target) || !validXY(fit.delta) || !fit.corners || fit.corners.length !== 4 ||
        !fit.corners.every(validXY)) return null;
    if (ext.status === "blocked") return ext;
    if (!["rescan","touch","confirm"].includes(ext.status) || !Array.isArray(ext.targets) ||
        !ext.targets.length || ext.targets.some(t=>![2,3,4].includes(t.n) || !validXY(t.xy)) ||
        new Set(ext.targets.map(t=>t.n)).size !== ext.targets.length) return null;
    if (ext.status === "rescan" && (!Array.isArray(ext.extra) || !ext.extra.length ||
        ext.extra.some(t=>!validXY([t.x,t.y])))) return null;
    return ext;
  }

  // Check again when a plan is returned, including after opening another program.
  function canStartExtension(p, zero) {
    const g = p.guide, q = p.scan && p.scan.quality, fit = q && q.placement;
    if (!g || g.active || p.scanning || p.ready || p.applicable) return false;
    if (!Array.isArray(g.stops) || !g.stops.length) return false;
    if (g.extension === "survey") return p.scan && p.scan.outside_ucs && g.scan && !p.error && fullPreview(p,zero);
    if (!p.views || !p.error ||
        !fit || q.state !== "blocked" || !matches(p, zero, fit)) return false;
    const ext = extensionFor(fit);
    if (!ext || ext.status !== g.extension) return false;
    if (ext.status === "rescan") return g.scan && g.rescan &&
      g.stops.filter(t=>t[0]==="frame").length === ext.extra.length;
    return ext.status === "touch" && g.control && Number.isFinite(g.clearance) &&
      g.clearance >= 20 && g.clearance <= 80 && Array.isArray(g.corner_ids) &&
      g.stops.length === ext.targets.length && g.corner_ids.length === g.stops.length &&
      g.corner_ids.every((n,i)=>n===ext.targets[i].n && g.stops[i][0] === "contact" &&
        ext.targets[i].xy.every((v,k)=>v === g.stops[i][1][k]));
  }

  // One scale for both panels, including the sampled rim beyond the original map.
  let fitKey;
  function fitPlot(fit, key, targets, extra) {
    if (fitKey === key) return;
    const canvas = $("sf-fit-canvas"), ctx = canvas.getContext("2d");
    const {x,y,mask} = fit.grid, dx = x[1]-x[0], dy = y[1]-y[0];
    const half = canvas.width/2, height = canvas.height;
    const [left,bottom,right,top] = fit.bounds;
    const [sx,sy] = fit.delta;
    const corners = fit.corners || [];
    const points = [...corners,...targets.map(t=>t.xy),...extra.map(t=>[t.x,t.y])];
    const u = points.map(pt=>pt[0]), v = points.map(pt=>pt[1]);
    const xmin = Math.min(x[0]-dx/2,left,left+sx,...u);
    const xmax = Math.max(x[x.length-1]+dx/2,right,right+sx,...u);
    const ymin = Math.min(y[0]-dy/2,bottom,bottom+sy,...v);
    const ymax = Math.max(y[y.length-1]+dy/2,top,top+sy,...v);
    const scale = Math.min((half-48)/(xmax-xmin),(height-48)/(ymax-ymin));
    const colors = ["#202f41","#315c6b","#72599d","#efba55","#b05f72"];
    ctx.clearRect(0,0,canvas.width,height);
    [fit.zero,fit.target].forEach(([zx,zy],k)=>{
      const X = a => (k+.5)*half + (a-(xmax+xmin)/2)*scale;
      const Y = b => height/2 - (b-(ymax+ymin)/2)*scale;
      mask.forEach((row,j)=>{
        for (let i=0; i<row.length; i++) {
          ctx.fillStyle = colors[row[i]];
          ctx.fillRect(X(x[i]-dx/2),Y(y[j]+dy/2),dx*scale+.5,dy*scale+.5);
        }
      });
      if (corners.length === 4) {
        ctx.beginPath();
        corners.forEach(([a,b],i)=>i ? ctx.lineTo(X(a),Y(b)) : ctx.moveTo(X(a),Y(b)));
        ctx.closePath();
        ctx.setLineDash([10,7]);
        ctx.strokeStyle = "#ffdd8a"; ctx.lineWidth = 2.2;
        ctx.stroke();
        ctx.setLineDash([]);
      }
      cuts(ctx,(a,b)=>[X(a+zx),Y(b+zy)],k ? "#73f5d2" : "#fff",1.3);
      if (k && targets.length) {
        const proposed = corners.slice();  // contour order 1, 2, 4, 3
        targets.forEach(t=>{ proposed[[1,2,4,3].indexOf(t.n)] = t.xy; });
        ctx.beginPath();
        proposed.forEach(([a,b],i)=>i ? ctx.lineTo(X(a),Y(b)) : ctx.moveTo(X(a),Y(b)));
        ctx.closePath();
        ctx.strokeStyle = "#77c7ff";
        ctx.lineWidth = 3;
        ctx.stroke();
        function badge(a,b,text,color) {
          ctx.fillStyle = color;
          ctx.fillRect(X(a)-17,Y(b)-16,34,32);
          ctx.fillStyle = "#102031";
          ctx.fillText(text,X(a),Y(b));
        }
        ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.font = "bold 22px sans-serif";
        extra.forEach((f,i)=>badge(f.x,f.y,"К"+(i+1),"#ffda8b"));
        targets.forEach(t=>badge(t.xy[0],t.xy[1],String(t.n),"#77c7ff"));
      }
    });
    fitKey = key;
  }

  function placement(p, free, zero) {
    const q = p.scan && p.scan.quality, fit = q && q.placement;
    const box = $("sf-fit"), plot = $("sf-fit-plot"), button = $("sf-fit-apply");
    const plan = $("sf-extend"), expand = $("sf-expand");
    plot.hidden = $("sf-extension").hidden = $("sf-frame-key").hidden = $("sf-new-key").hidden = true;
    for (const b of [button, plan, expand]) {
      b.disabled = b.hidden = true;
      b.onclick = null;
    }
    box.hidden = !fit || !p.views || p.scanning || !!(p.guide && p.guide.active) ||
      p.ready || p.applicable || !p.error || q.state !== "blocked";
    if (box.hidden) return;
    const match = matches(p, zero, fit);
    const show = match && fit.grid && validXY(fit.target) && validXY(fit.delta);
    const offer = show && fit.status === "offer" && fit.inside_ucs && fit.corners &&
      fit.corners.length === 4 && fit.missing === 0 && fit.conflicts === 0 && fit.single === 0;
    box.className = offer ? "offer" : "";
    note("sf-fit-title",offer ? "Предложение Ferret" : show ? "Только примерка" : "Сдвиг не подтверждён");
    note("sf-fit-reason",match || fit.status === "unavailable" ? fit.reason : "Сверьте ноль и откройте полный предпросмотр той же программы.");
    $("sf-fit-xy").hidden = $("sf-fit-limit").hidden = plot.hidden = !show;
    note("sf-fit-counts",show && (fit.missing || fit.conflicts || fit.single) ?
      "Без данных "+fit.missing+" · спорных "+fit.conflicts+" · по одному кадру "+fit.single : "");
    if (!show) return;
    const signed = n => (n>0 ? "+" : "") + fmt(n,2);
    const xy = pair => "X "+fmt(pair[0],3)+"  Y "+fmt(pair[1],3)+" мм";
    const delta = "ΔX "+signed(fit.delta[0])+" · ΔY "+signed(fit.delta[1])+" мм";
    note("sf-fit-delta",delta);
    note("sf-fit-target",(offer ? "Новый ноль в UCS" : "Примерка в UCS")+" · "+xy(fit.target));
    const ext = extensionFor(fit);
    const targets = ext && ext.status !== "blocked" ? ext.targets : [];
    const extra = ext && ext.status === "rescan" ? ext.extra : [];
    $("sf-new-key").hidden = !targets.length;
    $("sf-frame-key").hidden = !extra.length;
    fitPlot(fit, [p.rev,p.digest,...fit.zero,...fit.target,ext && ext.status].join("/"), targets, extra);
    if (ext) {
      const confirm = ext.status === "confirm", touch = ext.status === "touch";
      note("sf-fit-title", confirm ? "Подтвердите границы UCS" : "Примерка за пределами UCS");
      note("sf-fit-reason",Number.isFinite(fit.outside_mm) ?
        "Выход за контур на "+fmt(fit.outside_mm,2)+" мм. "+ext.reason : ext.reason);
      if (!targets.length || p.guide) return;
      $("sf-extension").hidden = false;
      const title = confirm ? "Новые углы измерены" : touch ? "Осталось подтвердить касания" :
        "Досъёмка · кадров " + extra.length;
      note("sf-extension-title", title);
      const points = targets.map(t=>"Угол "+t.n+"   ·   "+xy(t.xy)).join("\n");
      const tilt = confirm && Number.isFinite(ext.tilt_deg) && Number.isFinite(ext.z4_mm) ?
        "\nНаклон "+fmt(ext.tilt_deg,2)+"° · Z угла 4 "+fmt(ext.z4_mm,2)+" мм" : "";
      const frames = extra.map((f,i)=>"\nК"+(i+1)+"   ·   "+xy([f.x,f.y])).join("");
      note("sf-extension-details", points + frames + tilt);
      note("sf-extension-note",confirm ? "Отмена через «Начать заново». Исходные углы сохранятся." :
        "Расчёт без движения. Проверьте маршрут и отдельно подтвердите запуск.");
      const action = confirm ? expand : plan;
      const move = fit.delta.some(v=>v!==0);
      action.textContent = confirm ? (move ? "Расширить UCS и сдвинуть XY…" : "Расширить UCS…") :
        touch ? "Рассчитать касания" : "Рассчитать досъёмку";
      action.hidden = action.disabled = !free || blocked;
      if (action.disabled) return;
      const rev = p.rev;
      action.onclick = () => {
        if (action.disabled) return;
        if (confirm && !window.confirm("Применить расширенные границы UCS?\n"+points+tilt+
            "\nПлоскость может измениться по новым касаниям.\n"+delta+
            "\nНоль программы  "+xy(fit.target)+" · Z остаётся "+fmt(fit.zero[2],3)+" мм.\n"+
            "Заготовка не сдвинулась, крепления камеры и фрезы не менялись? При изменениях отмените и начните заново.\n"+
            "Робот не двинется. Система пересчитает кадры в новой UCS и при необходимости предложит досъёмку. "+
            "Примените проверенную карту Z вручную и повторите проверку пути.")) return;
        const height = $("walk-height");
        if (touch && (!height.reportValidity() || !(+height.value >= 20 && +height.value <= 80))) return;
        action.disabled = true;
        if (confirm) send("surface_expand", {rev,x:fit.target[0],y:fit.target[1]});
        else send("surface_extend", {rev,clearance:touch ? +height.value : 20});
      };
      return;
    }
    button.hidden = !offer;
    button.disabled = !offer || !free || blocked || !!p.guide;
    if (button.disabled) return;
    const args = {rev:p.rev, x:fit.target[0], y:fit.target[1]};
    button.onclick = () => {
      if (button.disabled || !window.confirm("Сдвинуть ноль программы в осях детали?\n"+
          delta+"\nСейчас  "+xy(fit.zero)+"\nПосле переноса  "+xy(fit.target)+
          "\nZ остаётся "+fmt(fit.zero[2],3)+" мм. Робот не двинется.\n"+
          "Карта Z и проверка пути сбросятся. Повторите скан и проверку перед запуском.")) return;
      button.disabled = true;
      send("surface_shift", args);
    };
  }

  function canStartReuse(p, zero) {
    const g = p.guide, scan = p.scan, q = scan && scan.quality;
    return !!(g && g.reuse && g.rescan && g.scan && !g.extension && !g.active &&
      scan && scan.reuse && scan.reuse.frames > 0 && !scan.reuse.reason && !scan.reuse.pending &&
      q && q.can_rescan && Array.isArray(q.extra) && q.extra.length > 0 &&
      q.extra.every(f=>f && validXY([f.x,f.y])) &&
      Array.isArray(g.stops) && g.stops.filter(t=>t[0]==="frame").length === q.extra.length &&
      !p.scanning && !p.ready && !p.applicable && fullPreview(p, zero));
  }

  function reuseSummary(p) {
    const reuse = p.scan && p.scan.reuse, g = p.guide;
    $("sf-reuse").hidden = !reuse || !!reuse.pending;
    if ($("sf-reuse").hidden) return;
    note("sf-reused", reuse.frames);
    note("sf-added", reuse.added);
    note("sf-planned", g && g.reuse ? g.stops.filter(t=>t[0]==="frame").length : 0);
    $("sf-reuse-reason").hidden = !reuse.reason;
    note("sf-reuse-reason", reuse.reason || "");
  }

  function quality(p, free, zero) {
    reuseSummary(p);
    placement(p, free, zero);
    const scan = p.scan, q = scan && scan.quality, v = scan && scan.verification;
    $("sf-quality").hidden = !q || !p.views || !!(p.guide && p.guide.active);
    if ($("sf-quality").hidden) return;
    const compared = Math.max(0, q.measured - q.single);
    const consistent = q.consistent == null ? "" :
      q.stitch && q.stitch.connected === false ? "\nНет общего перекрытия для сшивки" :
      !compared ? "\nНет повторных измерений в полосе реза" :
      "\nПовторно измерено "+compared+" из "+q.path_nodes+" · без расхождений "+Math.max(0, q.consistent - q.single);
    note("sf-coverage", "Полоса реза с данными · "+fmt(q.coverage,2)+"% · "+q.measured+" из "+q.path_nodes+consistent,
      q.weak || q.conflict || q.edge_error || (q.material_edge && q.material_edge.blocked) ? "problem" : "");
    const warnings = ["По одному кадру "+q.single, "без опоры "+q.weak, "расхождений "+q.conflict];
    const edge = q.material_edge;
    if (edge) {
      warnings.unshift("Исключено в полосе реза · ниже материала " + edge.off_band + " · у кромки " + edge.kerb_band);
      if (edge.blocked && edge.bounds_mm) {
        const [x0, y0, x1, y1] = edge.bounds_mm;
        warnings.unshift("Проблемные опоры Z в UCS · X " + fmt(x0) + "…" + fmt(x1) + " · Y " + fmt(y0) + "…" + fmt(y1) + " мм");
      }
    }
    const st = q.stitch, worst = st && st.worst;
    if (st && st.shift_blocked) {
      warnings.unshift("Поправка целого кадра №" + st.max_shift_frame + " по Z " +
        fmt(st.max_shift_mm, 2) + " мм по модулю при пределе " + fmt(st.shift_limit_mm, 1) + " мм");
    }
    if (q.conflict && worst) warnings.push("Локальный разброс после сшивки до "+
      (Number(st.peak_mm.toFixed(3)) <= st.limit_mm ? "чуть больше "+fmt(st.limit_mm,2) : fmt(st.peak_mm,3))+
      " мм при допуске "+fmt(st.limit_mm,2)+
      " мм. Кадры "+worst.frames.join(" и ")+", X "+fmt(worst.x)+" Y "+fmt(worst.y)+" мм");
    if (scan.reuse && scan.reuse.source) warnings.push("Исходный скан "+scan.reuse.source);
    if (q.scan_id) warnings.push((scan.reuse ? "Досъёмка " : "Скан ")+q.scan_id);
    $("sf-rescan").textContent = q.conflict && !scan.reuse ? "Рассчитать повтор ракурсов" : "Рассчитать досъёмку";
    if (q.edge_missing) warnings.push("вне опоры у кромки "+q.edge_missing);
    note("sf-quality-note", warnings.join(" · ")+(q.note && q.note !== p.error ? ". "+q.note : "")+
      (q.extra.length ? ". Дополнительных кадров "+q.extra.length : "")+
      (q.zones.length ? ". Центры зон в UCS (мм) "+q.zones.map(z=>"X "+fmt(z.x)+" Y "+fmt(z.y)).join(", ") : ""));
    $("sf-rescan").hidden = !!p.guide || !q.can_rescan;
    $("sf-report").disabled = !!p.scanning || q.state === "collecting";
    $("sf-rescan").disabled = !free;
    $("sf-verify-row").hidden = !!p.guide || !q.eligible_verify || p.ready;
    $("sf-verify").disabled = !free;
    note("sf-verified", v ? (v.passed ? "Независимый контроль в допуске" : "Контроль не пройден")+
      " · максимум "+fmt(v.max_abs,4)+" мм при пороге "+fmt(v.tolerance,2)+" мм\n"+
      v.points.map((a,i)=> (i+1)+". Измерено "+fmt(a.actual,3)+" · карта "+fmt(a.predicted,3)+" · Δ "+fmt(a.delta,4)+" мм").join("\n") :
      q.eligible_verify ? "Проверьте высоту в новых точках до применения карты. Эти замеры не участвуют в её подгонке." :
      q.state === "ok" && !p.ready && !scan.control ? "Для гравировки сначала уточните высоту по пяти или семи касаниям." :
      q.state === "ok" && !p.ready && scan.control >= 5 ? "Независимый контроль недоступен. Проверьте, есть ли данные для всех четырёх углов UCS и всех касаний." : "",
      v && !v.passed ? "problem" : "");
  }

  function demoPlot(label,s,marks,caption,band) {
    const tile = document.createElement("div"), canvas = document.createElement("canvas");
    tile.className = "z-plot";
    const nx = s.x.length, ny = s.y.length;
    canvas.width = 20*nx; canvas.height = 20*ny;
    const ctx = canvas.getContext("2d");
    s.z.forEach((row,j)=>row.forEach((z,i)=>{
      ctx.fillStyle = !band[j][i] ? "#263749" : z == null ? "#ffaf48" : "hsl("+(z < 0 ? 210 : 173)+",55%,"+(31+Math.min(1,Math.abs(z)*2)*28)+"%)";
      ctx.fillRect(20*i, 20*(s.y.length-1-j), 19,19);
    }));
    marks.forEach(p=>{
      ctx.strokeStyle = "#fff"; ctx.lineWidth = nx/7; ctx.beginPath();
      ctx.arc(10+20*(p.x-s.x[0])/(s.x[1]-s.x[0]),canvas.height-10-20*(p.y-s.y[0])/(s.y[1]-s.y[0]),nx*.43,0,Math.PI*2); ctx.stroke();
    });
    tile.append(label,canvas,caption);
    return tile;
  }
  $("z-demo").onclick = $("z-small").onclick = async function() {
    const a4 = this.id === "z-demo";
    $("z-demo").disabled = $("z-small").disabled = true;
    $("z-demo-results").hidden = true;
    note("z-demo-note","Рассчитываю покрытие и контрольные точки…");
    try {
      const d = await api("GET","/demo/surface?a4="+a4);
      if (d.error) throw new Error(d.error);
      const a = d.before, b = d.after, v = b.scan.verification;
      $("z-demo-results").replaceChildren(
        demoPlot("1 · Пропуски у реза", a, a.scan.quality.zones, "Покрытие "+fmt(a.scan.quality.coverage,2)+"% · пропущено "+a.scan.quality.weak,d.band),
        demoPlot("2 · Досъёмка и 5 касаний", b, b.scan.touches.slice(4).map(t=>({x:t.xy[0],y:t.xy[1]})), "Покрытие "+fmt(b.scan.quality.coverage,2)+"% · добавлено кадров "+(b.views-a.views),d.band),
        demoPlot("3 · Независимый контроль", b, v.points, "Максимальное отклонение "+fmt(v.max_abs,4)+" мм",d.band));
      $("z-demo-results").hidden = false;
      note("z-demo-note",(a4 ? "Образец «Герб А4»" : "Образец 120 × 80 мм")+" · виртуальных кадров "+a.views+" + "+(b.views-a.views)+
        ". Оранжевым выделены пропуски, серым — область вне полосы реза. Белые метки показывают центры зон и касания.");
    } catch (e) { note("z-demo-note", e.message, "problem"); }
    finally { $("z-demo").disabled = $("z-small").disabled = false; }
  };
  function render(s, p, busy) {
    const m = s.machine || {};
    blocked = busy || !!s.jogging || !!(m.surface && m.surface.guide);
    if (program !== p) {
      program = p;
      saved = comparison = null;
      note("prep-program", p ? p.name+" · "+p.lines+" строк" : "Откройте программу для сравнения маршрутов и примерки рисунка");
      note("opt-note","Для однопроходной гравировки с отдельным подъёмом между штрихами.");
      comparePlots();
      drawStock();
    }
    $("opt-preview").disabled = comparing || blocked || !p || !p.ok || !p.cut_bounds;
    $("opt-save").hidden = !comparison || !comparison.metrics.changed || !!saved;
    $("opt-open").hidden = !saved;
    $("prep-upload").disabled = $("prep-a4").disabled = $("opt-save").disabled = $("opt-open").disabled = blocked || comparing;
    $("prep-a4").hidden = !s.offline;
    $("prep-live").hidden = $("stock-setup").hidden = !!s.offline;
    $("stock-capture").hidden = !!s.offline;
    $("stock-capture").disabled = blocked || stockLoading || !s.status;
    $("stock-demo").disabled = stockLoading || blocked;
    if (s.stock && s.stock.rev && stockRev !== s.stock.rev) {
      stockRev = s.stock.rev;
      showStock(s.stock);
    }
    if (!observation && s.offline) note("stock-note","В автономном режиме можно распознать модель А4 и примерить открытый рисунок.");
  }
  return {render,quality,outline,canStartExtension,canStartReuse};
};
