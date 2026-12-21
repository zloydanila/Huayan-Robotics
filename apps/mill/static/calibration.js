/* A page may supervise only the wizard it opened. No poses are sent by the browser. */
window.MillCalibration = function (send, owner, fresh) {
  "use strict";
  const el = name => document.getElementById("ca-" + name);
  let c, enabled, mine = false, previous = 0, picture = null, table = null;
  const f = (n, digits=2) => Number(n).toFixed(digits).replace(".", ",");
  const actions = {plan:"calib_plan", start:"calib_start", save:"calib_save", cancel:"calib_cancel"};
  const number = id => Number(el(id).value);
  function update() {
    if (!c) return;
    el("plan").disabled = !enabled || c.busy || !(number("radius") >= 150 && number("radius") <= 400);
    el("start").disabled = !enabled || !mine || c.phase !== "preview" || !el("clear").checked ||
      !c.plan || !(number("gap") >= c.plan.required && number("gap") <= 400);
    el("save").disabled = !enabled || !mine || c.phase !== "review" || !el("write").checked ||
      !(c.report && c.report.passed);
    el("cancel").disabled = !mine || !enabled;
  }
  ["radius", "gap", "clear", "write"].forEach(id => { el(id).oninput = update; });
  Object.keys(actions).forEach(id => {
    el(id).onclick = function () {
      if (this.disabled || !fresh() || !c) return;
      const args = {rev:c.rev, owner};
      if (id === "plan") { args.radius = number("radius"); mine = true; }
      if (id === "start") { args.gap = number("gap"); args.confirm = el("clear").checked; }
      if (id === "save") args.confirm = el("write").checked;
      this.disabled = true;
      send(actions[id], args);
    };
  });
  el("stop").onclick = () => send("stop");
  function render(s, locked) {
    c = s.calibration;
    if (!c) return;
    enabled = !s.offline && !locked && s.status === "ready" && s.machine.build && s.machine.build.version === "S18.9";
    const phase = c.phase, preview = phase === "preview", review = phase === "review";
    if (previous !== c.rev) {
      el("clear").checked = el("write").checked = false;
      el("gap").value = "";
      previous = c.rev;
      if (!c.busy) mine = false;
    }
    el("phase").textContent = s.offline ? "Без оборудования" : "Серия · " + (c.folder || "не начата");
    el("title").textContent = ({idle:"Подготовьте доску", preview:"Проверка перед движением", review:"Результат проверки",
      failed:"Калибровка прервана", saved:"Привязки обновлены", checking:"Проверка кинематики",
      solving:"Проверка точности", arming:"Первый снимок"})[phase] || (c.plan ? "Автоматический обход" : "Проверка доски");
    el("status").textContent = s.offline ? "Автономный просмотр. Доступ к оборудованию отключён." :
      s.status !== "ready" && phase === "idle" ? "Подключите робота после проверки установки." : c.label;
    el("status").classList.toggle("fail", phase === "failed");
    el("progress").style.width = (phase === "checking" ? c.progress : c.count*5) + "%";
    el("before").hidden = c.busy;
    el("preview").hidden = !preview;
    el("review").hidden = !review;
    el("stop").hidden = !c.busy || preview || review;
    el("cancel").hidden = !preview && !review;
    el("important").hidden = !c.busy || !c.plan || preview || review;
    el("count").textContent = c.count + " / " + c.total;
    el("metrics").textContent = c.observation ? c.observation.corners + " углов  ·  " +
      f(c.observation.error) + " px  ·  глубина " + f(100*c.observation.depth,0)+"%  ·  "+f(c.observation.distance,1)+" мм" : "";
    if (c.observation && c.observation.depth_mm != null)
      el("metrics").textContent += " · Цвет и глубина расходятся на " +
        f(c.observation.depth_mm) + " мм и " + f(c.observation.depth_deg) + "°";
    el("source").textContent = c.image ? "Снимок · " + (c.count || "проверка") : "Схема наведения";
    if (picture !== c.image) {
      picture = c.image;
      if (picture) el("photo").src = "/mill/api/calibration/" + picture + ".jpg";
      el("photo").hidden = !picture;
      el("guide").hidden = !!picture;
    }
    el("dots").innerHTML = Array.from({length:c.total}, (_,i) => '<span class="' +
      (c.controls.includes(i+1) ? "control " : "") + (i < c.count ? "done" :
      i === c.count && c.busy && c.plan && !preview ? "now" : "") + '">' + (i+1) + '</span>').join("");
    el("details").hidden = !c.rows.length;
    if (table !== c.rev || !c.rows.length) {
      table = c.rows.length ? c.rev : null;
      el("table").innerHTML = c.rows.map(r => "<tr><td>" + r.n + (r.control ? " · контроль" : "") +
        "</td>" + r.delta.map(d=>"<td>"+f(d,1)+"</td>").join("") + "<td>" + f(r.angle,1) + "°</td></tr>").join("");
    }
    el("summary").hidden = !c.plan || !c.busy || review;
    if (c.plan) el("summary").textContent = "Нужен зазор от " + c.plan.required + " мм при радиусе " +
      c.plan.radius + " мм. Фланец отойдёт от старта до " + c.plan.span + " мм. Скорость до " +
      c.plan.speed + " мм/с. Последний ракурс в начальной позе. Проверка пути не видит препятствий и кабелей.";
    const r = c.report;
    el("report").hidden = !r;
    if (r) el("report").innerHTML = "<b>Максимум на четырёх контрольных ракурсах</b><p>Центр доски " +
      f(r.peak.mm,3)+" мм · "+f(r.peak.deg,3)+"°<br>Глубина "+f(r.peak.depth_mm,3)+" мм · "+f(r.peak.depth_deg,3)+
      "°<br>Разброс плоскости "+f(r.peak.noise_mm,3)+" мм</p><p>Пределы &lt;1 мм и &lt;0,30°, разброс &lt;0,50 мм.</p>"+
      "Среднее по "+r.trained+" ракурсам<br>Камера на фланце · "+f(r.train_mm,3)+" мм · "+f(r.train_deg,3)+
      "°<br>Цвет и глубина · "+f(r.depth_mm,3)+" мм · "+f(r.depth_deg,3)+"°";
    el("history").textContent = c.folder ? "Серия в data/handeye_runs/" + c.folder : "";
    const last = (s.messages || []).slice(-1)[0];
    el("last").textContent = last && /calib_/.test(last.text) ? last.text : "";
    update();
  }
  return {render, supervising:()=>!!(mine && c && c.busy)};
};
