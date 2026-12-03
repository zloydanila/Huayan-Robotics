/* Фрезеровщик: страница отдельного сервера (apps/mill/server.py). Опрос /mill/api/state, heartbeat, команды,
   G-code с 3D-просмотром (gcode3d.js и three.js -- из общей панели, /mill/shared/...), джойстик как в общей панели. */
(function () {
  "use strict";
  var API = "/mill/api";
  var POLL_MS = 250, HEARTBEAT_MS = 500, JOG_REPEAT_MS = 100;
  var C = { green: "#4cc192", red: "#ff4066", orange: "#e6a23c" };
  var state = {};
  var view = null, viewLoading = null, shown = "", marksKey = "", resyncAt = 0, runLine = 0;
  var ucsKey = null, logKey = "", tiltEdited = false, axisEdited = false;
  var frame = 0, jmode = "hold", jspeed = 10, jstep = 1;
  try {
    frame = +localStorage.getItem("mill.frame") || 0;
    jmode = localStorage.getItem("mill.jmode") || "hold";
    jspeed = +localStorage.getItem("mill.jspeed") || 10;
    jstep = +localStorage.getItem("mill.jstep") || 1;
  } catch (e) { /* без хранилища -- значения по умолчанию */ }
  function save(k, v) { try { localStorage.setItem(k, v); } catch (e) { /* ничего */ } }

  function $(id) { return document.getElementById(id); }
  function esc(t) { return String(t == null ? "" : t).replace(/[&<>"]/g, function (c) { return { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]; }); }
  function fx(v, d) { return v == null ? "—" : (+v).toFixed(d == null ? 1 : d); }
  function xyz(v, d) { return v ? v.map(function (c) { return fx(c, d); }).join(", ") : "—"; }
  function bar(pct) { return '<div class="rs-bar"><i style="width:' + Math.max(0, Math.min(100, pct)) + '%"></i></div>'; }
  function fmtTime(s) { s = Math.round(s || 0); return Math.floor(s / 60) + ":" + ("0" + (s % 60)).slice(-2); }
  function tag(node, cls, text) { node.innerHTML = text ? '<span class="rs-tag ' + cls + '">' + esc(text) + "</span>" : ""; }
  function setHtml(node, html) { if (node.__h !== html) { node.__h = html; node.innerHTML = html; } }

  // --- связь с сервером ---------------------------------------------------------------------------
  function api(method, path, body) {
    var opt = { method: method, headers: {} };
    if (body !== undefined) { opt.headers["Content-Type"] = "application/json"; opt.body = JSON.stringify(body); }
    return fetch(API + path, opt).then(function (r) { return r.json(); });
  }
  function send(cmd, args) {
    return api("POST", "/cmd/" + cmd, args || {}).then(poll)["catch"](function () {});
  }
  function poll() {
    return api("GET", "/state").then(function (s) { state = s || {}; render(state); })["catch"](function () {
      tag($("conn"), "err", "нет связи с сервером");
    });
  }
  setInterval(poll, POLL_MS);
  setInterval(function () { fetch(API + "/heartbeat", { method: "POST" })["catch"](function () {}); }, HEARTBEAT_MS);

  // кнопки с data-cmd -- просто команда
  document.addEventListener("click", function (e) {
    var b = e.target.closest("[data-cmd]");
    if (b && !b.disabled) send(b.getAttribute("data-cmd"));
  });

  // --- 3D просмотр G-code -------------------------------------------------------------------------
  function loadViewer() {
    if (window.RawshanGcode3D && window.THREE && THREE.OrbitControls) return Promise.resolve();
    if (viewLoading) return viewLoading;
    function one(src) {
      return new Promise(function (ok, bad) {
        var el = document.createElement("script");
        el.src = "/mill/shared/" + src; el.onload = ok; el.onerror = function () { bad(new Error(src)); };
        document.head.appendChild(el);
      });
    }
    viewLoading = (window.THREE ? Promise.resolve() : one("vendor/three/three.min.js"))
      .then(function () { return window.THREE.OrbitControls ? null : one("vendor/three/OrbitControls.js"); })
      .then(function () { return one("gcode3d.js"); })["catch"](function (e) { viewLoading = null; throw e; });
    return viewLoading;
  }
  function loadList(select) {
    api("GET", "/programs").then(function (list) {
      $("prog-list").innerHTML = '<option value="">— загруженные ранее —</option>' + (list || []).map(function (p) {
        return '<option value="' + esc(p.name) + '">' + esc(p.name) + " · " + esc(p.saved_at) + "</option>";
      }).join("");
      if (select) $("prog-list").value = select;
    })["catch"](function () {});
  }
  function showProgram(d) {
    if (!d || d.error) {
      setHtml($("prog-sum"), '<span class="rs-err">' + esc(d ? d.error : "нет ответа") + "</span>");
      tag($("prog-tag"), "err", "ошибка");
      return;
    }
    send("program", { program: d.name });
    var st = d.stats || {}, b = d.cut_bounds || d.bounds;
    tag($("prog-tag"), d.ok ? "ok" : "err", d.ok ? "программа годится" : "есть ошибки");
    setHtml($("prog-sum"), "<div><b style=\"color:#fff\">" + esc(d.name) + "</b> · строк " + d.lines + " · перемещений " + st.moves + "</div>" +
      "<div>резание <b>" + st.cut_mm + "</b> мм, холостые " + st.rapid_mm + " мм, время ≈ <b>" + fmtTime(st.time_s) + "</b></div>" +
      (b ? "<div>габарит резания: X " + fx(b[0][0]) + "…" + fx(b[1][0]) + ", Y " + fx(b[0][1]) + "…" + fx(b[1][1]) +
        ", Z " + fx(b[0][2], 2) + "…" + fx(b[1][2], 2) + " мм</div>" : "") +
      (d.thinned > 1 ? '<div class="rs-muted">длинная программа: в просмотре каждая ' + d.thinned + "-я точка</div>" : ""));
    setHtml($("prog-probs"), (d.errors || []).map(function (e) {
      return '<div class="rs-err">строка ' + e[0] + ": " + esc(e[1]) + "</div>";
    }).join("") + (d.warnings || []).map(function (w) {
      return '<div style="color:' + C.orange + '">строка ' + w[0] + ": " + esc(w[1]) + "</div>";
    }).join(""));
    loadViewer().then(function () {
      if (view) view.dispose();
      view = RawshanGcode3D.mount($("view"), d, { height: 420, background: 0xf4f6f8 });
      shown = d.name; marksKey = "";
      view.showRapids($("rapids").checked);
      $("view-ctl").style.display = "";
    })["catch"](function () { setHtml($("view"), '<div class="rs-err" style="padding:12px">Не удалось открыть 3D</div>'); });
  }
  $("file").addEventListener("change", function (e) {
    var f = e.target.files && e.target.files[0];
    e.target.value = "";
    if (!f) return;
    setHtml($("prog-sum"), '<span class="rs-muted">Читаю ' + esc(f.name) + "…</span>");
    var rd = new FileReader();
    rd.onload = function () {
      api("POST", "/program", { name: f.name, text: String(rd.result) }).then(function (d) {
        showProgram(d);
        if (d && !d.error) loadList(d.name);
      })["catch"](function () { showProgram(null); });
    };
    rd.onerror = function () { showProgram({ error: "не удалось прочитать файл" }); };
    rd.readAsText(f);
  });
  $("prog-list").addEventListener("change", function (e) {
    var n = e.target.value;
    if (!n) return;
    setHtml($("prog-sum"), '<span class="rs-muted">Открываю ' + esc(n) + "…</span>");
    api("GET", "/program?name=" + encodeURIComponent(n)).then(showProgram)["catch"](function () { showProgram(null); });
  });
  $("rapids").addEventListener("change", function (e) { if (view) view.showRapids(e.target.checked); });
  $("hl-line").addEventListener("input", function (e) { if (view) view.highlightLine(+e.target.value); });
  $("view-reset").addEventListener("click", function () { if (view) view.resetView(); });

  // --- инструмент, UCS ----------------------------------------------------------------------------
  $("tool-set").addEventListener("click", function () { send("tool", { length: +$("tool-len").value || 0 }); });
  $("axis-set").addEventListener("click", function () {
    send("tool_axis", { ax: +$("axis-x").value || 0, ay: +$("axis-y").value || 0 }).then(function () { axisEdited = false; });
  });
  ["axis-x", "axis-y"].forEach(function (id) { $(id).addEventListener("input", function () { axisEdited = true; }); });
  $("tilt-set").addEventListener("click", function () {
    send("tilt", { a: +$("tilt-a").value || 0, b: +$("tilt-b").value || 0 }).then(function () { tiltEdited = false; });
  });
  ["tilt-a", "tilt-b"].forEach(function (id) { $(id).addEventListener("input", function () { tiltEdited = true; }); });
  $("tilt-go").addEventListener("click", function () {
    var t = (state.machine || {}).tilt || [0, 0];
    var toolMode = (state.machine || {}).ucs_mode === "tool";
    if (window.confirm((toolMode ? "Вернуть фрезу к углу нуля?" : "Повернуть фрезу на A " + t[0] + "°, B " + t[1] + "°?") + "\nКончик останется на месте, фланец и шпиндель " +
        "повернутся. Проверьте, что вокруг свободно.")) send("tilt_go");
  });
  document.addEventListener("click", function (e) {
    var b = e.target.closest("[data-mpt]");
    if (b && !b.disabled) send("ucs_point", { n: +b.getAttribute("data-mpt") });
  });
  $("ucs-save").addEventListener("click", function () {
    var nm = $("ucs-name").value.trim();
    if (nm) { send("ucs_save", { ucs: nm }); $("ucs-name").value = ""; }
  });
  $("ucs-load").addEventListener("click", function () { if ($("ucs-list").value) send("ucs_load", { ucs: $("ucs-list").value }); });
  $("ucs-del").addEventListener("click", function () {
    var n = $("ucs-list").value;
    if (n && window.confirm("Удалить UCS «" + n + "» из списка?")) send("ucs_delete", { ucs: n });
  });

  // --- запуск -------------------------------------------------------------------------------------
  $("b-air").addEventListener("click", function () {
    var c = (state.machine || {}).check, lift = Math.max(1, +$("lift").value || 10);
    if (c && c.worst === "bad") {
      if (window.confirm("Проверка нашла красные точки (" + c.counts.bad + ").\nПрогон в воздухе всё равно, на " + lift +
          " мм выше детали? Если контроллер встанет, ничего не испортится. Держите руку на «СТОП».")) send("run", { lift: lift, force: 1 });
      return;
    }
    send("run", { lift: lift });
  });
  $("b-start").addEventListener("click", function () {
    if (window.confirm("Старт резки: рука пойдёт по программе на детали.\nШпиндель включите, когда панель попросит (перед M3). " +
        "Держите руку на «СТОП». Начать?")) send("run", { lift: 0 });
  });

  // --- скорость и ограничения ---------------------------------------------------------------------
  $("ovr").addEventListener("input", function (e) { $("ovr-v").textContent = e.target.value + "%"; });
  $("ovr").addEventListener("change", function (e) { send("speed", { pct: +e.target.value }); });
  ["feed", "rapid", "acc"].forEach(function (k) {
    var num = $("lim-" + k), rng = $("lim-" + k + "-r");
    rng.addEventListener("input", function () { num.value = rng.value; num.__dirty = true; });
    num.addEventListener("input", function () { rng.value = num.value; num.__dirty = true; });
  });
  $("lim-set").addEventListener("click", function () {
    send("limits", { feed: +$("lim-feed").value, rapid: +$("lim-rapid").value, acc: +$("lim-acc").value });
    ["feed", "rapid", "acc"].forEach(function (k) { $("lim-" + k).__dirty = false; });
  });

  // --- джойстик: держать (повтор jog каждые 100 мс) или шаг ----------------------------------------
  function segOn(id, attr, val) {
    $(id).querySelectorAll("button").forEach(function (b) { b.classList.toggle("on", b.getAttribute(attr) === String(val)); });
  }
  function jogUi() {
    segOn("frame", "data-frame", frame); segOn("jmode", "data-jmode", jmode);
    segOn("jspeed", "data-jspeed", jspeed); segOn("jstep", "data-jstep", jstep);
    $("jstep").style.display = jmode === "step" ? "" : "none";
    $("jog-mode-lbl").innerHTML = frame ? "оси<br>детали" : "оси<br>базы";
  }
  document.addEventListener("click", function (e) {
    var b;
    if ((b = e.target.closest("[data-frame]"))) { frame = +b.getAttribute("data-frame"); save("mill.frame", frame); }
    else if ((b = e.target.closest("[data-jmode]"))) { jmode = b.getAttribute("data-jmode"); save("mill.jmode", jmode); }
    else if ((b = e.target.closest("[data-jspeed]"))) { jspeed = +b.getAttribute("data-jspeed"); save("mill.jspeed", jspeed); }
    else if ((b = e.target.closest("[data-jstep]"))) { jstep = +b.getAttribute("data-jstep"); save("mill.jstep", jstep); }
    else return;
    jogUi(); render(state);
  });
  var jogTimer = null, jogBtn = null;
  function startJog(btn) {
    stopJog();
    var dir = btn.getAttribute("data-jog");
    if (jmode === "step") { send("jog_step", { dir: dir, dist: jstep, speed: jspeed, frame: frame }); return; }
    jogBtn = btn; btn.classList.add("held");
    var tick = function () { api("POST", "/cmd/jog", { dir: dir, speed: jspeed, frame: frame })["catch"](function () {}); };
    tick();
    jogTimer = setInterval(tick, JOG_REPEAT_MS);
  }
  function stopJog() {
    if (!jogTimer) return;
    clearInterval(jogTimer); jogTimer = null;
    if (jogBtn) jogBtn.classList.remove("held");
    jogBtn = null;
    send("jog_stop");
  }
  document.addEventListener("pointerdown", function (e) {
    var b = e.target.closest("[data-jog]");
    if (!b || b.disabled) return;
    e.preventDefault();
    try { b.setPointerCapture(e.pointerId); } catch (x) { /* старый браузер */ }
    startJog(b);
  });
  ["pointerup", "pointercancel", "lostpointercapture"].forEach(function (t) { document.addEventListener(t, stopJog); });
  window.addEventListener("blur", stopJog);
  document.addEventListener("visibilitychange", function () { if (document.hidden) stopJog(); });
  window.millStopJog = stopJog;          // плитка Milling в пульте останавливает джог, когда страницу закрывают

  // --- отрисовка состояния ------------------------------------------------------------------------
  function render(s) {
    var m = s.machine || {}, ready = s.status === "ready", run = m.run, chk = m.checking;
    var busy = !!run, free = ready && !busy;
    // шапка
    var st = { ready: ["ok", "подключено"], connecting: ["warn", "подключение…"], error: ["err", "ошибка подключения"],
               disconnected: ["hd", "не подключено"] }[s.status] || ["hd", "—"];
    tag($("conn"), st[0], st[1]);
    $("host").textContent = s.host ? "контроллер " + s.host : "";
    $("b-connect").disabled = ready || s.status === "connecting";
    $("b-disconnect").disabled = !ready || busy;
    var rt = $("runtag");
    if (run) { rt.style.display = ""; rt.className = "rs-tag " + (run.paused ? "warn" : "ok");
      rt.textContent = run.paused ? "пауза" : (run.what === "tilt" || run.what === "align") ? "поворот фрезы" : (run.lift ? "прогон в воздухе" : "работа"); }
    else if (chk) { rt.style.display = ""; rt.className = "rs-tag hd"; rt.textContent = "проверка " + chk.pct + "%"; }
    else if (s.jogging) { rt.style.display = ""; rt.className = "rs-tag hd"; rt.textContent = "джог"; }
    else rt.style.display = "none";

    // сообщения: новые сверху
    var msgs = s.messages || [];
    var lk = msgs.length ? msgs[msgs.length - 1].t + msgs[msgs.length - 1].text + msgs.length : "";
    if (lk !== logKey) {
      logKey = lk;
      $("log").innerHTML = $("log2").innerHTML = msgs.slice().reverse().map(function (x) {
        return '<div class="' + esc(x.level) + '"><span class="t">' + esc(x.t) + "</span>" + esc(x.text) + "</div>";
      }).join("") || '<span class="rs-muted">пока пусто</span>';
    }

    // инструмент
    var tc = m.tcp_mm || [0, 0, m.tool_len_mm || 0];
    $("tool-info").textContent = m.tcp_at ? "TCP откалиброван " + m.tcp_at.slice(5) + ": X " + fx(tc[0], 2) + " Y " + fx(tc[1], 2) +
      " Z " + fx(tc[2], 2) + " мм (±" + m.tcp_rms_mm + ")" : "сейчас " + (m.tool_len_mm || 0) + " мм" +
      ((m.tool_len_mm || 0) === 0 ? " — кончик = фланец; задайте длину фрезы" : "");
    if (document.activeElement !== $("tool-len") && $("tool-len").value === "") $("tool-len").value = m.tool_len_mm || 0;

    // ось фрезы к фланцу
    var axv = m.tool_axis || [0, 0];
    $("axis-down").disabled = !free;
    if (!axisEdited && document.activeElement !== $("axis-x") && document.activeElement !== $("axis-y")) {
      $("axis-x").value = axv[0]; $("axis-y").value = axv[1];
    }
    // угол фрезы
    var tl = m.tilt || [0, 0], lvt = (m.live || {}).tilt, toolMode = m.ucs_mode === "tool";
    if (!tiltEdited && document.activeElement !== $("tilt-a") && document.activeElement !== $("tilt-b")) {
      $("tilt-a").value = tl[0]; $("tilt-b").value = tl[1];
    }
    $("tilt-a").disabled = $("tilt-b").disabled = $("tilt-set").disabled = toolMode;
    $("tilt-here").disabled = !free || !m.ucs || toolMode;
    $("tilt-go").disabled = !free || !m.ucs || !!chk;
    $("tilt-go").textContent = toolMode ? "Вернуть угол нуля" : "Поставить под угол";
    var lvturn = (m.live || {}).turn;
    $("tilt-info").textContent = !m.ucs ? "Угол считается от детали — сначала задайте UCS." :
      toolMode ? "UCS «по фрезе»: программа идёт с тем углом, под которым фреза стояла в нуле" +
        (lvturn != null ? " · сейчас повёрнута от него на " + fx(lvturn) + "°" : "") + "." :
      "Задано: A " + fx(tl[0]) + "°, B " + fx(tl[1]) + "°" + (tl[0] === 0 && tl[1] === 0 ? " (перпендикулярно)" : "") +
      (lvt ? " · сейчас: A " + fx(lvt[0]) + "°, B " + fx(lvt[1]) + "°" : "") + ". Программа идёт с заданным углом.";

    // UCS
    setHtml($("ucs-info"), m.ucs ? '<span class="rs-tag ok">UCS' + (m.ucs_name ? ": " + esc(m.ucs_name) : "") + "</span> " +
      (m.ucs_mode === "tool" ? "по фрезе, " : "по 3 точкам, ") + "начало " +
      xyz(m.ucs.slice(0, 3), 0) + " мм, углы " + xyz(m.ucs.slice(3), 1) + "°" : "UCS не задан");
    $("zero").textContent = m.ucs ? "X " + fx(m.zero[0]) + "  Y " + fx(m.zero[1]) + "  Z " + fx(m.zero[2]) + " мм в UCS" : "—";
    $("zero-here").disabled = !free || !m.ucs;
    $("zero-reset").disabled = !m.ucs || busy;
    $("ucs-save").disabled = !m.ucs;
    var key = (m.saved || []).map(function (u) { return u.name; }).join("|");
    if (key !== ucsKey) {
      ucsKey = key;
      $("ucs-list").innerHTML = '<option value="">— сохранённые UCS —</option>' + (m.saved || []).map(function (u) {
        return '<option value="' + esc(u.name) + '">' + esc(u.name) + " · " + esc(u.created) + "</option>";
      }).join("");
    }
    $("ucs-load").disabled = busy;

    renderWizard(s, m, free);

    // координаты
    var lv = m.live || {};
    ["x", "y", "z"].forEach(function (a, i) {
      $("b" + a).textContent = lv.base ? fx(lv.base[i], 2) : "—";
      $("p" + a).textContent = lv.prog ? fx(lv.prog[i], 2) : "—";
    });
    $("axes-note").textContent = !ready ? "Подключитесь — покажу, где кончик." : !m.ucs ?
      "«Деталь» появится, когда задан UCS." : "«Деталь» — от нуля программы в осях UCS.";

    // джойстик
    var jogOk = free && !chk && !(frame === 1 && !m.ucs);
    document.querySelectorAll("[data-jog]").forEach(function (b) { b.disabled = !jogOk; });
    $("jog-note").textContent = !ready ? "Подключитесь, чтобы двигать руку." : busy ? "Идёт программа — джог нельзя." :
      frame === 1 && !m.ucs ? "Оси детали: сначала задайте UCS." :
      jmode === "step" ? "Каждое нажатие — шаг " + jstep + " мм." : "Держите кнопку — рука едет; отпустили — стоит.";

    // программа: сервер мог забыть (перезапуск) -- напомнить
    if (shown && m.program !== shown && Date.now() - resyncAt > 3000) { resyncAt = Date.now(); send("program", { program: shown }); }

    // проверка
    var why = !ready ? "подключите робота" : !m.ucs ? "задайте UCS" : !m.program ? "откройте программу" : busy ? "идёт программа" : "";
    $("b-check").disabled = !!why || !!chk;
    $("why").textContent = chk ? "" : why;
    $("b-ccancel").style.display = chk ? "" : "none";
    var c = m.check, h = "";
    if (chk) h = '<div class="rs-muted">Проверяю «' + esc(chk.program) + "»… " + chk.pct + "%</div>" + bar(chk.pct);
    else if (c && c.program === m.program) {
      var col = c.worst === "ok" ? C.green : c.worst === "warn" ? C.orange : C.red;
      h = '<div style="color:' + col + '">' + (c.worst === "ok" ? "Проверка: вся траектория в порядке ✓" :
        "Проверка: красных " + c.counts.bad + ", жёлтых " + c.counts.warn + (c.worst === "bad" ? " — «Старт» нельзя, прогон в воздухе — с подтверждением" : "")) +
        '</div><div class="rs-muted">' + c.calls + " расчётов кинематики за " + c.seconds + " с. На просмотре: красные точки — нельзя, " +
        "жёлтые — близко к пределу.</div>" + (c.issues || []).map(function (it) {
          return '<div style="color:' + (it[0] === "bad" ? C.red : C.orange) + '">' + esc(it[1]) + "</div>";
        }).join("");
    }
    setHtml($("check-res"), h);
    var mk = c && c.program === shown ? c.program + "/" + c.seconds + "/" + c.marks.length : "";
    if (view && mk !== marksKey) { marksKey = mk; view.setMarks(mk ? c.marks : null); }

    // запуск
    var okCheck = c && c.program === m.program && c.worst !== "bad";
    $("b-start").disabled = !!why || !okCheck || !!chk;
    $("b-air").disabled = !!why || !(c && c.program === m.program) || !!chk;      // при красных -- с подтверждением
    $("b-pause").disabled = !run || run.paused;
    $("b-resume").disabled = !run || !run.paused;
    $("b-stop").disabled = !ready;
    var rh = "";
    if (run) {
      var pct = run.total ? Math.round(100 * run.done / run.total) : 0;
      rh = "<div>" + (run.lift ? "Прогон в воздухе (+" + run.lift + " мм)" : "Резка") + " «" + esc(run.program) + "»: команда " +
        run.done + " из " + run.total + (run.line ? ", строка " + run.line : "") + ", " + fmtTime(run.elapsed_s) +
        (run.paused ? " — <b>пауза</b>" : "") + "</div>" + bar(pct) +
        (run.prompt ? '<div style="color:' + C.orange + '">' + esc(run.prompt) + "</div>" : "");
      if (view && run.line && run.line !== runLine) { runLine = run.line; view.highlightLine(run.line); $("hl-line").value = run.line; }
    } else if (!okCheck && !why) rh = '<div class="rs-muted">Перед запуском — «Проверить».</div>';
    else runLine = 0;
    setHtml($("run"), rh);

    // скорость и ограничения
    if (document.activeElement !== $("ovr") && m.speed_pct) { $("ovr").value = m.speed_pct; $("ovr-v").textContent = m.speed_pct + "%"; }
    var lim = m.limits || {};
    ["feed", "rapid", "acc"].forEach(function (k) {
      var num = $("lim-" + k);
      if (!num.__dirty && document.activeElement !== num && lim[k] != null) { num.value = lim[k]; $("lim-" + k + "-r").value = lim[k]; }
    });
  }

  jogUi();
  loadList();

  // --- вкладки и мастер UCS -----------------------------------------------------------------------
  var tab = "mill", wz = 0, wzTake = 0, wzTakeKey = "", wzComputed = "", wzMode = "tool";
  try {
    tab = localStorage.getItem("mill.tab") === "ucs" ? "ucs" : "mill";
    wz = Math.min(4, +localStorage.getItem("mill.wz") || 0);
    wzMode = localStorage.getItem("mill.wzmode") === "3pt" ? "3pt" : "tool";
  } catch (e) { /* ничего */ }
  function wzSteps() { return [0, 1, 2, 3, 4]; }
  function wzMove(d) { var l = wzSteps(), i = l.indexOf(wz); setWz(l[Math.max(0, Math.min(l.length - 1, (i < 0 ? 0 : i) + d))]); }
  function setTab(t) {
    tab = t; save("mill.tab", t);
    document.body.classList.toggle("tab-ucs", t === "ucs");
    $("tabs").querySelectorAll("button").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-tab") === t); });
    render(state);
  }
  function setWz(n) { wz = Math.max(0, Math.min(4, n)); save("mill.wz", wz); wzTake = 0; render(state); }
  document.addEventListener("click", function (e) {
    var t = e.target.closest("[data-tab]");
    if (t) { setTab(t.getAttribute("data-tab")); return; }
    var w = e.target.closest("[data-wz]");
    if (w) setWz(+w.getAttribute("data-wz"));
    var md = e.target.closest("[data-wzmode]");
    if (md) {
      wzMode = md.getAttribute("data-wzmode"); save("mill.wzmode", wzMode); wzComputed = "";
      if (wzSteps().indexOf(wz) < 0) wz = 4;
      setWz(wz);
    }
  });
  $("wz-back").addEventListener("click", function () { wzMove(-1); });
  $("wz-align-down").addEventListener("click", function () {
    if (window.confirm("Довернуть фрезу строго вертикально вниз?\nРобот повернёт фланец на несколько градусов. Фреза не должна " +
        "касаться детали — отведите её. Касание делайте после выравнивания.")) send("align_down");
  });
  $("wz-recalc").addEventListener("click", function () { send(wzMode === "tool" ? "ucs_tool" : "ucs_compute"); });
  $("wz-next").addEventListener("click", function () {
    if (wz === 4) { setTab("mill"); return; }
    wzMove(1);
  });
  $("wz-take").addEventListener("click", function () {
    if (wz < 1 || wz > 3) return;
    var p = ((state.machine || {}).points || [])[wz - 1];
    wzTake = wz; wzTakeKey = JSON.stringify(p || null);
    send("ucs_point", { n: wz });
  });
  $("wz-tool-set").addEventListener("click", function () { send("tool", { length: +$("wz-tool-len").value || 0 }); });
  function ptsKey(m) { return JSON.stringify(m.points || []); }
  function ucsFromPoints(m) {          // UCS посчитан из нынешних точек: 1 -- в нуле, 2 -- на оси X (3 -- в плоскости XY)
    var u = m.ucs_points || [], e = 0.05;
    var base = !!(m.ucs && u[0] && u[1] && Math.abs(u[0][0]) < e && Math.abs(u[0][1]) < e && Math.abs(u[0][2]) < e &&
      Math.abs(u[1][1]) < e);
    if (wzMode === "tool") return base && m.ucs_mode === "tool" && !!u[2] && u[2][1] > 0;
    return base && m.ucs_mode === "3pt" && !!u[2] && Math.abs(u[1][2]) < e && Math.abs(u[2][2]) < e;
  }

  function vsub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vlen(a) { return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
  function vdot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function vcross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
  function deg(r) { return r * 180 / Math.PI; }

  // схема: деталь сверху, точки 1, 2, 3 и оси
  function wzPic(step, m) {
    var pts = m.points || [];
    if (step === 0) {
      return '<svg viewBox="0 0 220 220"><rect x="70" y="10" width="80" height="22" rx="3" fill="#4b5360"/>' +
        '<text x="110" y="25" fill="#e8eaed" font-size="11" text-anchor="middle">фланец</text>' +
        '<rect x="85" y="32" width="50" height="90" rx="4" fill="#3d444f" stroke="#8b929d"/>' +
        '<text x="110" y="80" fill="#b9bfc8" font-size="11" text-anchor="middle">шпиндель</text>' +
        '<rect x="104" y="122" width="12" height="58" fill="#b9bfc8"/><circle cx="110" cy="182" r="4" fill="#3790fc"/>' +
        '<line x1="165" y1="32" x2="165" y2="182" stroke="#3790fc" stroke-width="2"/>' +
        '<line x1="158" y1="32" x2="172" y2="32" stroke="#3790fc" stroke-width="2"/><line x1="158" y1="182" x2="172" y2="182" stroke="#3790fc" stroke-width="2"/>' +
        '<text x="176" y="110" fill="#fff" font-size="13">длина</text>' +
        '<text x="110" y="205" fill="#8b929d" font-size="11" text-anchor="middle">кончик фрезы</text></svg>';
    }
    function dot(n, x, y) {
      var cur = step === n, done = !!pts[n - 1];
      var fill = cur ? "#3790fc" : done ? "#4cc192" : "#3d444f";
      return (cur ? '<circle cx="' + x + '" cy="' + y + '" r="16" fill="none" stroke="#3790fc" stroke-width="2" opacity=".5"/>' : "") +
        '<circle cx="' + x + '" cy="' + y + '" r="10" fill="' + fill + '" stroke="#fff" stroke-width="1.5"/>' +
        '<text x="' + x + '" y="' + (y + 4) + '" fill="#fff" font-size="12" font-weight="700" text-anchor="middle">' + n + "</text>";
    }
    return '<svg viewBox="0 0 240 220">' +
      '<rect x="40" y="30" width="180" height="140" rx="3" fill="#3d444f" stroke="#8b929d"/>' +
      '<text x="130" y="105" fill="#8b929d" font-size="12" text-anchor="middle">деталь (вид сверху)</text>' +
      '<line x1="40" y1="170" x2="225" y2="170" stroke="#ff4066" stroke-width="2" marker-end="url(#ax)"/>' +
      '<line x1="40" y1="170" x2="40" y2="20" stroke="#4cc192" stroke-width="2" marker-end="url(#ax)"/>' +
      '<defs><marker id="ax" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">' +
      '<path d="M0 0L10 5L0 10z" fill="#e8eaed"/></marker></defs>' +
      '<text x="226" y="188" fill="#ff4066" font-size="13" font-weight="700">+X</text>' +
      '<text x="14" y="26" fill="#4cc192" font-size="13" font-weight="700">+Y</text>' +
      dot(1, 40, 170) + dot(2, 170, 170) + dot(3, 40, 70) +
      '<text x="40" y="205" fill="#b9bfc8" font-size="11" text-anchor="middle">ноль</text>' +
      '<text x="105" y="160" fill="#b9bfc8" font-size="10" text-anchor="middle">10–30 см</text></svg>';
  }

  var WZ_TOOL_TEXT = {
    0: ["Фреза", "<p>В этом способе <b>длина фрезы и угол шпинделя на путь не влияют</b>: фреза всю программу стоит под тем же " +
      "углом, что в нуле, и кончик идёт ровно туда, куда фланец.</p><span class=\"rs-muted\">Нужно одно: панель должна знать, " +
      "куда смотрит фреза относительно фланца, — по ней считается ось Z детали. Соосный шпиндель — 0 и 0.</p>" +
      "<p>Шпиндель на кронштейне: поставьте фрезу <b>строго вертикально вниз</b> (уровень, угольник) и нажмите " +
      "«Фреза смотрит вниз — взять ось». Делается один раз, пока шпиндель не переставили.</p>"],
    1: ["Ноль — кончик фрезы в начало детали", "<p>Сначала, над деталью, нажмите <b>«Выровнять фрезу вниз»</b> — робот " +
      "довернёт её точно по вертикали (или поставьте фрезу под нужным углом сами). Потом подведите <b>кончик к углу детали</b>, до касания поверхности. Это X0 Y0 Z0, " +
      "ось Z — против оси фрезы.</p><span class=\"rs-muted\">Джойстик справа, у детали — режим «шаг» 0.1 мм. Повороты делайте " +
      "до касания, на пульте; потом только джойстиком (он не поворачивает).</span>"],
    2: ["Точка 2 — вдоль края, +X", "<p>Отведите фрезу от детали, переведите " +
      "<b>вдоль края детали</b> на 10–30 см <b>не поворачивая</b> и опустите до касания. Направление 0 → 2 станет <b>+X</b>, " +
      "+Y — влево от него, если смотреть со стороны фрезы.</p><span class=\"rs-muted\">Высота точки 2 не важна для оси X, " +
      "но если край «уходит» от фрезы больше чем на 2 мм, панель предупредит: фреза стоит не перпендикулярно детали.</span>"],
    3: ["Точка 3 — вдоль другого края, +Y", "<p>Так же, <b>не поворачивая</b>, переведите фрезу вдоль <b>другого края</b> " +
      "детали на 10–30 см и коснитесь. Направление 0 → 3 станет <b>+Y</b>.</p><span class=\"rs-muted\">Если смотреть со " +
      "стороны фрезы, точка 3 должна быть слева от направления 0 → 2 (против часовой стрелки). Справа — панель не примет: " +
      "деталь вырезалась бы зеркально; тогда поменяйте края местами или возьмите ноль в другом углу.</span>"],
    4: ["Итог", ""]
  };
  var WZ_TEXT = [
    ["Инструмент", "<p>Сначала — <b>длина инструмента</b>: от фланца до кончика фрезы. Робот считает точку там, где кончик, " +
      "поэтому точки UCS снимаются кончиком.</p><span class=\"rs-muted\">Меняли фрезу или вылет — задайте длину и снимите точки заново.</span>"],
    ["Точка 1 — ноль детали", "<p>Подведите <b>кончик фрезы к углу детали</b>: это будет начало координат (X0 Y0 Z0).</p>" +
      "<span class=\"rs-muted\">Джойстик справа: «оси базы», скорость 10, у самой детали — режим «шаг» 0.1 мм. Кончик касается " +
      "верхней поверхности (или лист бумаги под фрезой еле тянется).</span>"],
    ["Точка 2 — край вдоль +X", "<p>Поднимите фрезу (Z+), переведите <b>вдоль края детали</b> на 10–30 см и опустите до касания той же " +
      "поверхности. Направление 1 → 2 станет <b>+X</b> программы.</p><span class=\"rs-muted\">Чем дальше точка 2 от точки 1, тем точнее ось X.</span>"],
    ["Точка 3 — другой край, +Y", "<p>Поднимите фрезу, переведите <b>вдоль другого края</b> на 10–30 см и опустите до касания. " +
      "Направление 1 → 3 станет <b>+Y</b>.</p><span class=\"rs-muted\">Если смотреть сверху (со стороны фрезы), точка 3 должна быть " +
      "слева от направления 1 → 2. Иначе ось Y развернётся — панель предупредит.</span>"],
    ["Итог", ""]
  ];

  function renderWizard(s, m, free) {
    if (tab !== "ucs") return;
    var pts = m.points || [], have = pts.filter(Boolean).length;
    // точка запомнена -> дальше сам
    if (wzTake && pts[wzTake - 1] && JSON.stringify(pts[wzTake - 1]) !== wzTakeKey) {
      wzTake = 0;
      setTimeout(function () { wzMove(1); }, 0);
    }
    // на «Итог»: UCS не из этих точек -- посчитать (один раз на набор точек)
    var enough = have === 3;
    if (wz === 4 && enough && !ucsFromPoints(m) && wzComputed !== wzMode + ptsKey(m)) {
      wzComputed = wzMode + ptsKey(m);
      send(wzMode === "tool" ? "ucs_tool" : "ucs_compute");
    }
    $("wz-steps").querySelectorAll("button").forEach(function (b) {
      var k = +b.getAttribute("data-wz");
      var done = k === 0 ? (wzMode === "tool" || (m.tool_len_mm || 0) > 0) : k <= 3 ? !!pts[k - 1] : ucsFromPoints(m);
      b.className = (k === wz ? "cur" : "") + (done ? " done" : "") + (wzSteps().indexOf(k) < 0 ? " hide" : "");
      var lab = b.lastChild;
      if (k === 0) lab.textContent = wzMode === "tool" ? "Фреза" : "Инструмент";
    });
    setHtml($("wz-pic"), wzPic(wz, m));
    var tx = (wzMode === "tool" ? WZ_TOOL_TEXT : WZ_TEXT)[wz];
    $("wz-title").textContent = tx[0];
    setHtml($("wz-text"), tx[1]);
    $("wz-mode").querySelectorAll("button").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-wzmode") === wzMode); });
    $("wz-mode-note").textContent = wzMode === "tool" ? "фреза держит угол, под которым её поставили; длина не нужна" :
      "фреза — перпендикулярно плоскости трёх точек (или под углом A/B); нужна длина";
    $("wz-p0").classList.toggle("on", wz === 0);
    $("wz-pt").classList.toggle("on", wz >= 1 && wz <= 3);
    $("wz-p4").classList.toggle("on", wz === 4);
    $("wz-back").disabled = wz === 0;
    $("wz-p0").style.display = wzMode === "tool" ? "none" : "";
    $("wz-p0t").classList.toggle("on", wz === 0 && wzMode === "tool");
    var dd0 = (m.live || {}).down_deg;
    $("wz-align").classList.toggle("on", wzMode === "tool" && wz >= 1 && wz <= 3);
    $("wz-align-down").style.display = wz === 1 ? "" : "none";
    $("wz-align-down").disabled = !free;
    setHtml($("wz-down"), dd0 == null ? "Фреза от вертикали: —" : "Фреза от вертикали: <span class=\"" +
      (dd0 <= 0.1 ? "wz-ok" : dd0 <= 1 ? "wz-warn" : "wz-bad") + "\">" + dd0.toFixed(2) + "°</span>" +
      (wz > 1 && dd0 > 0.1 ? ' <span class="rs-muted">— между точками фрезу не поворачивайте</span>' : ""));
    $("wz-axis-down").disabled = !free;
    var ta = m.tool_axis || [0, 0];
    setHtml($("wz-axis-info"), "Ось фрезы к фланцу сейчас: X " + fx(ta[0]) + "°, Y " + fx(ta[1]) + "°" +
      (ta[0] === 0 && ta[1] === 0 ? " — соосно" : ""));
    $("wz-take").style.display = wz >= 1 && wz <= 3 ? "" : "none";
    $("wz-take").textContent = "Запомнить точку " + wz;
    $("wz-take").disabled = !free;
    $("wz-next").textContent = wz === 4 ? "Готово — к фрезеровке" : "Далее →";
    $("wz-next").className = "rs-b" + (wz === 4 && m.ucs ? " success" : "");

    if (wz === 0) {
      var L = m.tool_len_mm || 0;
      if (document.activeElement !== $("wz-tool-len") && !$("wz-tool-len").__set) { $("wz-tool-len").value = L; $("wz-tool-len").__set = true; }
      setHtml($("wz-tool-info"), L > 0 ? '<span class="wz-ok">✓ Длина ' + fx(L) + " мм.</span>" :
        '<span class="wz-warn">Длина 0 — кончик считается во фланце. Для фрезы задайте настоящую длину.</span>');
    } else if (wz <= 3) {
      var p = pts[wz - 1], lv = m.live || {};
      var h = s.status !== "ready" ? '<span class="wz-warn">Подключитесь к роботу.</span>' :
        p ? '<span class="wz-ok">✓ Точка ' + wz + " запомнена: " + xyz(p, 1) + " мм (база).</span> Можно снять заново." :
        "Точка " + wz + " ещё не снята.";
      if (lv.base) h += '<div class="rs-muted">Кончик сейчас: ' + xyz(lv.base, 1) + " мм (база)" +
        (wz > 1 && pts[0] ? ", от точки 1 — " + fx(vlen(vsub(lv.base, pts[0])) / 10, 1) + " см" : "") + "</div>";
      setHtml($("wz-pt-info"), h);
    } else {
      var r = "";
      if (wzMode === "tool") {
        if (have < 3) r = '<span class="wz-warn">Не хватает точек: ' + [1, 2, 3].filter(function (k) { return !pts[k - 1]; }).join(", ") + ".</span>";
        else {
          var dv = vsub(pts[1], pts[0]), dd = vlen(dv), up = (m.ucs_points || [])[1];
          var off = up && ucsFromPoints(m) ? up[2] : null, u3 = (m.ucs_points || [])[2];
          var d3 = vlen(vsub(pts[2], pts[0])), skew = u3 && ucsFromPoints(m) ? deg(Math.atan2(Math.abs(u3[0]), u3[1])) : null;
          r = '<table class="wz-res"><tr><td>0 → 2 (ось X)</td><td><b>' + fx(dd / 10, 1) + ' см</b></td><td class="' +
            (dd >= 100 ? "wz-ok" : dd >= 40 ? "wz-warn" : "wz-bad") + '">' + (dd >= 100 ? "хорошо" : "близко — ось неточная, лучше 10–30 см") + "</td></tr>" +
            "<tr><td>0 → 3 (ось Y)</td><td><b>" + fx(d3 / 10, 1) + ' см</b></td><td class="' +
            (d3 >= 100 ? "wz-ok" : d3 >= 40 ? "wz-warn" : "wz-bad") + '">' + (d3 >= 100 ? "хорошо" : "близко — лучше 10–30 см") + "</td></tr>" +
            (skew != null ? "<tr><td>Край 0→3 от оси Y</td><td><b>" + fx(skew, 1) + '°</b></td><td class="' +
              (skew <= 3 ? "wz-ok" : "wz-warn") + '">' + (skew <= 3 ? "края под прямым углом" :
              "X — точно по 0→2, Y — перпендикулярно ему") + "</td></tr>" : "") +
            (off != null ? "<tr><td>Точка 2 по оси фрезы</td><td><b>" + fx(off, 1) + ' мм</b></td><td class="' +
              (Math.abs(off) <= 2 ? "wz-ok" : "wz-warn") + '">' + (Math.abs(off) <= 2 ? "край поперёк фрезы" :
              "край не поперёк фрезы — фреза не перпендикулярна детали?") + "</td></tr>" : "") +
            "<tr><td>Ось фрезы к фланцу</td><td><b>" + fx((m.tool_axis || [0, 0])[0], 0) + "°, " + fx((m.tool_axis || [0, 0])[1], 0) +
            '°</b></td><td class="rs-muted">' + ((m.tool_axis || [0, 0]).every(function (v) { return !v; }) ? "соосно" : "кронштейн") + "</td></tr></table>";
          r += ucsFromPoints(m) ? '<div><span class="rs-tag ok">UCS' + (m.ucs_name ? ": " + esc(m.ucs_name) : " по фрезе") +
            "</span> Ноль — в точке 1, фреза всю программу под углом, как там.</div>" +
            '<div class="rs-muted">Сохраните под именем, чтобы потом загрузить без снятия точек.</div>' :
            '<span class="wz-warn">UCS ещё не посчитан — «Посчитать заново».</span>';
        }
        setHtml($("wz-res"), r);
        $("wz-recalc").disabled = have < 3;
        return;
      }
      if (have < 3) r = '<span class="wz-warn">Не хватает точек: ' + [1, 2, 3].filter(function (k) { return !pts[k - 1]; }).join(", ") + ".</span>";
      else {
        var a = vsub(pts[1], pts[0]), b = vsub(pts[2], pts[0]), d12 = vlen(a), d13 = vlen(b);
        var ang = deg(Math.acos(Math.max(-1, Math.min(1, vdot(a, b) / (d12 * d13 || 1)))));
        var nz = vcross(a, b), nl = vlen(nz) || 1, tiltDeg = deg(Math.acos(Math.min(1, Math.abs(nz[2]) / nl)));
        var cls = function (ok, warn) { return ok ? "wz-ok" : warn ? "wz-warn" : "wz-bad"; };
        r = '<table class="wz-res">' +
          "<tr><td>1 → 2 (ось X)</td><td><b>" + fx(d12 / 10, 1) + ' см</b></td><td class="' + cls(d12 >= 100, d12 >= 40) + '">' +
            (d12 >= 100 ? "хорошо" : "близко — ось неточная, лучше 10–30 см") + "</td></tr>" +
          "<tr><td>1 → 3 (ось Y)</td><td><b>" + fx(d13 / 10, 1) + ' см</b></td><td class="' + cls(d13 >= 100, d13 >= 40) + '">' +
            (d13 >= 100 ? "хорошо" : "близко — лучше 10–30 см") + "</td></tr>" +
          "<tr><td>Угол между краями</td><td><b>" + fx(ang, 1) + '°</b></td><td class="' + cls(Math.abs(ang - 90) <= 3, Math.abs(ang - 90) <= 15) + '">' +
            (Math.abs(ang - 90) <= 3 ? "почти прямой" : "X — точно по 1→2, Y — перпендикулярно ей; точка 3 задаёт только плоскость") + "</td></tr>" +
          "<tr><td>Наклон детали</td><td><b>" + fx(tiltDeg, 1) + "°</b></td><td class=\"rs-muted\">от горизонтали базы робота</td></tr>" +
          "</table>";
        r += m.ucs ? '<div><span class="rs-tag ok">UCS' + (m.ucs_name ? ": " + esc(m.ucs_name) : " посчитан") + "</span> начало " +
          xyz(m.ucs.slice(0, 3), 0) + " мм, углы " + xyz(m.ucs.slice(3), 1) + "°. Ноль программы — в точке 1.</div>" +
          '<div class="rs-muted">Сохраните под именем, чтобы потом загрузить без снятия точек.</div>' :
          '<span class="wz-warn">UCS ещё не посчитан — «Посчитать заново».</span>';
      }
      setHtml($("wz-res"), r);
      $("wz-recalc").disabled = have < 3;
    }
  }
  document.body.classList.toggle("tab-ucs", tab === "ucs");
  $("tabs").querySelectorAll("button").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-tab") === tab); });

  poll();
})();
