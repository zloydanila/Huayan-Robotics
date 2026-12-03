/* Фрезеровщик: страница отдельного сервера (apps/mill/server.py). Опрос /mill/api/state, heartbeat, команды,
   G-code с 3D-просмотром (gcode3d.js и three.js -- из общей панели, /mill/shared/...), джойстик как в общей панели. */
(function () {
  "use strict";
  var API = "/mill/api";
  var POLL_MS = 250, HEARTBEAT_MS = 500, JOG_REPEAT_MS = 100;
  var C = { green: "#4cc192", red: "#ff4066", orange: "#e6a23c" };
  var state = {};
  var view = null, viewLoading = null, shown = "", marksKey = "", resyncAt = 0, runLine = 0;
  var ucsKey = null, logKey = "", tiltEdited = false;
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
  $("tilt-set").addEventListener("click", function () {
    send("tilt", { a: +$("tilt-a").value || 0, b: +$("tilt-b").value || 0 }).then(function () { tiltEdited = false; });
  });
  ["tilt-a", "tilt-b"].forEach(function (id) { $(id).addEventListener("input", function () { tiltEdited = true; }); });
  $("tilt-go").addEventListener("click", function () {
    var t = (state.machine || {}).tilt || [0, 0];
    if (window.confirm("Повернуть фрезу на A " + t[0] + "°, B " + t[1] + "°?\nКончик останется на месте, фланец и шпиндель " +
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
  $("b-air").addEventListener("click", function () { send("run", { lift: Math.max(1, +$("lift").value || 10) }); });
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
      rt.textContent = run.paused ? "пауза" : run.what === "tilt" ? "поворот фрезы" : (run.lift ? "прогон в воздухе" : "работа"); }
    else if (chk) { rt.style.display = ""; rt.className = "rs-tag hd"; rt.textContent = "проверка " + chk.pct + "%"; }
    else if (s.jogging) { rt.style.display = ""; rt.className = "rs-tag hd"; rt.textContent = "джог"; }
    else rt.style.display = "none";

    // сообщения: новые сверху
    var msgs = s.messages || [];
    var lk = msgs.length ? msgs[msgs.length - 1].t + msgs[msgs.length - 1].text + msgs.length : "";
    if (lk !== logKey) {
      logKey = lk;
      $("log").innerHTML = msgs.slice().reverse().map(function (x) {
        return '<div class="' + esc(x.level) + '"><span class="t">' + esc(x.t) + "</span>" + esc(x.text) + "</div>";
      }).join("") || '<span class="rs-muted">пока пусто</span>';
    }

    // инструмент
    var tc = m.tcp_mm || [0, 0, m.tool_len_mm || 0];
    $("tool-info").textContent = m.tcp_at ? "TCP откалиброван " + m.tcp_at.slice(5) + ": X " + fx(tc[0], 2) + " Y " + fx(tc[1], 2) +
      " Z " + fx(tc[2], 2) + " мм (±" + m.tcp_rms_mm + ")" : "сейчас " + (m.tool_len_mm || 0) + " мм" +
      ((m.tool_len_mm || 0) === 0 ? " — кончик = фланец; задайте длину фрезы" : "");
    if (document.activeElement !== $("tool-len") && $("tool-len").value === "") $("tool-len").value = m.tool_len_mm || 0;

    // угол фрезы
    var tl = m.tilt || [0, 0], lvt = (m.live || {}).tilt;
    if (!tiltEdited && document.activeElement !== $("tilt-a") && document.activeElement !== $("tilt-b")) {
      $("tilt-a").value = tl[0]; $("tilt-b").value = tl[1];
    }
    $("tilt-here").disabled = !free || !m.ucs;
    $("tilt-go").disabled = !free || !m.ucs || !!chk;
    $("tilt-info").textContent = !m.ucs ? "Угол считается от детали — сначала задайте UCS." :
      "Задано: A " + fx(tl[0]) + "°, B " + fx(tl[1]) + "°" + (tl[0] === 0 && tl[1] === 0 ? " (перпендикулярно)" : "") +
      (lvt ? " · сейчас: A " + fx(lvt[0]) + "°, B " + fx(lvt[1]) + "°" : "") + ". Программа идёт с заданным углом.";

    // UCS
    [1, 2, 3].forEach(function (n) {
      var p = (m.points || [])[n - 1], u = (m.ucs_points || [])[n - 1], b = document.querySelector('[data-mpt="' + n + '"]');
      b.disabled = !free;
      b.className = "rs-b" + (p ? " success" : "");
      $("mpt" + n).textContent = !p ? "не задана" : u ? "UCS: " + xyz(u) : "база: " + xyz(p, 0);
    });
    $("ucs-calc").disabled = !(m.points && m.points.every(Boolean));
    setHtml($("ucs-info"), m.ucs ? '<span class="rs-tag ok">UCS' + (m.ucs_name ? ": " + esc(m.ucs_name) : "") + "</span> начало " +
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
        "Проверка: красных " + c.counts.bad + ", жёлтых " + c.counts.warn + (c.worst === "bad" ? " — запускать нельзя" : "")) +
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
    $("b-air").disabled = $("b-start").disabled = !!why || !okCheck || !!chk;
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
  poll();
})();
