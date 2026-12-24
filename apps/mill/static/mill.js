/* Фрезеровщик: страница отдельного сервера (apps/mill/server.py). Опрос /mill/api/state, heartbeat, команды,
   G-code с 3D-просмотром (gcode3d.js и three.js -- из общей панели, /mill/shared/...), джойстик как в общей панели. */
(function () {
  "use strict";
  var API = "/mill/api";
  var POLL_MS = 250, HEARTBEAT_MS = 500, JOG_REPEAT_MS = 100;
  var C = { green: "#4cc192", red: "#ff4066", orange: "#e6a23c" };
  var state = {}, lastRendered = 0, owner = window.crypto.getRandomValues(new Uint32Array(1))[0] || 1;
  function calibrationVisible() {
    return tab === "calibration" && !document.hidden && Date.now()-lastRendered < 1200 &&
      (!window.frameElement || window.frameElement.getClientRects().length > 0);
  }
  function walkVisible() {
    if (calibration && calibration.supervising()) return calibrationVisible();
    var g = ((state.machine || {}).surface || {}).guide;
    var visible = g && g.setup ? tab === "ucs" && setupAuto : tab === "surface";
    return visible && !document.hidden && Date.now()-lastRendered < 1200 &&
      (!window.frameElement || window.frameElement.getClientRects().length > 0);
  }
  function stopWalk() {
    var p = (state.machine || {}).surface;
    if ((calibration && calibration.supervising()) || (p && p.guide && p.guide.active && walkMine))
      fetch(API + "/cmd/stop", {method:"POST", keepalive:true})["catch"](function () {});
  }
  var view = null, viewLoading = null, shown = "", marksKey = "", runLine = 0;
  var preview = null, opening = false, initialProgram = true;
  var ucsKey = null, logKey = "";
  var frame = 0, jmode = "hold", jspeed = 10, jstep = 1;
  try {
    frame = +localStorage.getItem("mill.frame") || 0;
    jmode = localStorage.getItem("mill.jmode") || "hold";
    jspeed = +localStorage.getItem("mill.jspeed") || 10;
    jstep = +localStorage.getItem("mill.jstep") || 1;
  } catch (e) { /* без хранилища -- значения по умолчанию */ }
  if (frame !== 1) frame = 0;
  if (jmode !== "step") jmode = "hold";
  if ([2, 10, 30].indexOf(jspeed) < 0) jspeed = 10;
  if ([0.1, 1, 10].indexOf(jstep) < 0) jstep = 1;
  function save(k, v) { try { localStorage.setItem(k, v); } catch (e) { /* ничего */ } }

  function $(id) { return document.getElementById(id); }
  function esc(t) { return String(t == null ? "" : t).replace(/[&<>"]/g, function (c) { return { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]; }); }
  function fx(v, d) { return v == null ? "—" : (+v).toFixed(d == null ? 1 : d); }
  function xyz(v, d) { return v ? v.map(function (c) { return fx(c, d); }).join(", ") : "—"; }
  function bar(pct) { return '<div class="rs-bar"><i style="width:' + Math.max(0, Math.min(100, pct)) + '%"></i></div>'; }
  function fmtTime(s) {
    s = Math.round(s || 0);
    if (s >= 3600) return Math.floor(s / 3600) + " ч " + ("0" + Math.floor(s % 3600 / 60)).slice(-2) + " мин";
    return Math.floor(s / 60) + ":" + ("0" + (s % 60)).slice(-2);
  }
  function tag(node, cls, text) { node.innerHTML = text ? '<span class="rs-tag ' + cls + '">' + esc(text) + "</span>" : ""; }
  function setHtml(node, html) { if (node.__h !== html) { node.__h = html; node.innerHTML = html; } }

  // --- связь с сервером ---------------------------------------------------------------------------
  function api(method, path, body) {
    var opt = { method: method, headers: {} };
    if (body !== undefined) { opt.headers["Content-Type"] = "application/json"; opt.body = JSON.stringify(body); }
    var timeout = path === "/state" ? 2400 : path === "/cmd/stock_capture" ? 6000 : 0;
    var controller = timeout && new AbortController();
    if (controller) opt.signal = controller.signal;
    var timer = controller && setTimeout(function () { controller.abort(); }, timeout);
    return fetch(API + path, opt).then(function (r) { return r.json(); })
      .finally(function () { if (timer) clearTimeout(timer); });
  }
  var pollSeq = 0, renderedSeq = 0, pending = {};
  function cmdError(text) {
    $("cmd-error").textContent = text;
    $("cmd-error").hidden = !text;
  }
  function send(cmd, args) {
    if (cmd === "stop") { stopHold(); stopJog(true); }
    if (!lastRendered && ["surface_extend", "surface_extend_start", "surface_expand", "surface_shift", "stock_capture", "level_measure", "level_turn", "run", "check", "ucs_goto", "resume", "jog_step", "surface_setup_start", "surface_start", "surface_next", "surface_step"].indexOf(cmd) >= 0) {
      cmdError("Нет актуального состояния робота. Дождитесь восстановления связи.");
      return;
    }
    var single = cmd.indexOf("calib_") === 0 || ["surface_extend", "surface_extend_start", "surface_expand", "surface_shift", "run", "check", "ucs_goto", "resume", "pause", "ucs_point", "stock_capture", "level_measure", "level_turn", "ucs_camera", "surface_next", "surface_step", "surface_start", "surface_setup_start"].indexOf(cmd) >= 0;
    if (single && pending[cmd]) return;
    args = args || {};
    var m = state.machine || {};
    if (cmd === "run" && fastServo(m) && (args.force || (m.check && m.check.worst === "bad"))) {
      cmdError(FAST_BLOCKED);
      return;
    }
    if (single) pending[cmd] = true;
    if (cmd === "part_frame" || cmd === "ucs_goto" || (cmd === "jog_step" && args.frame === 1)) {
      args.axes_rev = m.axes_rev;
    }
    if (cmd === "run" || cmd === "check" || cmd === "ucs_goto") {
      args.expected = {program:m.program, digest:preview && preview.digest};
      if (cmd === "run") {
        args.expected.mode = m.mode;
        if (m.mode === "servo") {
          args.period_ms = +$("servo-period").value;
          if (fastServo(m)) args.servo_fast = true;
          $("servo-calc").disabled = $("servo-period").disabled = true;
        }
      }
    }
    if (cmd !== "jog_stop") cmdError("");
    return api("POST", "/cmd/" + cmd, args).then(function (r) {
      if (!r || !r.ok) cmdError(r && r.error || "Команда не принята");
      return poll();
    })["catch"](function () {
      cmdError("Нет подтверждения команды «" + cmd + "». Проверьте состояние робота.");
    }).then(function () {
      if (single) setTimeout(function () { delete pending[cmd]; }, 450);
    });
  }
  function poll() {
    var seq = ++pollSeq;
    return api("GET", "/state").then(function (s) {
      if (seq <= renderedSeq) return;
      if (!s || !s.machine) throw new Error("нет состояния");
      renderedSeq = seq;
      state = s;
      if (initialProgram) {
        initialProgram = false;
        if (s.machine.program) openSaved(s.machine.program, true);
      }
      try {
        render(state);
        lastRendered = Date.now();
      } catch (error) {
        lastRendered = 0;
        stopHold();
        stopJog();
        console.error(error);
        tag($("conn"), "err", "ошибка отображения");
        cmdError("Сервер отвечает, но панель не смогла показать состояние. Обновите страницу.");
      }
    })["catch"](function () {
      if (seq < renderedSeq) return;
      renderedSeq = seq;
      lastRendered = 0;
      stopHold();
      stopJog();
      tag($("conn"), "err", "нет связи с сервером");
    });
  }
  setInterval(poll, POLL_MS);
  setInterval(function () {
    if (Date.now() - lastRendered > 1200) return;
    api("POST", "/heartbeat", walkVisible() ? {owner:owner} : {})["catch"](function () {});
  }, HEARTBEAT_MS);
  window.addEventListener("pagehide", stopWalk);

  $("zero-here").onclick = function () {
    var p = ((state.machine || {}).live || {}).ucs;
    if (!p) return;
    if (window.confirm("Задать ноль программы по текущему положению?\nX " + fx(p[0],2) +
        "  Y " + fx(p[1],2) + "  Z " + fx(p[2],2) + " мм.\nСместится и глубина всей программы. " +
        "Для гравировки от поверхности отмените и выберите «XY здесь» или «Ноль = точка 1». Карта Z сбросится."))
      send("zero_here", {x:p[0], y:p[1], z:p[2]});
  };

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
  function beginOpen(name) {
    closeMaterial();
    initialProgram = false;
    opening = true;
    preview = null;
    shown = "";
    if (view) { view.dispose(); view = null; }
    $("view-ctl").style.display = "none";
    $("view").textContent = "";
    setHtml($("prog-probs"), "");
    setHtml($("prog-sum"), '<span class="rs-muted">Открываю ' + esc(name) + "…</span>");
    tag($("prog-tag"), "", "");
    render(state);
  }
  function showProgram(d, readOnly) {
    opening = false;
    if (!d || d.error) {
      setHtml($("prog-sum"), '<span class="rs-err">' + esc(d ? d.error : "нет ответа") + "</span>");
      tag($("prog-tag"), "err", "ошибка");
      return;
    }
    preview = d;
    if (!readOnly) send("program", { program: d.name });
    var st = d.stats || {}, b = d.cut_bounds || d.bounds;
    tag($("prog-tag"), d.ok ? "ok" : "err", d.ok ? "G-code прочитан" : "есть ошибки");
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
      if (preview !== d) return;
      if (view) view.dispose();
      view = RawshanGcode3D.mount($("view"), d, { height: 420, background: 0xf4f6f8 });
      shown = d.name; marksKey = ""; runLine = 0;
      view.showRapids($("rapids").checked);
      $("view-ctl").style.display = "";
    })["catch"](function () { if (preview === d) $("view").textContent = "Не удалось открыть 3D"; });
  }
  $("file").addEventListener("change", function (e) {
    var f = e.target.files && e.target.files[0];
    e.target.value = "";
    if (!f) return;
    beginOpen(f.name);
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
  function openSaved(n, readOnly, expectedDigest) {
    beginOpen(n);
    api("GET", "/program?name=" + encodeURIComponent(n)).then(function (d) {
      if (expectedDigest && d.digest !== expectedDigest) {
        showProgram({error:"Сохранённая копия изменилась. Выполните сравнение заново."});
        return;
      }
      showProgram(d, readOnly);
    })["catch"](function () { showProgram(null); });
  }
  $("prog-list").addEventListener("change", function (e) {
    if (e.target.value) openSaved(e.target.value, false);
  });
  $("rapids").addEventListener("change", function (e) { if (view) view.showRapids(e.target.checked); });
  $("hl-line").addEventListener("input", function (e) { if (view) view.highlightLine(+e.target.value); });
  $("view-reset").addEventListener("click", function () { if (view) view.resetView(); });
  function materialSetup(m) {
    return JSON.stringify([m.ucs,m.fixed_rpy,m.zero,m.points,m.surface && m.surface.rev,m.mode,m.limits,m.speed_pct]);
  }
  function closeMaterial() {
    var f = $("material-frame");
    if (f.hidden) return;
    f.hidden = true;
    f.removeAttribute("src");
    document.querySelector(".rs-body").inert = false;
    document.body.style.overflow = "";
    $("material-open").focus({preventScroll:true});
  }
  $("material-open").onclick = function () {
    if (this.disabled || !preview || !preview.ok) return;
    var f = $("material-frame");
    f.dataset.setup = materialSetup(state.machine);
    f.src = "/mill/static/material.html?" + new URLSearchParams({name:preview.name, digest:preview.digest, period_ms:+$("servo-period").value});
    f.style.height = "calc(100% - " + document.querySelector(".rs-top").offsetHeight + "px)";
    document.body.style.overflow = "hidden";
    document.querySelector(".rs-body").inert = true;
    f.hidden = false;
    f.focus();
  };
  window.addEventListener("message", function (e) {
    if (e.source === $("material-frame").contentWindow && e.origin === location.origin && e.data === "close-material")
      closeMaterial();
  });
  document.addEventListener("keydown", function (e) { if (e.key === "Escape") closeMaterial(); });

  // --- инструмент, UCS ----------------------------------------------------------------------------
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
  function outward(m) {
    if (!m.outward) return "";
    var v = m.outward;
    return "Отход по +Z детали в осях базы на каждые 10 мм — " +
      v.map(function (d, i) { return "XYZ"[i] + " " + fx(10 * d, 2); }).join(", ") + " мм.";
  }

  // Only an explicit selection on this page can opt the next run into the experiment.
  // A run started from another page is displayed without copying its selection.
  var fastSelected = false;
  var FAST_BLOCKED = "Для ускоренного расчёта устраните красные точки и повторите проверку, в том числе перед прогоном в воздухе.";
  function fastServo(m) {
    return fastSelected && m.mode === "servo" && $("servo-period").value === "10";
  }
  $("servo-period").onchange = function () {
    fastSelected = false;
    render(state);
  };
  $("servo-calc").onchange = function () {
    fastSelected = this.value === "fast";
    render(state);
  };
  function servoOptions(m, busy, ready) {
    var sv = m.run && m.run.servo, period = $("servo-period"), calc = $("servo-calc");
    $("period-row").hidden = m.mode !== "servo";
    period.disabled = busy || !!pending.run;
    if (sv) period.value = String(sv.period_ms);
    var show = m.mode === "servo" && period.value === "10";
    if (!show || !ready) fastSelected = false;
    $("servo-calc-row").hidden = !show;
    calc.disabled = !show || !ready || period.disabled;
    var fast = sv ? sv.servo_fast === true : fastServo(m);
    calc.value = fast ? "fast" : "standard";
    $("mode-note").textContent = m.mode === "servo" ?
      (+period.value > 10 ? "Те же точки, подача " + fx(m.speed_pct * 10 / +period.value, 1) + "% от программы. " : "") +
      (fast ? "Без паузы 5 мс между порциями расчёта. Подача не меняется. " : "") +
      "Сначала проверьте в воздухе. Ползунок действует со следующего запуска. Пауза останавливает поток." : "";
  }
  function servoDetails(sv) {
    var text = sv.period_ms === 10 ? (sv.servo_fast === true ? " · ускоренный расчёт" : " · обычный расчёт") : "";
    var ik = sv.ik;
    if (ik) {
      text += ik.mode === "sampled" ? " · E10-L, шаг до " + ik.stride : " · контроллер в каждой точке";
      text += " · запросов " + ik.requests + " · между опорами " + ik.interpolated;
      if (Number.isFinite(ik.mean_ms)) text += " · запрос в среднем " + fx(ik.mean_ms, 2) + " мс";
      if (Number.isFinite(ik.full_per_s)) text += " · полный расчёт " + ik.full_per_s + " запросов/с";
      if (ik.reason && !(sv.reason || "").includes(ik.reason)) text += " · " + ik.reason;
    }
    if (Number.isFinite(sv.min_buffer_points)) {
      text += " · мин. запас при опросе " + sv.min_buffer_points + " точ. (" + (sv.min_buffer_points * sv.period_ms) + " мс)";
    }
    return text;
  }
  function servoNotice() {
    if ((state.machine || {}).mode !== "servo") return "";
    if ($("servo-period").value === "40") return "ServoEsJ 40 мс. Четверть заданной подачи. Проверьте режим резания отдельно.\n";
    return $("servo-period").value === "20" ?
      "ServoEsJ 20 мс. Все перемещения вдвое медленнее заданной скорости.\n" :
      "ServoEsJ 10 мс. " + (fastServo(state.machine) ? "Ускоренный расчёт углов (эксперимент)." :
        "Обычный расчёт углов.") + " Скорость по ползунку.\n";
  }

  $("b-air").addEventListener("click", function () {
    if (!$("lift").reportValidity()) return;
    var c = (state.machine || {}).check, lift = +$("lift").value;
    if (c && c.min_z != null && c.min_z + lift <= 0) {
      cmdError("Прогон достигает поверхности. Увеличьте подъём или проверьте ноль Z.");
      return;
    }
    if (c && c.worst === "bad") {
      if (fastServo(state.machine)) return cmdError(FAST_BLOCKED);
      if (window.confirm("Проверка нашла красные точки (" + c.counts.bad + ").\nПрогон в воздухе всё равно, на " + lift +
          " мм по +Z детали? Увеличение зазора не гарантирует досягаемость.")) send("run", { lift: lift, force: 1 });
      return;
    }
    send("run", { lift: lift });
  });
  $("b-start").addEventListener("click", function () {
    if (window.confirm(servoNotice() + outward(state.machine || {}) + "\nСтарт резки: рука пойдёт по программе на детали.\nШпиндель включите, когда панель попросит (перед M3). " +
        "Держите руку на «СТОП». Начать?")) send("run", { lift: 0 });
  });

  var fromKey = "";
  $("b-from").addEventListener("click", function () {
    if (!$("from-line").reportValidity()) return;
    var m = state.machine || {}, r = m.resume_at, n = +$("from-line").value;
    var lift = r && r.program === m.program ? +r.lift || 0 : 0, c = m.check;
    if (fastServo(m) && c && c.worst === "bad") return cmdError(FAST_BLOCKED);
    var txt = lift ? "Прогон в воздухе (+" + lift + " мм) со строки " + n : "Резка со строки " + n;
    var warning = lift && c && c.worst === "bad" ? "Проверка нашла красные точки (" + c.counts.bad + ").\n" : "";
    if (!window.confirm(servoNotice() + warning + txt + " программы «" + m.program + "».\nРука отойдёт по +Z детали и перейдёт к началу строки " + n +
        " и спустится на подаче" + (lift ? "" : " (перед спуском попросит включить шпиндель)") +
        ", дальше — по программе.\nДержите руку на «СТОП». Начать?")) return;
    var kw = { lift: lift, from_line: n };
    if (lift && c && c.worst === "bad") kw.force = 1;
    send("run", kw);
  });

  // --- скорость и ограничения ---------------------------------------------------------------------
  $("ovr").addEventListener("input", function (e) { $("ovr-v").textContent = e.target.value + "%"; });
  $("ovr").addEventListener("change", function (e) { send("speed", { pct: +e.target.value }); });
  var LIM_KEYS = ["feed", "rapid", "acc", "blend", "merge"], limRangeKey = "";
  LIM_KEYS.forEach(function (k) {
    var num = $("lim-" + k), rng = $("lim-" + k + "-r");
    rng.addEventListener("input", function () { num.value = rng.value; num.__dirty = true; });
    num.addEventListener("input", function () { rng.value = num.value; num.__dirty = true; });
  });
  $("lim-set").addEventListener("click", function () {
    send("limits", { feed: +$("lim-feed").value, rapid: +$("lim-rapid").value, acc: +$("lim-acc").value,
                     blend: +$("lim-blend").value, merge: +$("lim-merge").value });
    LIM_KEYS.forEach(function (k) { $("lim-" + k).__dirty = false; });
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
    if ((b = e.target.closest("[data-mode]"))) { send("mode", { mode: b.getAttribute("data-mode") }); return; }
    if (jogTimer && e.target.closest("[data-frame],[data-jmode],[data-jspeed],[data-jstep]")) {
      stopJog();
      return;
    }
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
    if (Date.now() - lastRendered > 1200 || autoAxesPending(state.machine)) return;
    var args = {dir:btn.getAttribute("data-jog"), speed:jspeed, frame:frame};
    if (frame === 1) args.axes_rev = state.machine.axes_rev;
    if (jmode === "step") { args.dist = jstep; send("jog_step", args); return; }
    jogBtn = btn; btn.classList.add("held");
    var tick = function () {
      if (Date.now() - lastRendered > 1200 || frame !== args.frame ||
          (frame === 1 && args.axes_rev !== state.machine.axes_rev)) { stopJog(); return; }
      api("POST", "/cmd/jog", args).then(function (r) {
        if (!r || !r.ok) { stopJog(); cmdError(r && r.error || "Джойстик недоступен"); }
      })["catch"](function () { stopJog(); });
    };
    tick();
    jogTimer = setInterval(tick, JOG_REPEAT_MS);
  }
  function stopJog(stopping) {
    if (!jogTimer) return;
    clearInterval(jogTimer); jogTimer = null;
    if (jogBtn) jogBtn.classList.remove("held");
    jogBtn = null;
    if (stopping !== true) send("jog_stop");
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
  document.addEventListener("visibilitychange", function () { if (document.hidden) { stopJog(); stopWalk(); } });
  window.millStopJog = function () { stopJog(); stopWalk(); };          // плитка Milling в пульте останавливает джог, когда страницу закрывают

  // --- отрисовка состояния ------------------------------------------------------------------------
  function wristReport(j) {
    if (!j || !j.current) return '<div class="rs-muted">Недостаточно данных для подбора J6.</div>';
    var q = j.current, best = j.best;
    function degrees(x) { return fx(x, 2) + "°"; }
    var text = '<div class="wrist-report"><b>J6 · при проверке ' + degrees(q.start) + '</b>' +
      '<div>Диапазон пути ' + degrees(q.low) + ' … ' + degrees(q.high) +
      (q.wrap ? ' · скачок угла' : ' · запас ' + degrees(q.margin)) + '</div>';
    if (best) {
      text += '<div class="wrist-alt"><b>Расчётный вариант · J6 ' + degrees(best.start) +
        '</b><div>Запас по пути ' + degrees(best.margin) +
        (best.estimated ? ' · оценка, сверено с контроллером точек: ' + best.probes :
          ' · красных 0 · жёлтых ' + best.warnings) + '</div></div>' +
        '<div>Только прогноз для другого исходного оборота. Рука осталась на месте. ' +
        'Не поворачивайте у детали. Зазоры оснастки и кабели не проверены. После смены положения снова нажмите «Проверить».</div>';
    } else if (j.status === "no_fit") {
      text += '<div>Другой оборот с запасом от 10° без красных точек не найден. Проверьте установку детали и позу руки.</div>';
    }
    return text + '</div>';
  }

  $("tune").onclick = function () { send("tune", {period_ms:+$("servo-period").value}); };
  $("tune-use").onclick = function () {
    var t = state.tuning, mode = $("tune-mode").value;
    if (!t || !t.best || t.period_ms !== +$("servo-period").value) return;
    var c = t.rows[t.best[mode]];
    if (window.confirm("Выбрать " + c.acc + " мм/с² и " + c.pct + "%? Потребуется новая проверка пути.")) {
      send("use_tuning", {token:t.token, period_ms:t.period_ms, profile:mode});
      $("lim-acc").__dirty = false;
    }
  };
  function renderLab(s, m, available) {
    var trace = m.trace || {}, link = $("trace-link");
    $("trace-box").hidden = !trace.id && !trace.error;
    link.hidden = !trace.ready;
    if (trace.ready) link.href = API + "/trace/" + trace.id + ".zip";
    $("trace-info").textContent = (trace.error || (trace.writing ? "Идёт запись…" :
      (trace.reason === "completed" ? "Выполнено" : "Остановлено") + " · программа, карта Z, кадры глубины и движение")) +
      (trace.dropped ? " · пропущено записей " + trace.dropped : "");
    $("tune-panel").hidden = m.mode !== "servo";
    var t = s.tuning, mode = $("tune-mode").value;
    if ($("servo-period").value === "40") {
      $("tune").disabled = $("tune-use").hidden = true;
      $("tune-report").textContent = "Для 40 мс доступен 3D-просмотр. Для частотного сравнения нужны 10 или 20 мс.";
      return;
    }
    var enabled = available && m.check && !m.check.unchecked && m.check.worst !== "bad" && !(m.surface && m.surface.guide);
    $("tune").disabled = !enabled || !!(t && t.busy);
    $("tune-use").hidden = true;
    var note = enabled ? "Сравните планы на текущих настройках." : "Сначала проверьте программу.";
    if (enabled && t && t.period_ms === +$("servo-period").value) {
      if (t.best) {
        var c = t.rows[t.best[mode]], base = t.rows[0];
        note = c.acc + " мм/с² · " + c.pct + "% · " + t.period_ms + " мс\n" +
          "Время " + fx(base.seconds/60,2) + " → " + fx(c.seconds/60,2) + " мин\n" +
          "Пик рывка XYZ " + fx(base.jerk,0) + " → " + fx(c.jerk,0) + " мм/с³";
        if (!t.best[mode]) note += "\nТекущие параметры уже подходят.";
        else $("tune-use").hidden = false;
      } else note = t.error || "Идёт сравнение планов…";
    }
    $("tune-report").textContent = note;
  }

  var seenAxes = null;
  function followAxes(m) {
    if (m.axes_rev == null || m.axes_rev === seenAxes) return;
    seenAxes = m.axes_rev;
    stopJog();
    if (m.ucs || m.part_axes) {
      frame = 1;
      save("mill.frame", frame);
      contactJog();
    }
  }
  function axisText(rot, col) {
    var v = rot.map(function (row) { return row[col]; });
    for (var i = 0; i < 3; i++)
      if (Math.abs(v[i]) >= .996) return (v[i] < 0 ? "−" : "+")+"XYZ"[i]+" базы";
    return "("+xyz(v,2)+")";
  }
  function autoAxesPending(m) {
    if (frame !== 1 || tab !== "ucs" || !setupAuto || m.ucs) return false;
    var pa = m.part_axes, choice = $("setup-turn").value;
    return !pa || !choice || pa.turn !== +choice ||
      (pa.level ? "level" : pa.kind) !== $("setup-kind").value;
  }
  function jogDelta(rot, col) {
    return rot.map(function (row) {
      var d = row[col]*100;
      return Math.abs(d)<.005 ? "0" : (d>0?"+":"")+fx(d,2);
    }).join(" / ");
  }
  function axesText(m) {
    return m.jog_rot ? "X+ → "+axisText(m.jog_rot,0)+" · Y+ → "+axisText(m.jog_rot,1) : "";
  }
  function checkTiming(c) {
    var t = c.timing;
    if (!t || !t.ik_calls || !(t.ik_s>0)) return "";
    var rate = t.ik_calls/t.ik_s, ms = +$("servo-period").value;
    var txt = "Подготовка "+fx(t.prepare_s,2)+" с · ответы контроллера "+fx(t.ik_s,1)+" с · "+fx(rate,1)+" запросов/с.";
    if (t.ik_p95_ms != null) {
      var channel = {fast:"быстрый", standard:"основной", unknown:"не определён"}[t.ik_channel];
      txt += " Запрос IK · медиана "+fx(t.ik_p50_ms,2)+" мс · 95% до "+fx(t.ik_p95_ms,2)+
        " мс · максимум "+fx(t.ik_max_ms,2)+" мс."+(channel ? " Канал SDK · "+channel+"." : "");
    }
    var model = t.model, warn = !!(model && model.full);
    if (model) {
      txt += " E10-L · сверено " + model.verified + " из " + model.calls + ".";
      if (warn) txt += " Переход на контроллер. " + model.reason + ".";
    }
    if (state.machine.mode === "servo")
      txt += " При " + ms + " мс нужно больше " + (1000/ms) + " точек/с. Темп потока измеряется отдельно перед стартом участка.";
    return '<div class="'+(warn ? "wz-warn" : "rs-muted")+'">'+esc(txt)+'</div>';
  }
  function render(s) {
    var m = s.machine || {}, ready = s.status === "ready", run = m.run, chk = m.checking;
    if (ready) followAxes(m);
    var walking = !!(m.surface && m.surface.guide && m.surface.guide.active);
    document.body.classList.toggle("walking", walking);
    $("jog-box").hidden = $("speed-box").hidden = walking;
    $("walk-control").hidden = !walking;
    var stockBusy = !!(s.stock && s.stock.busy) || !!(s.level && s.level.busy);
    var calibrating = !!(s.calibration && s.calibration.busy);
    if (calibration) calibration.render(s, walking || !!run || !!chk || !!s.jogging ||
      !!(m.surface && m.surface.scanning) || stockBusy || opening);
    var busy = calibrating || walking || !!run || !!(m.surface && m.surface.scanning) || stockBusy, free = ready && !busy;
    if ((tab === "prep" || tab === "calibration") && (walking || run)) {
      setTab(walking ? (m.surface.guide.setup ? "ucs" : "surface") : "mill");
      return;
    }
    document.querySelectorAll('[data-tab="prep"]').forEach(function(b){ b.disabled = busy; });
    document.querySelectorAll('[data-tab="calibration"]').forEach(function(b){
      b.disabled = !!run || walking || !!chk || stockBusy || !!(m.surface && m.surface.scanning);
    });
    prep.render(s, preview, busy || !!chk || opening);
    renderLab(s, m, free && !chk && !s.jogging);
    // шапка
    var st = { ready: ["ok", "подключено"], connecting: ["warn", "подключение…"], error: ["err", "ошибка подключения"],
               disconnected: ["hd", "не подключено"] }[s.status] || ["hd", "—"];
    tag($("conn"), st[0], st[1]);
    if (s.offline) tag($("conn"), "hd", "Автономно");
    var build = m.build;
    $("build-warning").hidden = !s.machine || !!(build && build.version === "S18.9");
    var id = build ? build.version + (build.revision ? " · " + build.revision : "") : "версия неизвестна";
    $("mill-build").textContent = "Сервер " + id + (build ? " · E10-L, шаг сверки до " + build.servo_stride : "");
    $("host").title = id;
    $("host").textContent = s.offline ? "Без оборудования" : s.host ? "контроллер " + s.host : "";
    $("b-connect").disabled = s.offline || stockBusy || ready || s.status === "connecting";
    $("b-disconnect").disabled = !ready || busy;
    var rt = $("runtag");
    if (run) { rt.style.display = ""; rt.className = "rs-tag " + (run.paused ? "warn" : "ok");
      rt.textContent = run.paused ? "пауза" : (run.what === "tilt" || run.what === "align") ? "поворот фрезы" : run.what === "goto" ? "подвоз к точке" : (run.lift ? "прогон в воздухе" : "работа"); }
    else if (calibrating) { rt.style.display = ""; rt.className = "rs-tag warn"; rt.textContent = "Калибровка Ferret"; }
    else if (walking) {
      rt.style.display = ""; rt.className = "rs-tag hd";
      rt.textContent = m.surface.guide.setup && !m.surface.guide.setup.grid ? "обход UCS" : "обход Z";
    }
    else if (chk) { rt.style.display = ""; rt.className = "rs-tag hd"; rt.textContent = "проверка " + chk.pct + "%"; }
    else if (s.jogging) { rt.style.display = ""; rt.className = "rs-tag hd"; rt.textContent = "джог"; }
    else rt.style.display = "none";

    var j6 = m.j6_live, notice = $("j6-notice"), failure = m.last_servo_error;
    notice.hidden = !ready || busy || !!chk || s.jogging || !j6 || !j6.warning;
    if (!notice.hidden) {
      notice.classList.toggle("blocked", j6.blocked);
      notice.textContent = "J6 сейчас " + fx(j6.angle, 2) + "° · запас " + fx(j6.margin, 2) + "°. " +
        (j6.blocked ? "Подвоз заблокирован. Минимальный запас 5°. " : "") +
        "Подсказка: если проверка пути упрётся в предел J6, отведите фрезу и размотайте J6 на 360° с пульта.";
    }
    $("servo-error").hidden = !failure || !!run;
    if (failure && !run) {
      $("servo-reason").textContent = failure.time + " · " + failure.program + " · " + (failure.phase || "PushServoEsJ") +
        (failure.period_ms ? " · " + failure.period_ms + " мс" : "") + servoDetails(failure) +
        (failure.chunk ? " · участок " + failure.chunk : "") +
        (failure.accepted != null ? " · принято " + failure.accepted : "") +
        (failure.ik_per_s ? " · при подготовке " + failure.ik_per_s + " точек/с" : "") +
        " — " + (failure.reason || "код " + failure.code);
    }

    // сообщения: новые сверху
    var msgs = s.messages || [];
    var lk = msgs.length ? msgs[msgs.length - 1].t + msgs[msgs.length - 1].text + msgs.length : "";
    if (lk !== logKey) {
      logKey = lk;
      $("log").innerHTML = $("log2").innerHTML = $("log3").innerHTML = msgs.slice().reverse().map(function (x) {
        return '<div class="' + esc(x.level) + '"><span class="t">' + esc(x.t) + "</span>" + esc(x.text) + "</div>";
      }).join("") || '<span class="rs-muted">пока пусто</span>';
    }

    // UCS
    var turn = (m.live || {}).turn;
    setHtml($("ucs-info"), m.ucs ? '<span class="rs-tag ok">UCS' + (m.ucs_name ? ": " + esc(m.ucs_name) : "") + "</span> начало " +
      xyz(m.ucs.slice(0, 3), 0) + " мм. " + outward(m) + "<br>Ориентация фрезы как в точке 1" +
      (turn != null ? (turn > 0.1 ? ' <span class="wz-warn">(сейчас повёрнута от него на ' + fx(turn) + "°)</span>" : " ✓") : "") :
      "UCS не задан — вкладка «Настройка UCS»");
    $("zero").textContent = m.ucs ? "X " + fx(m.zero[0]) + "  Y " + fx(m.zero[1]) + "  Z " + fx(m.zero[2]) + " мм в UCS" : "—";
    $("zero-xy").disabled = !free || !m.ucs;
    $("zero-here").disabled = !free || !m.ucs || !m.live || !m.live.ucs || m.live.outside;
    var dz = m.ucs && m.zero[2];
    $("zero-note").className = dz ? "wz-warn" : "rs-muted";
    $("zero-note").textContent = !m.ucs ? "" : dz ?
      "Ноль Z " + (dz < 0 ? "ниже" : "выше") + " расчётной поверхности на " + fx(Math.abs(dz),3) + " мм. Проверьте глубину." :
      "Если точка 1 уже совпадает с началом программы, ноль менять не нужно. Смена нуля сбросит карту Z.";
    var atPointOne = m.ucs && m.zero.every(function (n) { return n === 0; });
    if (atPointOne) $("zero-note").textContent = "Начало программы совпадает с точкой 1. XYZ = 0.";
    $("zero-reset").disabled = !m.ucs || busy || !!atPointOne;
    $("zero-reset").title = atPointOne ? "Начало уже в точке 1" : "Сбросить смещения XYZ и карту Z";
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
    renderSurface(s, m, free && !chk && !s.jogging);

    // координаты
    var lv = m.live || {};
    ["x", "y", "z"].forEach(function (a, i) {
      $("b" + a).textContent = lv.base ? fx(lv.base[i], 2) : "—";
      $("p" + a).textContent = lv.prog ? fx(lv.prog[i], 2) : "—";
    });
    $("axes-note").textContent = lv.outside ? "Вне карты Z. Высота от плоскости UCS." : !ready ? "Подключитесь — покажу, где кончик." : !m.ucs ?
      "«Деталь» появится, когда задан UCS." : "«Деталь» — от нуля программы в осях UCS.";

    // джойстик
    var axesOk = !!(m.ucs || m.part_axes);
    var mismatch = autoAxesPending(m);
    $("jog-axes").hidden = !axesOk && !mismatch;
    if (axesOk) setHtml($("jog-axes"), frame === 1 ?
      "<b>"+(m.ucs ? "Оси UCS" : "Предварительные оси")+"</b><br>"+esc(axesText(m)) :
      '<span class="wz-warn">Джойстик в базе. Выберите «оси детали» для UCS.</span>');
    if (mismatch) setHtml($("jog-axes"), '<span class="wz-warn">Оси маршрута ещё не применены к джойстику</span>');
    var jogOk = free && !chk && !mismatch && !(frame === 1 && (!axesOk || !m.jog_rot)) && !manualPending(m);
    document.querySelectorAll("[data-jog]").forEach(function (b) { b.disabled = !jogOk; });
    var scanState = m.surface && m.surface.scan;
    $("jog-note").textContent = scanState && scanState.reuse && scanState.reuse.pending ?
      "Пересчёт кадров в новой UCS. Джог заблокирован." :
      m.surface && m.surface.scanning ? "Идёт съёмка. Джог заблокирован." : !ready ? "Подключитесь, чтобы двигать руку." : busy ? "Идёт программа — джог нельзя." :
      mismatch ? "Выберите направление и нажмите «Применить оси к джойстику». Для работы в базе выберите «оси базы»." :
      frame === 1 && !axesOk ? "Оси детали: «Фреза перпендикулярно детали» (мастер UCS, шаг 1) или задайте UCS." :
      frame === 1 && m.jog_rot && tab === "ucs" ?
        "На 100 мм по X+ смещение X / Y / Z базы, мм  " + jogDelta(m.jog_rot,0) +
        ". По Y+  " + jogDelta(m.jog_rot,1) + ". Z+ от детали." :
      jmode === "step" ? "Каждое нажатие — шаг " + jstep + " мм." : "Держите кнопку — рука едет; отпустили — стоит.";

    var same = preview && preview.ok && preview.name === m.program;
    $("material-open").disabled = !!(busy || chk || s.jogging || opening || !same || !preview.stats.moves ||
      (m.ucs_targets && m.ucs_targets.digest && preview.digest !== m.ucs_targets.digest));
    if (!$("material-frame").hidden && ($("material-open").disabled ||
        $("material-frame").dataset.setup !== materialSetup(m))) closeMaterial();
    $("file").disabled = $("prog-list").disabled = opening || busy || !!chk;
    $("mode-seg").querySelectorAll("button").forEach(function (b) { b.disabled = busy || !!pending.run; });
    servoOptions(m, busy, ready);

    // проверка
    var why = !ready ? "подключите робота" : !m.ucs ? "задайте UCS" : !m.program ? "откройте программу" : busy ? "идёт программа" : "";
    if (!why && same && m.ucs_targets && m.ucs_targets.digest && preview.digest !== m.ucs_targets.digest) why = "файл заменён, откройте его заново";
    if (!why && !same) why = "откройте актуальный файл программы";
    if (!why && m.surface && !m.surface.ready) why = "завершите настройку поверхности Z";
    $("b-check").disabled = !!why || !!chk;
    $("why").textContent = chk ? "" : why;
    $("b-ccancel").style.display = chk ? "" : "none";
    var stale = m.check && (!same || m.check.digest !== preview.digest);
    var c = stale ? null : m.check, h = stale ? "Файл и проверка различаются. Откройте актуальную программу и проверьте заново." : "";
    if (chk) {
      var checking = chk.phase === "j6_estimate" ? "Оцениваю другой оборот J6 для «" :
        chk.phase === "j6" ? "Проверяю другой оборот J6 для «" : "Проверяю «";
      var eta = chk.phase === "route" && chk.done && chk.elapsed >= 3 ?
        " · осталось примерно " + Math.ceil(chk.elapsed * (chk.total - chk.done) / chk.done) + " с" : "";
      h = '<div class="rs-muted">' + checking + esc(chk.program) + "»… " + chk.pct + "% · " +
        chk.done + "/" + chk.total + eta + "</div>" + bar(chk.pct);
    }
    else if (c && c.program === m.program) {
      var col = c.worst === "ok" ? C.green : c.worst === "warn" ? C.orange : C.red;
      h = '<div style="color:' + col + '">' + (c.worst === "ok" ? "Проверка: вся траектория в порядке ✓" :
        "Проверка: красных " + c.counts.bad + ", жёлтых " + c.counts.warn + (c.worst === "bad" ?
          (fastServo(m) ? ". " + FAST_BLOCKED : " — «Старт» нельзя, прогон в воздухе — с подтверждением") : "")) +
        '</div><div class="rs-muted">' + c.calls + " расчётов кинематики за " + c.seconds + " с. На просмотре: красные точки — нельзя, " +
        "жёлтые — близко к пределу.</div>" + checkTiming(c) + wristReport(c.j6) + (c.issues || []).map(function (it) {
          return '<div style="color:' + (it[0] === "bad" ? C.red : C.orange) + '">' + esc(it[1]) + "</div>";
        }).join("");
    }
    if (c && c.program === m.program && c.min_z != null)
      h += "<div>Минимальный Z программы с учётом нуля: <b>" + fx(c.min_z,3) + " мм</b> от расчётной поверхности.</div>";
    setHtml($("check-res"), h);
    var mk = c && c.program === shown ? c.program + "/" + c.seconds + "/" + c.marks.length : "";
    if (view && mk !== marksKey) { marksKey = mk; view.setMarks(mk ? c.marks : null); }

    // запуск
    var okCheck = c && c.program === m.program && c.worst !== "bad";
    $("b-start").disabled = !!why || !okCheck || !!chk;
    $("b-air").disabled = !!why || !(c && c.program === m.program) || !!chk || (fastServo(m) && c.worst === "bad");
    $("b-pause").disabled = !run || run.paused;
    $("b-resume").disabled = !run || !run.paused;
    $("b-stop").disabled = !ready;
    var ra = m.resume_at && m.resume_at.program === m.program ? m.resume_at : null;
    var rk = [m.program, c && c.digest, ra && ra.line, ra && ra.lift].join("/");
    if (rk !== fromKey) { fromKey = rk; $("from-line").value = ra ? ra.line : ""; }
    $("b-from").disabled = !!why || !!run || !!chk || !(c && c.program === m.program) ||
      ((fastServo(m) || !(ra && ra.lift)) && c.worst === "bad");
    $("from-note").textContent = ra ? "остановка на строке " + ra.line + (ra.lift ? " (прогон в воздухе +" + ra.lift + " мм)" : "") : "";
    var rh = "";
    if (run) {
      var pct = run.plan_pct != null ? Math.round(run.plan_pct) : run.total ? Math.round(100 * run.done / run.total) : 0;
      rh = "<div>" + (run.lift ? "Прогон в воздухе (+" + run.lift + " мм)" : "Резка") + " «" + esc(run.program) + "»: команда " +
        run.done + " из " + run.total + (run.line ? ", строка " + run.line : "") + ", идёт " + fmtTime(run.elapsed_s) +
        (run.remaining_s != null ? ", осталось ≈ <b>" + fmtTime(run.remaining_s) + "</b>" +
          (run.slow && run.slow > 1.3 ? ' <span class="rs-muted">(рука в ' + run.slow + " раза медленнее плана)</span>" : "") : "") +
        (run.paused ? " — <b>пауза</b>" : "") + "</div>" + bar(pct) +
        (run.prompt ? '<div style="color:' + C.orange + '">' + esc(run.prompt) + "</div>" : "");
      if (run.servo) {
        var sv = run.servo, phase = {ik:"расчёт углов", prefill:"заполнение буфера", running:"поток", pause:"пауза"};
        rh += '<div class="rs-muted">ServoEsJ · ' + sv.period_ms + ' мс' + esc(servoDetails(sv)) + ' · участок ' + sv.chunk + "/" + sv.chunks + " · " +
          phase[sv.phase] + " · рассчитано " + sv.solved + ", принято " + sv.accepted + " из " + sv.points +
          " точек" + (sv.ik_per_s ? " · при подготовке " + sv.ik_per_s + " точек/с" : "") +
          (sv.filter_reason ? " · фильтр углов отключён (" + esc(sv.filter_reason) + ")" : "") +
          ". Прогресс движения оценочный.</div>";
      }
      if (view && same && run.line && run.line !== runLine) {
        runLine = run.line;
        if (view.setProgress) view.setProgress(run.line); else view.highlightLine(run.line);
        $("hl-line").value = run.line;
      }
    } else {
      if (runLine && view) view.highlightLine(+$("hl-line").value || 0);    // работа кончилась -- обычный вид
      runLine = 0;
      if (!okCheck && !why) rh = '<div class="rs-muted">Перед запуском — «Проверить».</div>';
    }
    // фреза на 3D: где кончик сейчас, в координатах программы (той, что на просмотре)
    var lv = m.live;
    if (view && view.setTool) view.setTool(lv && lv.prog && shown === m.program ? lv.prog : null, !!run);
    setHtml($("run"), rh);

    // скорость и ограничения
    if (document.activeElement !== $("ovr") && m.speed_pct) { $("ovr").value = m.speed_pct; $("ovr-v").textContent = m.speed_pct + "%"; }
    segOn("mode-seg", "data-mode", m.mode || "queue");
    $("queue-note").hidden = m.mode === "servo";
    var lim = m.limits || {}, rng = m.limits_range;
    if (rng && JSON.stringify(rng) !== limRangeKey) {          // верх полей -- с учётом скорости контроллера
      limRangeKey = JSON.stringify(rng);
      LIM_KEYS.forEach(function (k) {
        if (!rng[k]) return;
        [$("lim-" + k), $("lim-" + k + "-r")].forEach(function (el) { el.min = rng[k][0]; el.max = rng[k][1]; });
        $("lim-" + k + "-r").title = "до " + rng[k][1] + ((k === "feed" || k === "rapid") && m.lin_vmax && rng[k][1] === m.lin_vmax ?
          " — предел контроллера" : "");
      });
    }
    LIM_KEYS.forEach(function (k) {
      var num = $("lim-" + k);
      if (!num.__dirty && document.activeElement !== num && lim[k] != null) { num.value = lim[k]; $("lim-" + k + "-r").value = lim[k]; }
    });
  }

  jogUi();
  loadList();

  // --- вкладки и мастер UCS -----------------------------------------------------------------------
  var tab = "mill", wz = 1, wzTake = 0, wzTakeKey = "", wzComputed = "";
  try {
    tab = localStorage.getItem("mill.tab");
    if (tab !== "surface" && tab !== "ucs" && tab !== "prep" && tab !== "calibration") tab = "mill";
    if (location.hash === "#prep") tab = "prep";
    if (location.hash === "#calibration") tab = "calibration";
    wz = Math.max(1, Math.min(5, +localStorage.getItem("mill.wz") || 1));
  } catch (e) { /* ничего */ }
  function wzMove(d) { setWz(wz + d); }
  function setTab(t) {
    closeMaterial();
    if (t !== tab) { stopJog(); stopHold(); stopWalk(); }
    if (t === "ucs" && t !== tab) contactJog();
    tab = t; save("mill.tab", t);
    document.body.classList.toggle("tab-ucs", t === "ucs");
    document.body.classList.toggle("tab-calibration", t === "calibration");
    document.body.classList.toggle("tab-prep", t === "prep");
    document.body.classList.toggle("tab-surface", t === "surface");
    $("tabs").querySelectorAll("button").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-tab") === t); });
    render(state);
  }
  function setWz(n) { wz = Math.max(1, Math.min(5, n)); save("mill.wz", wz); wzTake = 0; render(state); }
  document.addEventListener("click", function (e) {
    var t = e.target.closest("[data-tab]");
    if (t) { setTab(t.getAttribute("data-tab")); return; }
    var w = e.target.closest("[data-wz]");
    if (w) setWz(+w.getAttribute("data-wz"));
  });
  $("wz-back").addEventListener("click", function () { wzMove(-1); });
  function contactJog() {
    stopJog();
    jmode = "hold"; save("mill.jmode", jmode);
    jspeed = 2; save("mill.jspeed", jspeed);
    jogUi();
  }
  // The select is a proposal until the server confirms the frame. Never
  // move with a previous direction while the operator is editing it.
  var manualRev = null, manualEditing = false;
  function manualPending(m) {
    return tab === "ucs" && !setupAuto && !m.ucs && manualEditing;
  }
  $("wz-turn").oninput = function () {
    stopJog();
    var pa = state.machine.part_axes;
    manualEditing = this.value !== "" && (!pa || pa.turn !== +this.value || pa.kind !== this.dataset.kind);
    render(state);
  };
  $("wz-part-frame").addEventListener("click", function () {
    var m = state.machine, select = $("wz-turn");
    if (this.disabled || (!m.ucs && !select.value)) return;
    send("part_frame", {kind:m.ucs ? "ucs" : select.dataset.kind, turn:m.ucs ? 0 : +select.value});
  });
  $("wz-goto").addEventListener("click", function () {
    var t = ((state.machine || {}).ucs_targets || {}), p = (t.pts || {})[wz];
    var axes = state.machine.part_axes;
    if (!state.machine.ucs_retract || !axes || !state.machine.tool_axis_verified) return;
    var rotation = state.machine.jog_rot;
    if (!p || !rotation || manualPending(state.machine)) return;
    var delta = rotation.map(function(row){return fx(10 * row[2], 2);}).join(" / ");
    var xy = rotation.map(function(row){return fx(p[0]*row[0]+p[1]*row[1], 2);}).join(" / ");
    if (!window.confirm("Подвезти фрезу к точке " + wz + " (угол программы X " + p[0] + ", Y " + p[1] + " мм от точки 1)?\n" +
        "Смещение угла от точки 1 по X / Y / Z базы, мм  "+xy+"\n"+
        "Отход по +Z детали минимум 10 мм. Первые 10 мм по X / Y / Z базы: " + delta + " мм.\nПосле проверки позиции — перенос и остановка в 5 мм от расчётной плоскости точки 1. Проверьте направление и свободный путь.")) return;
    send("ucs_goto", { n: wz });
    frame = 1; save("mill.frame", frame);                 // касание -- Z− в осях детали
    contactJog();
  });
  $("wz-p4clear").addEventListener("click", function () { send("ucs_point_clear", { n: 4 }); });
  $("wz-recalc").addEventListener("click", function () { send("tool_axis_from_points"); });
  $("wz-next").addEventListener("click", function () {
    if (wz === 5) { setTab("mill"); return; }
    wzMove(1);
  });
  $("wz-take").addEventListener("click", function () {
    if (wz < 1 || wz > 4) return;
    wzTake = wz; wzTakeKey = (state.machine || {}).touch_seq;
    send("ucs_point", { n: wz });
  });
  function ptsKey(m) { return JSON.stringify([m.points, m.tool_axis, m.touch_seq]); }
  function ucsFromPoints(m) {          // UCS посчитан из нынешних точек: 1 -- в нуле, 2 -- на оси X (3 -- в плоскости XY)
    var u = m.ucs_points || [], e = 0.05;
    var base = !!(m.ucs && u[0] && u[1] && Math.abs(u[0][0]) < e && Math.abs(u[0][1]) < e && Math.abs(u[0][2]) < e &&
      Math.abs(u[1][1]) < e);
    return base && m.ucs_mode === "tool" && !!u[2] && u[2][1] > 0 && Math.abs(u[1][2]) < e && Math.abs(u[2][2]) < e;
  }

  function cameraUcs(m) { return !!m.ucs && m.ucs_source === "camera"; }

  function vsub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function vlen(a) { return Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
  function vdot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function vcross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
  function deg(r) { return r * 180 / Math.PI; }

  // схема: деталь сверху, точки 1, 2, 3 и оси
  function wzPic(step, m) {
    var pts = m.points || [];
    function dot(n, x, y) {
      var cur = step === n, done = !!pts[n - 1];
      var fill = cur ? "#3790fc" : done ? "#4cc192" : "#3d444f";
      return (cur ? '<circle cx="' + x + '" cy="' + y + '" r="16" fill="none" stroke="#3790fc" stroke-width="2" opacity=".5"/>' : "") +
        '<circle cx="' + x + '" cy="' + y + '" r="10" fill="' + fill + '" stroke="#fff" stroke-width="1.5"/>' +
        '<text x="' + x + '" y="' + (y + 4) + '" fill="#fff" font-size="12" font-weight="700" text-anchor="middle">' + n + "</text>";
    }
    return '<svg viewBox="0 0 240 220">' +
      '<rect x="40" y="30" width="180" height="140" rx="3" fill="#3d444f" stroke="#8b929d"/>' +
      '<text x="130" y="105" fill="#8b929d" font-size="12" text-anchor="middle">деталь (вид со стороны фрезы)</text>' +
      '<line x1="40" y1="170" x2="225" y2="170" stroke="#ff4066" stroke-width="2" marker-end="url(#ax)"/>' +
      '<line x1="40" y1="170" x2="40" y2="20" stroke="#4cc192" stroke-width="2" marker-end="url(#ax)"/>' +
      '<defs><marker id="ax" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">' +
      '<path d="M0 0L10 5L0 10z" fill="#e8eaed"/></marker></defs>' +
      '<text x="226" y="188" fill="#ff4066" font-size="13" font-weight="700">+X</text>' +
      '<text x="14" y="26" fill="#4cc192" font-size="13" font-weight="700">+Y</text>' +
      dot(1, 40, 170) + dot(2, 170, 170) + dot(3, 40, 70) + dot(4, 170, 70) +
      '<text x="40" y="205" fill="#b9bfc8" font-size="11" text-anchor="middle">ноль</text>' +
      '<text x="105" y="160" fill="#b9bfc8" font-size="10" text-anchor="middle">10–30 см</text></svg>';
  }

  var WZ_TEXT = {
    1: ["Ноль — начало детали", "<p><b>Поставьте фрезу перпендикулярно детали</b> (к стене или вниз к столу) и больше её " +
      "не поворачивайте. Для новой установки выберите направления X и Y и подтвердите их кнопкой «Фреза перпендикулярно детали». " +
      "На столе при 180° кнопка X+ ведёт по −X базы, Y+ по −Y. Проверьте обе оси и отход <b>Z+</b> от детали. " +
      "Если ось фрезы ещё неизвестна, снимите первые три точки в осях базы.</p>" +
      "<p>Для Ferret заранее нанесите видимую метку на месте касания, чуть отступив от кромки.</p>" +
      "<p>Точка 1 задаёт начало координат и ориентацию фрезы: джойстик дальше держит её сам. Запись точки 1 сбросит " +
      "остальные касания. Ось фрезы панель возьмёт по касаниям — калибровка над столом не нужна.</p>"],
    2: ["Точка 2 — вдоль края, +X", "<p><b>Если G-code уже открыт</b> — «Подвезти к точке 2»: рука сама встанет над правым " +
      "нижним углом программы, останется подвести Z− удержанием до касания. Точки 3 и 4 — так же.</p><p>Вручную: отведите фрезу от детали (Z+), переведите " +
      "<b>вдоль края детали</b> (X+) <b>не поворачивая</b> и подведите до касания. Направление 1 → 2 станет <b>+X</b>, " +
      "+Y — влево от него, если смотреть со стороны фрезы.</p><span class=\"rs-muted\">Касайтесь поверхности так же, как в нуле: " +
      "по высоте трёх касаний панель строит плоскость детали (Z = 0 — во всех трёх точках). Чем дальше точка, тем точнее.</span>"],
    3: ["Точка 3 — вдоль другого края, +Y", "<p>Так же, <b>не поворачивая</b>, переведите фрезу вдоль <b>другого края</b> (Y+) " +
      "детали и коснитесь поверхности. Направление 1 → 3 задаст сторону <b>+Y</b>.</p><span class=\"rs-muted\">Если смотреть со " +
      "стороны фрезы, точка 3 должна быть слева от направления 1 → 2 (против часовой стрелки). Справа — панель не примет: " +
      "деталь вырезалась бы зеркально; тогда поменяйте края местами или возьмите ноль в другом углу.</span>"],
    4: ["Точка 4 — дальний угол (можно пропустить)", "<p>Так же, <b>не поворачивая</b>, коснитесь поверхности в " +
      "<b>дальнем углу</b> детали — напротив нуля (конец X и конец Y). Панель увидит, на сколько угол отходит от плоскости " +
      "трёх точек, и <b>поправит Z</b>: программа пойдёт по поверхности через все четыре угла — перекос детали и просадка " +
      "руки на вылете учтены.</p><span class=\"rs-muted\">Не нужно — «Далее →»: UCS по трём точкам, без поправки.</span>"],
    5: ["Итог", ""]
  };

  var setupAuto = false, setupRun = null, setupDone = null;
  $("setup-manual").onclick = function () {
    setupAuto = false;
    contactJog();
    setWz(1);
  };
  $("setup-auto").onclick = function () {
    contactJog();
    setupAuto = true;
    wzTake = 0;
    render(state);
  };
  function setupDirections(kind, select) {
    select = select || $("setup-turn");
    if (select.dataset.kind === kind) return;
    select.dataset.kind = kind;
    select.length = 0;
    var table = kind === "table" || kind === "level";
    var names = table ? ["+X", "+Y", "−X", "−Y"] : ["вправо", "вверх", "влево", "вниз"];
    if (table || select.id === "wz-turn") select.add(new Option(table ? "Выберите оси базы" : "Выберите направление", ""));
    names.forEach(function (name, i) {
      select.add(new Option(i*90+"° · X "+name+" · Y "+names[(i+1)%4]+(table ? " базы" : ""), i*90));
    });
  }
  function setupVectors(g) {
    var a = g.setup;
    function vector(col, length) {
      return a.axes.map(function (r) { return fx(length*r[col],2); }).join(" / ");
    }
    return "Смещения по X / Y / Z базы, мм\nОтход  "+vector(2,g.clearance)+
      "\n1 → 2 по X  "+vector(0,a.extent[0])+"\n2 → 4 по Y  "+vector(1,a.extent[1])+"\n4 → 3 по −X  "+vector(0,-a.extent[0]);
  }
  function gridWait() {
    return +$("setup-size").value ? +$("setup-grid-wait").value : 12;
  }
  function setupArgs() {
    return {turn:+$("setup-turn").value, kind:$("setup-kind").value, size:+$("setup-size").value,
      clearance:+$("setup-height").value, grid_wait:gridWait()};
  }
  ["setup-kind", "setup-turn", "setup-size", "setup-height", "setup-view", "setup-grid-wait"].forEach(function (id) {
    $(id).oninput = function () {
      stopJog();
      setupDone = null;
      if (id === "setup-kind") $("setup-view").value = "";
      if (id === "setup-view") $("setup-turn").value = this.value;
      if (id === "setup-kind" || id === "setup-size") $("setup-grid-wait").value = "12";
      render(state);
    };
  });
  $("setup-axes").onclick = function () {
    var m = state.machine, args = setupArgs();
    if (this.disabled || this.hidden || m.ucs || !$("setup-turn").value || Date.now()-lastRendered > 1200) return;
    stopJog();
    send("part_frame", {kind:args.kind, turn:args.turn});
  };
  $("setup-plan").onclick = function () {
    if (!$("setup-height").reportValidity() || !$("setup-turn").value) return;
    setupDone = null;
    sfSend("setup", setupArgs());
  };
  $("setup-start").onclick = function () {
    var g = state.machine.surface.guide;
    if (!g || !g.setup || g.active || !walkVisible() || this.disabled) return;
    var args = setupArgs();
    var extra = args.kind === "level" ? "Стол параллелен XY базы, отход по +Z базы проверен?\n" : "";
    if (args.grid_wait === 9) extra += "После углов подход до +9 мм. Подтверждаете свободный путь и перепад не более ±6 мм от UCS?\n";
    if (window.confirm($("setup-direction").textContent+"\n\n"+extra+
        "Фреза касается точки 1, шпиндель выключен? Проверены направление отхода, вся область, крепёж, кабели и свободный путь руки? В зоне нет людей?\n" +
        "Старт заменит текущую UCS и карту, запишет точку 1 и сразу запустит отход. После каждого подтверждения рука продолжит движение. Резка не запустится.")) {
      walkMine = true;
      sfSend("setup_start", Object.assign(args, {owner:owner}));
    }
  };
  $("setup-review").onclick = function () { setTab(setupDone.size || cameraUcs(state.machine) ? "surface" : "mill"); };
  $("setup-ucs-save").onclick = function () {
    // Двоеточие в имени UCS нельзя -- время через дефис.
    var d = new Date(), two = function (v) { return ("0" + v).slice(-2); };
    var nm = $("setup-ucs-name").value.trim() ||
      "авто " + two(d.getDate()) + "." + two(d.getMonth() + 1) + " " + two(d.getHours()) + "-" + two(d.getMinutes());
    send("ucs_save", { ucs: nm });
    $("setup-ucs-name").value = "";
  };

  function setupDrawing(a, count) {
    var w = a.extent[0], h = a.extent[1], turn = a.turn/90;
    var scale = turn%2 ? Math.min(244/h, 210/w) : Math.min(244/w, 210/h);
    var dx = (turn%2 ? h : w)*scale, dy = (turn%2 ? w : h)*scale, x = 160-dx/2, y = 137+dy/2;
    var nodes = [[0,0,1],[w,0,2],[w,h,4],[0,h,3]];
    if (a.size) {
      for (var j = 0; j < a.size; j++) for (var i = 0; i < a.size; i++) {
        if ((!i || i === a.size-1) && (!j || j === a.size-1)) continue;
        var col = j%2 ? a.size-1-i : i;
        nodes.push([w*col/(a.size-1), h*(a.size-1-j)/(a.size-1), ""]);
      }
    }
    var points = nodes.map(function (p) {
      var u = p[0], v = p[1], q = [[u,v],[h-v,u],[w-u,h-v],[v,w-u]][turn];
      return [x+q[0]*scale, y-q[1]*scale];
    });
    var labels = ["+X "+fx(w)+" мм", "+Y "+fx(h)+" мм"];
    return '<svg viewBox="0 0 320 286" role="img" aria-label="Обход углов 1, 2, 4, 3 и узлов карты Z">' +
      '<rect x="'+x+'" y="'+(y-dy)+'" width="'+dx+'" height="'+dy+'" fill="#182739" stroke="#546577"/>' +
      '<polyline points="'+points.join(" ")+'" fill="none" stroke="#639cdc" stroke-width="2" stroke-dasharray="5 4"/>' +
      '<g text-anchor="middle" fill="#c6d6e8" font-size="13"><text x="160" y="'+(y+32)+'">'+labels[turn%2]+(turn===0 || turn===3 ? ' →' : ' ←')+'</text>' +
      '<text transform="translate('+(x-21)+' 137) rotate(-90)">'+labels[1-turn%2]+(turn<2 ? ' →' : ' ←')+'</text>' +
      points.map(function (p,i) {
        var c = i<count ? "#4cc192" : i===count ? "#f5b345" : "#91b6e1";
        return '<g transform="translate('+p.join(" ")+')"><circle r="'+(i<4 ? 12 : 6)+'" fill="'+c+'"/>' +
          (i===count ? '<circle r="16" stroke="'+c+'" fill="none"/>' : "") +
          '<text y="4" font-weight="bold" fill="#101a26">'+nodes[i][2]+'</text></g>';
      }).join("") + '</g></svg>';
  }

  function renderSetup(m, free) {
    var p = m.surface || {}, g = p.guide, a = g && g.setup, active = !!(a && g.active);
    if (active) {
      setupAuto = true;
      setupRun = a;
      $("setup-kind").value = a.kind;
      setupDirections(a.kind);
      $("setup-turn").value = a.turn;
      $("setup-size").value = a.size;
      $("setup-grid-wait").value = a.grid_wait || 12;
      $("setup-height").value = g.clearance;
    } else if (setupRun) {
      setupDone = !p.notice && m.ucs && (!setupRun.size || p.applicable) ? setupRun : null;
      setupRun = null;
    }
    if (setupDone && (!m.ucs || m.program !== setupDone.program || (setupDone.size && !p.applicable && !p.ready))) setupDone = null;
    $("setup-manual").disabled = $("setup-auto").disabled = !!(g && g.active);
    $("setup-manual").classList.toggle("on", !setupAuto);
    $("setup-auto").classList.toggle("on", setupAuto);
    $("setup-classic").hidden = setupAuto;
    $("setup-pane").hidden = !setupAuto;
    if (!setupAuto) return false;
    var kind = $("setup-kind").value, size = +$("setup-size").value, t = m.ucs_targets || {};
    setupDirections(kind);
    var choice = $("setup-turn").value, table = kind !== "wall", view = $("setup-view").value;
    $("setup-view-row").hidden = !table;
    $("setup-grid-row").hidden = !size;
    $("setup-view").disabled = $("setup-grid-wait").disabled = active;
    var fromSeat = table && view !== "";
    var rotation = table ? (fromSeat ? (+choice - Number(view) + 360)%360 : 0) : +choice;
    $("setup-view-label").textContent = fromSeat ? "Вид с вашего места" : table ? "В осях программы" : "Вид от робота";
    var match = a && choice && a.turn === +choice && a.kind === kind && a.size === size && g.clearance === +$("setup-height").value &&
      (a.grid_wait || 12) === gridWait() && a.program === m.program && a.digest === t.digest;
    var issue = !choice ? "Укажите направление X и Y от точки 1 в осях базы." :
      !m.tool_axis_verified ? "Сначала вручную снимите три точки и нажмите «Посчитать UCS». После смены крепления проверьте ось заново." :
      !t.ok ? (t.reason || "Откройте G-code.") : !preview || preview.digest !== t.digest ? "Откройте актуальный G-code." : "";
    var total = size ? size*size : 4, done = !!setupDone;
    var count = active ? g.index+1 : done ? total : 0;
    var dirs = ["вправо", table ? "от вас" : "вверх", "влево", table ? "к вам" : "вниз"];
    var desc = !choice ? "Укажите, куда направлена +Y базы, или выберите оси вручную." :
      table && !fromSeat ? "Схема в осях детали. Сверьте направление в базе." :
      "1 → 2 "+dirs[rotation/90]+" · 2 → 4 "+dirs[(rotation/90+1)%4]+" · 4 → 3 "+dirs[(rotation/90+2)%4]+".";
    if (kind === "level") desc += "\nТолько для стола, параллельного XY базы. Отход по +Z базы.";
    if (gridWait() === 9) desc += "\nСетка после углов до +9 мм. Только при известном рельефе в пределах ±6 мм от UCS.";
    $("setup-file").textContent = (m.program || "G-code не выбран") + " · " + total + (size ? " касаний" : " касания");
    setHtml($("setup-drawing"), t.ok ? setupDrawing({extent:t.size,size:size,turn:rotation},count) : "");
    $("setup-progress").style.width = 100*count/total+"%";
    $("setup-kind").disabled = $("setup-turn").disabled = $("setup-size").disabled = $("setup-height").disabled = active;
    var apply = $("setup-axes");
    apply.hidden = active || done || !!m.ucs || !choice || (!autoAxesPending(m) && frame === 1);
    apply.disabled = !free || !m.axes_rev || !!jogTimer || (kind === "level" && !m.tool_axis_verified);
    if (!active && !done) {
      if (m.ucs) desc += "\nДжойстик остаётся в "+(frame === 1 ? "текущей UCS. "+axesText(m) : "осях базы")+". Выбор выше задаёт новый маршрут.";
      else if (!apply.hidden) desc += "\nЧтобы вести по осям маршрута до точки 1, примените их к джойстику. Рука останется на месте.";
      if (table && !fromSeat) desc += "\nНе знаете направления базы? В ручном режиме точка 2 задаёт X+ от точки 1, точка 3 — сторону Y+.";
    }
    $("setup-plan").disabled = !free || !!issue;
    $("setup-plan").hidden = active;
    $("setup-plan").textContent = done ? "Новая настройка" : match ? "Пересчитать" : "Рассчитать от точки 1";
    $("setup-start").hidden = active || !match;
    $("setup-start").disabled = !free || !!issue || !match;
    $("setup-review").hidden = !done;
    $("setup-save-row").hidden = !done;
    $("setup-ucs-save").disabled = !m.ucs;
    $("setup-ucs-save").textContent = done && m.ucs_name ? "Сохранено: «" + m.ucs_name + "» · ещё раз" : "Сохранить UCS";
    $("setup-review").textContent = size ? "Проверить карту Z →" : cameraUcs(m) ? "Снять карту Z →" : "К проверке пути →";
    $("setup-alert").textContent = p.notice || (!active && !done && issue) || "";
    $("setup-title").textContent = active ? (count === total ? "Завершаю обход" :
      (count < 4 ? "Угол UCS "+a.order[g.index] : "Сетка Z") + " · касание "+(count+1)+" из "+total) :
      done ? "UCS готова" : match ? "Сверьте маршрут до старта" : "Точка 1 · ноль рисунка на детали";
    $("setup-hint").textContent = active ? (g.phase === "wait" ?
      "Подведите выключенную фрезу кнопками Z. Подтвердите только реальное касание. Сразу начнётся отход." :
      g.label + ". Оставайтесь на вкладке. Для отмены нажмите СТОП.") :
      done ? (size ? "Сверьте высоты и отдельно примените карту Z." : cameraUcs(m) ?
        "Лист неровный: наклон взят со снимка, а не с углов. Сохраните UCS и снимите карту Z. Без неё запуск закрыт." : "Ноль программы в точке 1. Проверьте путь перед запуском.") :
      "Выключите шпиндель. Коснитесь нижнего левого угла области рисунка, оставив место для всего прямоугольника. Фреза перпендикулярна детали. Если рельеф неизвестен или выходит за ±6 мм, выберите ручной режим.";
    var direction = desc + "\nУглы 1 → 2 → 4 → 3" + (size ? ", затем ещё "+(total-4)+" точек сетки." : ".");
    if (table && !fromSeat && !active && !done && m.ucs && Math.abs(m.ucs[3]) <= 5 && Math.abs(m.ucs[4]) <= 5) {
      var yaw = m.ucs[5], nearest = Math.round(yaw/90)*90;
      if (Math.abs(yaw-nearest) <= 5)
        direction += "\nПо текущей UCS ближайший вариант "+((nearest+360)%360)+"°. Сверьте обе оси заново.";
    }
    if (match) {
      direction += "\n" + setupVectors(g) +
        "\nОжидание над углами +"+g.wait_z+" мм"+(size ? ", сетка +"+gridWait()+" мм" : "")+". Контакт определяете вы.";
      if (kind === "table") {
        var dx = a.extent[0]*a.axes[2][0], dy = a.extent[1]*a.axes[2][1];
        var rise = [dx,dy,dx+dy].sort(function (x,y) {return Math.abs(y)-Math.abs(x);})[0];
        if (Math.abs(rise) >= 6) {
          direction += "\nПо оси фрезы перепад расчётной плоскости по Z базы до "+fx(rise,2)+" мм.";
          if (!active && !p.notice) $("setup-alert").textContent =
            "Для ровного стола предел подвода может наступить до касания. Сверьте параллельность XY базы и выберите подходящий режим.";
        }
      }
    }
    if (active) {
      var target = g.stops[g.index];
      if (!a.grid && g.index === a.order.length) $("setup-title").textContent = "Отход и расчёт UCS";
      if (target) direction += "\nЦель  X "+fx(target[1][0])+"   Y "+fx(target[1][1])+" мм";
      walkControls(g, a.xyz, !!target && Math.abs(a.xyz[2]) <= 6 &&
        Math.hypot(a.xyz[0]-target[1][0], a.xyz[1]-target[1][1]) <= .2);
      $("walk-z").textContent = (a.grid ? "Z от UCS  " : "Z от плоскости точки 1  ") + fx(a.xyz[2],2)+" мм";
    }
    $("setup-direction").textContent = direction;
    return true;
  }

  $("level-measure").onclick = function () {
    if (this.disabled) return;
    stopJog();
    send("level_measure");
  };
  $("level-turn").onclick = function () {
    var v = state.level || {};
    if (this.disabled || v.phase !== "ready") return;
    if (window.confirm("Рука повернётся на месте на " + fx(v.deg, 2) + "°. Кончик фрезы при этом сместится.\n" +
        "Шпиндель выключен, рядом с рукой никого, кабели свободны?\n\nТекущие касания и UCS будут сброшены."))
      send("level_turn", {rev:v.rev});
  };
  $("level-ucs").onclick = function () {
    if (this.disabled) return;
    if (window.confirm("Ноль и высота возьмутся из точки 1, направление X — из точки 2, наклон — со снимка.\n" +
        "Деталь после снимка не двигали? Перед резом понадобится скан и проверка высоты."))
      send("ucs_camera");
  };
  function renderLevel(s, m, free) {
    var v = s.level || {phase:"idle"}, pts = m.points || [], n = m.surface_normal, text;
    var idle = free && !m.checking && !s.jogging;
    $("level-measure").disabled = !idle;
    $("level-turn").hidden = v.phase !== "ready";
    $("level-turn").disabled = !idle;
    if (v.phase === "ready") $("level-turn").textContent = "Повернуть фрезу на " + fx(v.deg, 2) + "°";
    $("level-ucs").hidden = !(n && pts[0] && pts[1] && m.ucs_source !== "camera");
    $("level-ucs").disabled = !idle;
    var seen = "До детали " + v.distance + " мм, ровность " + fx(v.rms, 2) + " мм." +
      (v.corrected ? "" : " Наклон камеры ещё не измерен сканом: ошибка до 0,5°.");
    text = v.phase === "measure" ? "Снимаю поверхность. Рука стоит." :
      v.phase === "ready" ? "Фреза отклонена от поверхности на " + fx(v.deg, 2) + "° (X " + fx(v.tilt_x, 2) + "°, Y " +
        fx(v.tilt_y, 2) + "°). Рука повернётся только после подтверждения.\n" + seen :
      v.phase === "turn" ? "Поворачиваю фрезу на " + fx(v.deg, 2) + "°." :
      v.phase === "check" ? "Проверяю вторым снимком." :
      v.phase === "done" ? "Фреза перпендикулярна поверхности, остаток " + fx(v.deg, 2) + "°" +
        (v.before ? " (было " + fx(v.before, 2) + "°)" : "") + ". " + seen :
      v.phase === "error" ? v.error :
      "Наведите камеру на середину детали с 220–280 мм. Сначала снимок без движения, поворот — после подтверждения.";
    if (m.ucs_source === "camera" && m.ucs) text += "\nUCS по камере готова. Сохраните её на шаге 5 и сделайте скан.";
    $("level-info").textContent = text;
    $("level-info").classList.toggle("bad", v.phase === "error");
  }

  function renderWizard(s, m, free) {
    if (tab !== "ucs") return;
    renderLevel(s, m, free);
    if (renderSetup(m, free && !m.checking && !s.jogging)) return;
    var pts = m.points || [], have = pts.filter(Boolean).length;
    // точка запомнена -> дальше сам
    if (wzTake && pts[wzTake - 1] && m.touch_seq !== wzTakeKey) {
      wzTake = 0;
      setTimeout(function () { wzMove(1); }, 0);
    }
    // на «Итог»: UCS не из этих точек -- посчитать (один раз на набор точек)
    var have3 = !!(pts[0] && pts[1] && pts[2]);
    var stale = !cameraUcs(m) && (!ucsFromPoints(m) || (pts[3] ? !m.twist : !!m.twist));   // точку 4 сняли или забыли -- пересчитать
    if (free && wz === 5 && have3 && stale && wzComputed !== ptsKey(m)) {
      wzComputed = ptsKey(m);
      send("tool_axis_from_points");               // ось фрезы -- по касаниям, затем UCS
    }
    $("wz-steps").querySelectorAll("button").forEach(function (b) {
      var k = +b.getAttribute("data-wz");
      var done = k === 0 ? true : k <= 4 ? !!pts[k - 1] : ucsFromPoints(m) || cameraUcs(m);
      b.className = (k === wz ? "cur" : "") + (done ? " done" : "");
    });
    setHtml($("wz-pic"), wzPic(wz, m));
    $("wz-title").textContent = WZ_TEXT[wz][0];
    setHtml($("wz-text"), WZ_TEXT[wz][1]);
    $("wz-pt").classList.toggle("on", wz >= 1 && wz <= 4);
    $("wz-p4").classList.toggle("on", wz === 5);
    $("wz-p4clear-row").style.display = wz === 4 && pts[3] ? "" : "none";
    $("wz-back").disabled = wz <= 1;
    $("wz-align").classList.toggle("on", wz >= 1 && wz <= 4);
    $("wz-pf-row").style.display = wz >= 1 && wz <= 4 ? "" : "none";
    var select = $("wz-turn"), pa = m.part_axes, down = (m.live || {}).down_deg;
    var kind = down == null || down >= 135 ? null : (down > 45 ? "wall" : "table");
    if (manualRev !== m.axes_rev || select.dataset.kind !== kind) {
      manualRev = m.axes_rev;
      manualEditing = false;
      if (kind) setupDirections(kind, select);
      select.value = pa && pa.kind === kind && pa.turn != null ? String(pa.turn) : "";
    }
    $("wz-direction").hidden = !!m.ucs || !kind;
    select.disabled = !free || !!s.jogging || !!m.checking;
    $("wz-part-frame").disabled = select.disabled || !m.ucs_retract || !m.axes_rev || !kind || (!m.ucs && !select.value);
    $("wz-part-frame").textContent = m.ucs ? "Проверить ось фрезы для подвоза" : "Фреза перпендикулярно детали";
    $("wz-pf-info").textContent = !m.axes_rev ? "Обновите сервер и страницу." :
      down >= 135 ? "Для стола фреза должна смотреть вниз. Проверьте ось инструмента и ориентацию." :
      manualEditing ? "Подтвердите оси кнопкой выше. Рука останется на месте." :
      m.ucs ? "Оси по касаниям. "+axesText(m)+". Для другой установки заново запишите точку 1." :
      pa ? axesText(m)+(frame === 1 ? ". Z+ от детали." : ". Включите «оси детали».") :
      "Выберите направление и подтвердите перпендикулярное положение фрезы. До этого джойстик работает в выбранной системе.";
    $("wz-home").hidden = !m.ucs;
    if (m.ucs) setHtml($("wz-home"), (m.zero.every(function(n){ return n===0; }) ?
      "<b>Начало программы · точка 1 · XYZ = 0</b>" :
      '<span class="wz-warn">Ноль сдвинут на '+xyz(m.zero,3)+' мм. Сверьте его на вкладке «Фрезеровка».</span>')+
      "<br>"+esc(axesText(m))+"<br>"+(frame===1 ? "Джойстик в осях детали." : "Джойстик в осях базы."));
    var tg = m.ucs_targets || {}, tp = (tg.pts || {})[wz];
    $("wz-goto-row").style.display = wz >= 2 && wz <= 4 && (tg.ok || m.program) ? "" : "none";
    $("wz-goto").textContent = "Подвезти к точке " + wz;
    $("wz-goto").disabled = !free || manualPending(m) || !tp || !preview || preview.digest !== tg.digest || preview.name !== m.program || !m.ucs_retract || !tg.ok || !pts[0] || !m.part_axes || !m.tool_axis_verified || !!(m.run);
    setHtml($("wz-goto-info"), !tp && tg.ok ? "" : !tg.ok ? esc(tg.reason || "") :
      !pts[0] ? "сначала точка 1 (ноль программы)" : !m.part_axes ? (m.ucs ? "нажмите «Проверить ось фрезы для подвоза»" : "подтвердите направление осей") :
      !m.tool_axis_verified ? "ось фрезы не взята по касаниям: первый раз снимите точки вручную и «Посчитать UCS»" :
      "угол программы X " + tp[0] + ", Y " + tp[1] + " мм (программа " + tg.size[0] + " × " + tg.size[1] + " мм с запасом)");
    $("wz-take").style.display = wz >= 1 && wz <= 4 ? "" : "none";
    $("wz-take").textContent = "Запомнить точку " + wz;
    $("wz-take").disabled = !free || manualPending(m);
    $("wz-next").disabled = manualPending(m);
    $("wz-next").textContent = wz === 5 ? "Готово — к фрезеровке" : wz === 4 && !pts[3] ? "Пропустить →" : "Далее →";
    $("wz-next").className = "rs-b" + (wz === 5 && m.ucs ? " success" : "");

    if (wz >= 1 && wz <= 4) {
      var p = pts[wz - 1], lv = m.live || {};
      var h = s.status !== "ready" ? '<span class="wz-warn">Подключитесь к роботу.</span>' :
        p ? '<span class="wz-ok">✓ Точка ' + wz + " запомнена: " + xyz(p, 1) + " мм (база).</span> Можно снять заново." :
        "Точка " + wz + " ещё не снята.";
      if (lv.base) h += '<div class="rs-muted">Кончик сейчас: ' + xyz(lv.base, 1) + " мм (база)" +
        (wz > 1 && pts[0] ? ", от точки 1 — " + fx(vlen(vsub(lv.base, pts[0])) / 10, 1) + " см" : "") + "</div>";
      setHtml($("wz-pt-info"), h);
    } else if (wz === 5) {
      var r = "";
      if (cameraUcs(m)) r = '<div><span class="rs-tag ok">UCS по камере' + (m.ucs_name ? ": " + esc(m.ucs_name) : "") +
        "</span> " + outward(m) + "</div><div>Ноль и высота — точка 1, X — к точке 2, наклон — со снимка. Фреза к плоскости " +
        fx(m.tool_to_part_deg, 2) + "°.</div><div>Сверьте направления X и Y с деталью. Сохраните UCS. " +
        "Перед резом нужны «Скан камерой» и проверка высоты.</div>";
      else if (!have3) r = '<span class="wz-warn">Не хватает точек: ' + [1, 2, 3].filter(function (k) { return !pts[k - 1]; }).join(", ") + ".</span>";
      else {
        var dv = vsub(pts[1], pts[0]), dd = vlen(dv), up = (m.ucs_points || [])[1];
        var u3 = (m.ucs_points || [])[2], tp = m.tool_to_part_deg;
        var d3 = vlen(vsub(pts[2], pts[0])), skew = u3 && ucsFromPoints(m) ? deg(Math.atan2(Math.abs(u3[0]), u3[1])) : null;
        r = '<table class="wz-res"><tr><td>0 → 2 (ось X)</td><td><b>' + fx(dd / 10, 1) + ' см</b></td><td class="' +
          (dd >= 100 ? "wz-ok" : dd >= 40 ? "wz-warn" : "wz-bad") + '">' + (dd >= 100 ? "хорошо" : "близко — ось неточная, лучше 10–30 см") + "</td></tr>" +
          "<tr><td>0 → 3 (ось Y)</td><td><b>" + fx(d3 / 10, 1) + ' см</b></td><td class="' +
          (d3 >= 100 ? "wz-ok" : d3 >= 40 ? "wz-warn" : "wz-bad") + '">' + (d3 >= 100 ? "хорошо" : "близко — лучше 10–30 см") + "</td></tr>" +
          (skew != null ? "<tr><td>Край 0→3 от оси Y</td><td><b>" + fx(skew, 1) + '°</b></td><td class="' +
            (skew <= 3 ? "wz-ok" : "wz-warn") + '">' + (skew <= 3 ? "края под прямым углом" :
            "X — точно по 0→2, Y — перпендикулярно ему") + "</td></tr>" : "") +
          (tp != null && ucsFromPoints(m) ? "<tr><td>Фреза к плоскости детали</td><td><b>" + fx(tp, 2) + '°</b></td><td class="' +
            (tp <= 2 ? "wz-ok" : "wz-warn") + '">' + (tp <= 2 ? "почти перпендикулярно" :
            "сильный наклон — проверьте касания или выровняйте деталь") + "</td></tr>" : "") +
          (m.twist ? "<tr><td>Дальний угол от плоскости</td><td><b>" + fx(m.twist.z4, 2) + ' мм</b></td><td class="' +
            (Math.abs(m.twist.z4) <= 1 ? "wz-ok" : "wz-warn") + '">поправка Z включена — программа идёт через все четыре угла' +
            (Math.abs(m.twist.z4) > 1 ? " (перекос большой — проверьте касание)" : "") + "</td></tr>" :
            "<tr><td>Дальний угол</td><td><b>—</b></td><td class=\"rs-muted\">" + (pts[3] ? "точка 4 не учтена — см. сообщения" :
            "не снят — без поправки Z") + "</td></tr>") + "</table>";
        r += ucsFromPoints(m) ? '<div><span class="rs-tag ok">UCS' + (m.ucs_name ? ": " + esc(m.ucs_name) : " посчитан") +
          "</span> " + outward(m) + "</div><div>Сверьте направление с реальной стороной детали. При несовпадении запускать нельзя.</div>" +
          '<div class="rs-muted">Сохраните под именем, чтобы потом загрузить без снятия точек.</div>' :
          '<span class="wz-warn">UCS ещё не посчитан — «Посчитать UCS».</span>';
      }
      setHtml($("wz-res"), r);
      $("wz-recalc").disabled = !have3 || cameraUcs(m);
    }
  }
  var sfNames = { fast: "Быстрый", precise: "Точный", auto: "Автоматический", scan: "Скан камерой" };
  var sfPixel = null, sfImageRev = null, sfMarks = [];
  function sfSend(cmd, args) {
    args = args || {};
    args.rev = state.machine.surface.rev;
    send("surface_" + cmd, args);
  }
  var walkMine = false;
  $("walk-control").addEventListener("keydown", function (event) {
    if (event.repeat && (event.key === "Enter" || event.key === " ")) event.preventDefault();
  });
  $("walk-calc").onclick = function () {
    if (state.machine.surface.mode === "scan") sfSend("plan", {clearance:20});
    else if ($("walk-height").reportValidity()) sfSend("plan", {clearance:+$("walk-height").value});
  };
  $("walk-discard").onclick = function () { sfSend("discard"); };
  $("walk-start").onclick = function () {
    var p = state.machine.surface;
    if (this.disabled || !p.guide || p.guide.setup || p.guide.active || !walkVisible()) return;
    if (p.guide.extension) {
      if (!prep.canStartExtension(p, state.machine.zero)) return;
      var rev = p.rev;
      var goal = p.guide.extension === "touch" ?
        "Подвезти фрезу к углам UCS "+p.guide.corner_ids.join(" → ")+"? Касания подтверждаете вы. После подтверждения начнётся отход." :
        p.guide.extension === "survey" ? "Запустить скан за текущим контуром UCS только для примерки?" :
        "Доснять область за контуром UCS и вернуться? Положение заготовки и руки после скана не менялось?";
      if (!window.confirm(goal+"\nСверьте привязку камеры и прежние касания на заготовке. Если они на подложке или перепад неизвестен, отмените обход."+
        "\nРобот начнёт движение. Проверьте маршрут и возврат. "+
        "Шпиндель выключен, зона свободна в том числе за границами UCS, нет людей или препятствий на пути руки, фрезы, камеры и проводов.")) return;
      walkMine = true;
      send("surface_extend_start", {rev:rev, owner:owner});
      return;
    }
    if (p.guide.reuse) {
      if (opening || !prep.canStartReuse(p, state.machine.zero)) return;
      var reuseRev = p.rev;
      if (!window.confirm("Запустить досъёмку после расширения UCS? Кадров в плане — "+p.scan.quality.extra.length+
          ".\nРобот начнёт движение и вернётся в позу после последнего отхода. "+
          "Проверьте маршрут, высоту переходов, наклон камеры и возврат. "+
          "Шпиндель выключен, заготовка закреплена на прежнем месте, путь руки, фрезы и проводов свободен.")) return;
      walkMine = true;
      send("surface_start", {rev:reuseRev, owner:owner});
      return;
    }
    if (window.confirm(p.guide.rescan ?
        "Запустить только досъёмку? Сверьте наклон, переезды и возврат. Рука и деталь должны остаться в положении после первого скана. Шпиндель выключен, рабочая зона свободна." :
        p.mode === "scan" && !p.guide.control ?
        "Запустить скан? Рука проедет по кадрам на текущей высоте и с текущим наклоном, в конце вернётся в старт " +
        "и повернёт фрезу к ориентации UCS. Шпиндель выключен, вокруг руки, камеры, фрезы и проводов свободно." :
        "Запустить автоматические перемещения? Проверьте весь маршрут, в том числе вылет камеры и фрезы. " +
        "Шпиндель выключен, в рабочей зоне нет людей и препятствий. Подтверждение касания запускает следующий переход.")) {
      walkMine = true;
      sfSend("start", {owner:owner});
    }
  };
  // «держать» в ожидании касания: повтор surface_hold каждые 100 мс, отпустили -- surface_release
  var holdSpeed = 2, holdTimer = null, holdBtn = null;
  $("walk-speed").addEventListener("click", function (e) {
    var b = e.target.closest("[data-hs]");
    if (!b) return;
    holdSpeed = +b.dataset.hs;
    segOn("walk-speed", "data-hs", holdSpeed);
  });
  function startHold(btn) {
    stopHold();
    if (!walkMine || !walkVisible() || pending.surface_step || pending.surface_next) return;
    var dir = +btn.dataset.hold > 0 ? "z+" : "z-", holdRev = state.machine.surface.rev;
    holdBtn = btn; btn.classList.add("held");
    var tick = function () {
      var p = state.machine.surface, g = p.guide;
      if (!walkVisible() || !g || !g.active || (!g.holding && (g.phase !== "wait" || p.rev !== holdRev))) {
        stopHold(); return;
      }
      api("POST", "/cmd/surface_hold", {rev:holdRev, owner:owner, dir:dir, speed:holdSpeed})
        .then(function (r) { if (!r || !r.ok) { cmdError(r && r.error || "Подвод не принят"); stopHold(); } })
        ["catch"](function () { stopHold(); });
    };
    cmdError("");
    holdTimer = setInterval(tick, JOG_REPEAT_MS);
    tick();
  }
  function stopHold() {
    if (!holdTimer) return;
    clearInterval(holdTimer); holdTimer = null;
    if (holdBtn) holdBtn.classList.remove("held");
    holdBtn = null;
    api("POST", "/cmd/surface_release", {rev:state.machine.surface.rev, owner:owner})["catch"](function () {});
  }
  document.addEventListener("pointerdown", function (e) {
    var b = e.target.closest("[data-hold]");
    if (!b || b.disabled) return;
    e.preventDefault();
    try { b.setPointerCapture(e.pointerId); } catch (x) { /* старый браузер */ }
    startHold(b);
  });
  ["pointerup", "pointercancel", "lostpointercapture"].forEach(function (t) { document.addEventListener(t, stopHold); });
  window.addEventListener("blur", stopHold);
  document.addEventListener("visibilitychange", function () { if (document.hidden) stopHold(); });
  function canContact() {
    var g = state.machine.surface.guide;
    return walkMine && walkVisible() && g && g.active && g.phase === "wait" &&
      !holdTimer && !pending.surface_step && !pending.surface_next;
  }
  $("walk-next").onclick = function () {
    if (!this.disabled && canContact()) sfSend("next", {owner:owner});
  };
  document.querySelectorAll("[data-fine]").forEach(function (b) {
    b.onclick = function () {
      if (!b.disabled && canContact()) sfSend("step", {owner:owner, step:+b.dataset.fine});
    };
  });

  function walkUi(p, raw, free, targetOk) {
    var g = p.guide, active = !!(g && g.active);
    var scan = p.mode === "scan";
    var contacts = scan && p.scan && p.scan.can_control;
    var canPlan = !contacts && !p.image && !p.scanning && !p.error && !p.applicable && !p.ready &&
      (p.mode === "precise" || scan || p.views > 0);
    var fit = scan && p.scan && p.scan.quality && p.scan.quality.placement;
    var newCorners = fit && fit.extension && fit.extension.status === "touch";
    $("walk-plan").hidden = !!g || (!canPlan && !contacts && !newCorners);
    $("walk-calc").hidden = !canPlan;
    $("walk-height").hidden = $("walk-height-label").hidden = scan && !contacts && !newCorners;
    $("walk-height").disabled = !free;
    $("walk-calc").disabled = !free;
    $("walk-list").hidden = !g;
    $("walk-preview").hidden = !g || active;
    if (!g) return;
    var frames = g.stops.filter(function (q) { return q[0] === "frame"; }).length;
    var list = '<div><b>№</b><b>В UCS</b><b>X</b><b>Y</b><b>Z</b></div>';
    list += [["start", g.start]].concat(g.stops).map(function (q,i) {
      return '<div class="' + (active && i === g.index+1 ? "now" : "") + '"><span>'+(i || "·")+'</span><span>'+
        (g.extension === "touch" && i ? "Угол " + esc((g.corner_ids || [])[i-1]) :
          ({start:"Старт",frame:"Кадр",contact:"Касание",orient:"Возврат",tilt:"Наклон",frame0:"Кадр 0",
            back:"Назад",home:"Исходная",lift:"Отход Z+",across:"Переход",lower:"Спуск Z−",dock:"Возврат"})[q[0]])+'</span>'+
        q[1].map(function(v){ return "<span>"+fx(v,1)+"</span>"; }).join("")+"</div>";
    }).join("");
    var table = $("walk-list");
    setHtml(table, list);
    if (active && table._at !== g.index) {
      table._at = g.index;
      var row = table.querySelector(".now");
      if (row) table.scrollTop = row.offsetTop - table.firstElementChild.offsetTop - 48;
    }
    if (g.extension === "survey")
      $("walk-summary").textContent = "Скан за границами UCS только для примерки. " +
        (!p.views ? "После кадра 0 рука автоматически продолжит обход. " : "") +
        "Проверьте наклон, область обхода и возврат. Карта не будет применена.";
    else if (g.extension === "rescan")
      $("walk-summary").textContent = "Досъёмка за границами UCS · кадров " + frames + ". Проверьте все переезды, наклон камеры и возврат. Касания запускаются отдельно.";
    else if (g.extension === "touch")
      $("walk-summary").textContent = "Новые углы UCS · " + (g.corner_ids || []).join(" → ") + ". Переход на Z +" +
        g.clearance + " мм. Подтверждайте только фактическое касание. После отхода проверьте границы и примите их отдельно.";
    else if (g.reuse)
      $("walk-summary").textContent = "После пересчёта нужны дополнительные кадры — " + frames +
        ". Переход к старту скана на Z от +" + g.clearance + " мм. Сверьте наклон камеры и возврат в позу после последнего отхода. "+
        "После досъёмки проверьте карту Z и примените её вручную.";
    else if (g.verify)
      $("walk-summary").textContent = "Независимая проверка Z, точек " + g.stops.length +
        ". Переход на Z +" + g.clearance + " мм. Подтверждайте только фактическое касание. Замеры не меняют форму карты. При превышении допуска карта будет отклонена.";
    else if (g.rescan)
      $("walk-summary").textContent = "Досъёмка, дополнительных кадров " + frames + ". Кадры первого обхода сохраняются. " +
        "Проверьте все переходы, наклон камеры и возврат. Не изменяйте положение детали и руки.";
    else if (g.control)
      $("walk-summary").textContent = "Контрольных касаний "+g.stops.length+(g.adaptive === 1 ? " · центр, наклон карты по самому скану." : g.adaptive ? " · по опоре карты." : " · углы рисунка и центр.")+" Переход на Z +"+g.clearance+
        " мм, ожидание на +"+g.wait_z+" мм над плоскостью UCS. Подводите кнопкой «К детали», касание подтверждаете вы. " +
        "После последнего касания программа проверит итоговую сетку Z.";
    else if (p.mode === "scan" && g.stops.some(function (q) { return q[0] === "frame0"; }) && !frames)
      $("walk-summary").textContent = (g.auto_tilt ? "Рука сама наклонит камеру на 8–12° вокруг точки, куда она смотрит, " :
        "Камера уже наклонена — ") + "снимет кадр 0, по нему рассчитает кадры над траекторией фрезы, объедет их на той же высоте и " +
        (g.auto_tilt ? "вернётся и восстановит ориентацию фрезы UCS." : "в конце повернёт фрезу к ориентации UCS.") + " Если в кадре 0 мало глубины — сразу вернётся, кадры не снимает.";
    else if (p.mode === "scan") $("walk-summary").textContent = "Кадров "+frames+(g.unreachable ? " (недостижимо "+g.unreachable+" — там будут дыры)" : "")+
      ". Позиции фланца в осях UCS. Рука едет на той же высоте и с тем же наклоном, в конце " +
      (g.auto_tilt ? "вернётся и восстановит ориентацию фрезы UCS." : "вернётся в старт и повернёт фрезу к ориентации UCS.");
    else $("walk-summary").textContent = "Кадров до "+frames+" · касаний "+(g.stops.length-frames)+
      ". Переход на Z от +"+g.clearance+" мм. Ожидание на +"+g.wait_z+" мм от плоскости UCS. Сверьте маршрут и свободное пространство.";
    $("walk-start").textContent = g.extension === "survey" ? "Запустить скан для примерки →" :
      g.extension === "rescan" || g.reuse ? "Запустить досъёмку →" :
      g.extension === "touch" ? "Подвезти к новым углам →" : "Запустить обход →";
    $("walk-start").disabled = !free || active || (g.reuse ? opening || !prep.canStartReuse(p, state.machine.zero) :
      g.extension ? opening || !prep.canStartExtension(p, state.machine.zero) :
      ((!scan || g.control) && +$("walk-height").value !== g.clearance));
    $("walk-discard").disabled = !free || active;
    if (!active) return;
    walkControls(g, raw, targetOk);
  }

  function walkControls(g, raw, targetOk) {
    var wait = g.phase === "wait";
    var corner = g.extension === "touch" && g.corner_ids && g.corner_ids[g.index];
    $("walk-stage").textContent = walkMine ? (corner ? "Угол UCS "+corner+" · " : "") + g.label : "Обход запущен на другой странице";
    $("walk-z").textContent = "Z от UCS   "+fx(raw && raw[2],2)+" мм";
    $("walk-hand").hidden = !walkMine || (!wait && !g.stepping && !g.holding);
    document.querySelectorAll("[data-hold]").forEach(function(b) {
      var z = raw ? raw[2] : NaN, d = +b.dataset.hold;
      // удерживаемую кнопку не отключаю, пока едет: иначе отпускание не дойдёт
      b.disabled = b !== holdBtn && (!wait || !isFinite(z) || (d < 0 ? z <= -5.99 : z >= g.clearance-.01));
    });
    var issue = g.setup && g.setup.contact_issue;
    var atLimit = wait && raw && raw[2] <= -5.99;
    if (atLimit && holdBtn && +holdBtn.dataset.hold < 0) stopHold();
    $("walk-check").textContent = atLimit ?
      "Предел Z−6 мм от расчётной плоскости. Без контакта не подтверждайте. Остановите обход и проверьте плоскость и ось фрезы." : issue || "";
    document.querySelectorAll("[data-fine]").forEach(function (b) {
      var next = raw ? +(raw[2]+Number(b.dataset.fine)).toFixed(10) : NaN;
      b.disabled = !wait || !walkMine || !!holdTimer || !isFinite(next) || next < -6 || next > g.clearance+.01;
    });
    $("walk-next").disabled = !wait || !walkMine || !targetOk || !!holdTimer || !!issue || (raw && Math.abs(raw[2]) > 6);
    $("walk-next").textContent = g.index === g.stops.length-1 ? "Касание → отойти" : "Касание → дальше";
  }

  function sfChoose(mode, size) {
    var p = state.machine.surface;
    if (p.z && (p.views || p.image || p.count || p.ready) &&
        !window.confirm("Удалить текущие измерения Z и результат проверки пути?")) return;
    sfSend("mode", {mode: mode, size: size || 3});
  }
  document.querySelectorAll("[data-sf]").forEach(function (b) {
    b.onclick = function () { sfChoose(b.dataset.sf); };
  });
  document.querySelectorAll("[data-size]").forEach(function (b) {
    b.onclick = function () { sfChoose("precise", +b.dataset.size); };
  });
  $("sf-reset").onclick = function () { var p = state.machine.surface; sfChoose(p.mode, p.size); };
  $("sf-extra").onclick = function () {
    if (!$("walk-height").reportValidity()) return;
    var scan = state.machine.surface.scan;
    if (scan.verification && !window.confirm("Два новых касания изменят подгонку карты. После пересчёта нужна новая независимая проверка. Продолжить?")) return;
    sfSend("adaptive", {clearance:+$("walk-height").value, count:2});
  };
  $("sf-control").onclick = function () {
    if (!$("walk-height").reportValidity()) return;
    var p = state.machine.surface;
    if (p.ready && !window.confirm("Применённая карта будет снята до пересчёта. Продолжить?")) return;
    var count = +$("sf-strategy").value, height = +$("walk-height").value;
    if (count) sfSend("adaptive", {clearance:height, count:count});
    else sfSend("control", {clearance:height});
  };
  $("sf-rescan").onclick = function () {
    var scan = state.machine.surface.scan, reuse = scan && scan.reuse;
    sfSend("rescan", {clearance:reuse && reuse.frames ? reuse.clearance : 20});
  };
  $("sf-verify").onclick = function () {
    if ($("walk-height").reportValidity())
      sfSend("verify", {clearance:+$("walk-height").value, count:+$("sf-verify-count").value});
  };
  $("sf-report").onclick = function () {
    var m = state.machine, p = m.surface;
    if (!p.scan || !p.scan.quality || !lastRendered || p.scanning || (p.guide && p.guide.active)) return;
    var report = {schema:"rawshan.mill.quality.v1", exported_at:new Date().toISOString(),
      build:m.build, grid:{x:p.x, y:p.y, z:p.z},
      program:m.program, digest:p.digest, ucs:m.ucs, zero:m.zero, points:m.ucs_points,
      applied:p.ready, applicable:p.applicable, error:p.error, scan:p.scan};
    var a = document.createElement("a");
    a.download = "mill-z-" + p.rev + ".json";
    a.href = URL.createObjectURL(new Blob([JSON.stringify(report,null,2)], {type:"application/json"}));
    a.click();
    setTimeout(function () { URL.revokeObjectURL(a.href); }, 10000);
  };
  $("sf-apply").onclick = function () {
    var z = state.machine.zero[2], scan = state.machine.surface.scan;
    if (scan && !scan.verification && !window.confirm(scan.control >= 5 ?
        "Независимая проверка высоты ещё не выполнена. Для неё нужна неприменённая карта. Применить без этой проверки?" :
        "Пять контрольных касаний ещё не выполнены. Для гравировки сначала уточните поверхность. Применить предварительную карту?")) return;
    if (z && !window.confirm("Заменить смещение Z " + fx(z, 3) + " мм нулём по карте? X и Y сохранятся.")) return;
    sfSend("apply", {reset_z: z ? 1 : 0});
  };
  ["touch", "undo"].forEach(function (cmd) {
    $("sf-" + cmd).onclick = function () { sfSend(cmd); };
  });
  $("sf-scan").onclick = function () {
    var p = state.machine.surface;
    sfSend("scan", p.image && p.mark_mode ? {marks:true} : {});
  };
  $("sf-three").onclick = function () { sfSend("scan", {marks:true}); };
  function sfClearPixel() {
    sfPixel = null; $("sf-photo").querySelector("i").hidden = true; render(state);
  }
  $("sf-back").onclick = function () { sfMarks.pop(); sfClearPixel(); };
  $("sf-anchor").onclick = function () {
    if (!sfPixel || sfImageRev !== state.machine.surface.rev) return;
    if (state.machine.surface.mark_mode) {
      if (sfMarks.length < 2) { sfMarks.push(sfPixel); sfClearPixel(); }
      else sfSend("anchor", {pixels:sfMarks.concat([sfPixel])});
    } else sfSend("anchor", {n: +$("sf-corner").value, u: sfPixel[0], v: sfPixel[1]});
  };
  function sfMark(u, v) {
    var img = $("sf-frame"), w = img.naturalWidth, h = img.naturalHeight;
    if (u < 0 || v < 0 || u >= w || v >= h) return;
    sfPixel = [u, v];
    var dot = $("sf-photo").querySelector("i");
    dot.hidden = false; dot.style.left = (u+.5)*100/w+"%"; dot.style.top = (v+.5)*100/h+"%";
    var ctx = $("sf-loupe").getContext("2d");
    ctx.fillStyle = "#202732"; ctx.fillRect(0, 0, 255, 155);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(img, u-25, v-15, 51, 31, 0, 0, 255, 155);
    ctx.strokeStyle = "#6ffacc"; ctx.lineWidth = 2;
    ctx.strokeRect(124, 74, 7, 7);
    render(state);
  }
  $("sf-loupe").onclick = function (e) {
    if (!sfPixel || sfImageRev !== state.machine.surface.rev) return;
    sfMark(sfPixel[0]+Math.floor(51*e.offsetX/this.clientWidth)-25,
           sfPixel[1]+Math.floor(31*e.offsetY/this.clientHeight)-15);
  };
  var sfLoad = "";
  function loadSurfacePhoto(rev) {
    sfLoad = "loading";
    $("sf-frame").src = API + "/surface/" + rev + ".jpg";
  }
  $("sf-frame").onerror = function () { sfLoad = "error"; render(state); };
  $("sf-frame").onload = function () { sfLoad = "ready"; render(state); };
  $("sf-reload").onclick = function () {
    if (sfImageRev === state.machine.surface.rev) loadSurfacePhoto(sfImageRev);
    render(state);
  };
  $("sf-frame").onclick = function (e) {
    if (state.machine.surface.preview_only || sfLoad !== "ready" || !this.complete || !this.naturalWidth || sfImageRev !== state.machine.surface.rev) return;
    var box = this.getBoundingClientRect(), x = (e.clientX-box.left)/box.width, y = (e.clientY-box.top)/box.height;
    sfMark(Math.floor(x*this.naturalWidth), Math.floor(y*this.naturalHeight));
  };

  function sfMap(p, live, zero) {
    var canvas = $("sf-canvas"), ctx = canvas.getContext("2d"), nx = p.x.length, ny = p.y.length;
    var support = p.scan && p.scan.support;
    var edge = p.scan && p.scan.quality && p.scan.quality.material_edge;
    function edgeCode(j, i) { return edge && edge.mask && edge.mask[j] ? +edge.mask[j][i] : 0; }
    $("sf-edge-key").hidden = !edge;
    $("sf-evidence").hidden = !support;
    var evidence = support && $("sf-confidence").checked;
    document.querySelector("#sf-map .sf-scale").hidden = !!evidence;
    var w = 640/nx, h = 376/ny, values = [];
    p.z.forEach(function (row) { row.forEach(function (z) { if (z != null) values.push(z); }); });
    var limit = Math.max(.1, Math.abs(Math.min.apply(null, values.concat(0))), Math.max.apply(null, values.concat(0)));
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.font = "20px sans-serif";
    ctx.fillStyle = "#bbc9d8";
    ctx.fillText("+Y   " + fx(p.y[ny-1]), 110, 17); ctx.fillText(fx(p.y[0]), 34, 390);
    ctx.fillText(fx(p.x[0]), 96, 425); ctx.fillText(fx(p.x[nx-1]) + "   +X", 650, 425);
    p.z.forEach(function (row, j) {
      row.forEach(function (z, i) {
        var x = 68 + i*w, y = 31 + (ny-1-j)*h, a = Math.abs(z)/limit;
        ctx.fillStyle = z == null ? "#424b58" : "hsl(" + (z < 0 ? 209 : 28) + "," + (a*83) + "%," + (34+16*a) + "%)";
        if (evidence) ctx.fillStyle = ["#424b58","#c95358","#daac40","#228977"][support[j][i]];
        var code = edgeCode(j, i);
        if (code) ctx.fillStyle = ["","#7862a6","#f2ca59","#fa3e52","#f28ec4"][code];
        ctx.fillRect(x+1, y+1, w-1, h-1);
        if (!code && !evidence && w >= 70 && h >= 38) {
          ctx.fillStyle = z == null ? "#8f9dae" : "white";
          ctx.fillText(z == null ? "·" : fx(z, 2), x+w/2, y+h/2);
        }
      });
    });
    prep.outline(ctx, p, zero, w, h);
    function projected(q) {
      if (!q) return;
      var x = (q[0]-p.x[0])/(p.x[1]-p.x[0]), y = (q[1]-p.y[0])/(p.y[1]-p.y[0]);
      if (x < -.1 || y < -.1 || x > nx-.9 || y > ny-.9) return;
      return [68+(x+.5)*w, 31+(ny-.5-y)*h];
    }
    function point(q, r, color) {
      var xy = projected(q);
      if (!xy) return;
      ctx.beginPath(); ctx.arc(xy[0], xy[1], r, 0, 2*Math.PI);
      ctx.strokeStyle = "#202732"; ctx.lineWidth = 7; ctx.stroke();
      ctx.strokeStyle = color; ctx.lineWidth = 4; ctx.stroke();
    }
    if (p.scan && p.scan.quality) {
      p.scan.quality.zones.forEach(function(q) { point([q.x, q.y], 12, "#ffaf48"); });
      if (p.scan.verification) p.scan.verification.points.forEach(function(q) {
        point([q.x, q.y], 9, Math.abs(q.delta) > p.scan.verification.tolerance ? "#ff4066" : "#6ce8ed");
      });
    }
    $("sf-reuse-key").hidden = true;
    if (p.guide && p.guide.reuse && !p.guide.active && prep.canStartReuse(p,zero)) {
      p.scan.quality.extra.forEach(function (shot,i) {
        var xy = projected([shot.x, shot.y]);
        if (!xy) return; // A frame center can be outside the drawing.
        $("sf-reuse-key").hidden = false;
        ctx.fillStyle = "#91d5ff";
        ctx.fillRect(xy[0]-16,xy[1]-13,32,26);
        ctx.fillStyle = "#102031"; ctx.font = "bold 17px sans-serif";
        ctx.fillText("К"+(i+1),xy[0],xy[1]);
      });
    }
    var control = p.guide && p.guide.control ? p.guide : null;
    if (control) control.stops.forEach(function (stop, i) {
      point(stop[1], i === control.index ? 17 : 9, i < control.index ? "#6ffacc" : "#ffd880");
    });
    point(p.target, 17, "#6ffacc"); point(live.raw, 6, "#fff");
    $("sf-low").textContent = "−" + fx(limit, 2);
    $("sf-high").textContent = "+" + fx(limit, 2) + " мм";
    canvas.onmousemove = function (e) {
      var i = Math.floor((e.offsetX*720/canvas.clientWidth-68)/w);
      var j = ny-1-Math.floor((e.offsetY*440/canvas.clientHeight-31)/h);
      if (p.z[j] && i >= 0 && i < nx) $("sf-readout").textContent =
        "X " + fx(p.x[i]) + "   Y " + fx(p.y[j]) + " мм · " +
        (["", "Ниже материала", "У кромки", "Опора реза ниже материала", "Опора реза у кромки"][edgeCode(j, i)] ||
         (p.z[j][i] == null ? "Нет данных" : "Z " + fx(p.z[j][i], 2) + " мм"));
    };
    canvas.onmouseleave = function () { $("sf-readout").textContent = "Бирюзовый круг — цель · белый — кончик · серый — нет данных"; };
  }

  function renderSurface(s, m, free) {
    var p = m.surface, lv = m.live || {};
    $("sf-link").hidden = wz !== 5;
    if (!p) return;
    tag($("sf-status"), p.ready ? "ok" : "warn", sfNames[p.mode] + (p.ready ? "" : " · настройка"));
    if (tab !== "surface") return;
    if (p.guide && p.guide.setup) p = Object.assign({}, p, {guide:null});
    var g = p.guide, active = !!(g && g.active);
    var auto = p.mode === "auto", scan = p.mode === "scan", ok = !!(m.ucs && m.program), work = ok && !!p.z;
    $("sf-file").textContent = m.program || "G-code не выбран";
    document.querySelectorAll("[data-sf]").forEach(function (b) {
      var active = b.dataset.sf === p.mode;
      b.classList.toggle("on", active);
      b.disabled = !free || (b.dataset.sf !== "fast" && !ok) || (active && (work || p.mode === "fast"));
    });
    $("sf-work").hidden = !work;
    $("sf-frame-choice").hidden = !!g || !work || frame === 1;
    $("sf-frame-choice").disabled = !free;
    $("sf-links").hidden = work;
    $("sf-guide").textContent = s.status !== "ready" ? "Подключите робота, задайте UCS и откройте G-code." :
      !ok ? "Для карты нужны UCS и G-code. Сначала задайте ноль программы." :
      p.mode === "fast" ? (m.twist ? "Поправка по четвёртой точке " + fx(m.twist.z4, 2) + " мм. " :
        m.ucs_source === "camera" ? "Наклон UCS снят камерой: без карты резать нельзя. " : "Плоскость по трём точкам. ") +
        "Для неровной заготовки выберите сетку или Ferret." :
      !work ? "Карта сброшена. Нажмите на режим, чтобы начать измерения." :
      active ? "Автоматический обход. Не закрывайте страницу. После подтверждения рука отойдёт по +Z детали." :
      "Выключите шпиндель. Сохраняйте угол фрезы. Выберите автоматический обход или измеряйте вручную.";
    if (!work && p.notice) $("sf-guide").textContent += " " + p.notice;
    if (!work) return;
    var total = p.x.length*p.y.length, found = total-p.missing, t = p.target, raw = lv.raw;
    var photo = !!p.image, targetOk = false, hint = "", title = "";
    var quality = scan && p.scan && p.scan.quality;
    var edge = quality && quality.material_edge;
    $("sf-meta").textContent = p.x.length+" × "+p.y.length+"  ·  "+found+" из "+total+" узлов" +
      (auto || scan ? "  ·  кадров " + p.views : "  ·  из UCS " + (found-p.count));
    $("sf-size").hidden = auto || scan;
    document.querySelectorAll("[data-size]").forEach(function (b) {
      b.classList.toggle("on", +b.dataset.size === p.size);
      b.disabled = !free || +b.dataset.size === p.size;
    });
    $("sf-reset").disabled = !free;
    $("sf-image").hidden = !photo; $("sf-map").hidden = photo;
    if (photo) {
      if (sfImageRev !== p.rev) {
        sfMarks = []; sfPixel = null; sfImageRev = p.rev;
        $("sf-photo").querySelector("i").hidden = true;
        loadSurfacePhoto(p.rev);
        $("sf-corner").innerHTML = m.ucs_points.map(function (q,i) {
          return q ? '<option value="'+(i+1)+'">Точка UCS '+(i+1)+'</option>' : "";
        }).join("");
      }
      $("sf-streams").textContent = p.frame_info || "";
      $("sf-reload").hidden = sfLoad !== "error";
      $("sf-anchors").hidden = !!p.preview_only || sfLoad !== "ready";
      $("sf-corner").hidden = !!p.mark_mode;
      $("sf-back").hidden = !p.mark_mode || !sfMarks.length;
      $("sf-anchor").textContent = p.mark_mode && sfMarks.length < 2 ? "Запомнить метку " + (sfMarks.length+1) : "Привязать кадр";
      $("sf-anchor").disabled = !free || !sfPixel;
    } else sfMap(p, lv, m.zero);
    $("sf-detail").hidden = !photo || !sfPixel;
    if (p.scanning && scan && p.scan && p.scan.reuse && p.scan.reuse.pending) {
      title = "Пересчитываю снятые кадры в новой UCS";
      hint = "Рука стоит, камера не запускается. Если нужны ещё кадры, досъёмку можно будет запустить отдельно.";
    } else if (p.scanning) {
      title = "Идёт съёмка Ferret…"; hint = "Прогрев 3 с, затем сбор 24 кадров ИК и глубины. Не двигайте руку. Для отмены нажмите СТОП.";
    } else if (photo) {
      title = "Привязка Ferret"; hint = "Выберите номер касания UCS. На снимке нажмите точно на ту же метку и подтвердите. Красным отмечены пропуски глубины.";
    } else if (scan && !p.views && !g) {
      title = "Скан камерой";
      hint = "Шпиндель выключен. Поставьте руку как для резки (фреза перпендикулярно детали), но отведите по Z+ так, чтобы камера " +
        "была в 220–280 мм от детали («Деталь Z» около 150–165) и смотрела в середину рисунка. Нажмите «Рассчитать обход»: " +
        "рука сама наклонит камеру на 8–12° против засвета, снимет, объедет и вернётся в исходную позу. " +
        "«Снять кадр 0» — если камеру уже наклонили вручную.";
    } else if (scan && !g && !p.error && !p.applicable && !p.ready) {
      title = "Кадр 0 снят";
      hint = "Рассчитайте обход: кадры над траекторией фрезы, сдвигами на этой же высоте. Расчёт без движения.";
    } else if (auto && p.missing) {
      title = p.views ? "Осталось узлов — " + p.missing : "Первый кадр Ferret";
      hint = p.views ? "Сместите камеру к серой зоне. Оставьте в кадре минимум три уже измеренных узла." :
        "В кадре нужна контрастная метка на месте одного из касаний UCS, немного в стороне от кромки. Для «По 3 меткам» все три метки UCS должны быть видны одновременно.";
    } else if (quality && p.error && quality.interrupted) {
      title = "Обход прерван";
      hint = "Этап «" + quality.interrupted.label + "». Карта не применяется. " +
        "Проверьте причину остановки ниже и положение руки. Автоматического продолжения нет.";
    } else if (quality && p.error && quality.stitch && quality.stitch.shift_blocked) {
      title = "Слишком большая поправка Z между кадрами";
      hint = "Карта заблокирована. Сохраните проверку Z. Проверьте крепление и привязку Ferret по доске ChArUco. " +
        "После проверки заново привяжите кончик фрезы и снимите UCS.";
    } else if (quality && p.error && quality.placement && quality.placement.extension) {
      var stage = quality.placement.extension.status;
      title = stage === "confirm" ? "Сверьте новые углы" : stage === "blocked" ?
        "Расширение недоступно" : "Рисунок выходит за UCS";
      hint = stage === "blocked" ? "Проверьте причину в карточке примерки. Карта Z отклонена." :
        "Оставьте руку и деталь на месте. Сверьте предложенный контур с заготовкой. До подтверждения действуют прежние углы UCS.";
    } else if (quality && p.error && p.error === quality.edge_error) {
      title = "Не удалось отделить деталь от фона";
      hint = "Сверьте границы детали, ноль рисунка и привязку камеры к кончику. Повторите скан.";
    } else if (quality && p.error && ((edge && edge.blocked) || /заходит за край материала/.test(p.error))) {
      title = "Проверьте край заготовки";
      hint = quality.placement ? "Сверьте весь рисунок с кромками заготовки. Карта Z отклонена." :
        "Проверьте, помещается ли весь рисунок на детали, включая надпись. Сверьте ноль рисунка и привязку камеры к кончику. " +
        "Координаты отмечают проблемные узлы. Не переносите на них ноль. После проверки снимите карту заново.";
    } else if (scan && p.scan && p.scan.quality && p.scan.quality.can_rescan) {
      title = "Нужна досъёмка"; hint = p.scan.reuse ?
        "Для уточнения отдельных участков рассчитайте досъёмку. Оставьте руку в позе последнего отхода, заготовку не перемещайте." :
        p.scan.quality.conflict ?
        "Оранжевым отмечены спорные зоны. Оставьте руку и деталь на месте. Рассчитайте повтор всех ракурсов спорных участков." :
        "Оранжевым отмечены центры пропусков. Оставьте руку и заготовку на месте. Рассчитайте только дополнительные кадры.";
    } else if (p.error) {
      title = "Карта отклонена"; hint = quality && quality.conflict && /расход|расхожд|разброс/.test(p.error) ?
        "Кадры расходятся. Проверьте крепление и переснимите всю область или выберите «Точный» для измерения касаниями." : scan ? "Причина — ниже. Нажмите «Начать заново», поправьте позу камеры и снимите снова." :
        "Отмените последнее касание или начните заново.";
    } else if (t && raw) {
      var dx = t[0]-raw[0], dy = t[1]-raw[1];
      targetOk = Math.hypot(dx, dy) <= p.tolerance && Math.abs(raw[2]) <= 6 && lv.turn <= .1;
      title = auto ? (p.count ? "Контроль "+p.count+" из 3" : "Привязка высоты в центре") : "Касание "+(found+1)+" из "+total;
      hint = "Цель   X "+fx(t[0],2)+"   Y "+fx(t[1],2)+" мм\nΔX "+fx(dx,2)+"   ΔY "+fx(dy,2)+" мм\nZ от UCS   "+fx(raw[2],2)+" мм\n"+
        (targetOk ? "Запишите только фактическое касание." : "Допуск по XY ±"+fx(p.tolerance,2)+" мм. Проверьте угол и Z.") +
        "\nБирюзовый круг — цель, белый — кончик.";
    } else if (p.ready || p.applicable) {
      title = p.ready ? "Карта применяется" : scan && p.scan && p.scan.reuse && p.scan.reuse.frames ?
        "Карта Z пересчитана" : "Измерения завершены";
      hint = "Z = 0 по поверхности. " + (m.zero[2] ? "Для применения потребуется сбросить Z "+fx(m.zero[2],3)+" мм. " : "") +
        "Сверьте высоты, проверьте путь и выполните прогон в воздухе.";
      if (scan && p.scan && p.scan.need_verify) {
        title = "Проверьте высоту в 3 точках";
        hint = "Карта поставлена по одному касанию. Применить её можно только после проверки высоты.";
      }
    }
    if (active && g.control && g.index < g.stops.length) {
      // контрольные касания: цель -- из маршрута обхода (у скана нет цели в карте)
      title = (g.extension === "touch" ? "Угол UCS "+g.corner_ids[g.index]+" · касание " :
        g.verify ? "Независимое касание " : "Контрольное касание ") + (g.index + 1) + " из " + g.stops.length;
      t = g.stops[g.index][1];
      targetOk = !!raw && Math.hypot(t[0]-raw[0], t[1]-raw[1]) <= .2 && Math.abs(raw[2]) <= 6 && lv.turn <= .1;
    }
    if (scan && p.scan && p.scan.outside_ucs && !g && !p.error) {
      title = "Скан за границами UCS";
      hint = "Рисунок выходит за текущую UCS. Обход нужен только для примерки. Перед стартом проверьте свободную область за углами UCS. " + hint;
    }
    walkUi(p, raw, free, targetOk);
    if (active && g.phase === "wait") {
      hint = (t ? "Цель   X "+fx(t[0],2)+"   Y "+fx(t[1],2)+" мм\n" : "") +
        "Подведите фрезу кнопкой «К детали» (держать). Убедитесь в касании перед подтверждением.";
    }
    if (g && g.control && active && g.phase === "wait" && raw && t) {
      hint += "\nОтклонение XY " + fx(Math.hypot(t[0]-raw[0], t[1]-raw[1]), 3) + " мм из 0,20 мм. Z " + fx(raw[2], 3) + " мм";
    }
    if (scan && !g && p.error && p.scan && p.scan.can_control)
      hint = "Проверьте причину ниже. Можно повторить обход без повторного скана или начать заново.";
    if (g && !active) {
      title = g.reuse ? "Досъёмка после расширения UCS" : g.extension ? "Маршрут за границами UCS" : "Маршрут рассчитан";
      hint = g.reuse ? (prep.canStartReuse(p, m.zero) ?
        "План рассчитан без движения. Сверьте позиции фланца в таблице и выключите шпиндель перед запуском." :
        "План недоступен. Сверьте состояние карты и откройте полный предпросмотр той же программы.") :
        "Проверьте направление +Z и свободный проход всей руки. Кинематика проверяется перед каждым переходом.";
    }
    if (active && g.phase !== "wait") {
      title = g.label;
      hint = "Позиция "+Math.min(g.index+1,g.stops.length)+" из "+g.stops.length+". Дождитесь остановки.";
    }
    if (photo && p.mark_mode) {
      title = "Метка UCS " + (sfMarks.length+1) + " из 3";
      hint = "На одном снимке укажите центры касаний 1, 2, 3 по порядку. Уточните центр в увеличении. Если метки не видны, переснимите кадр.";
    }
    if (photo && p.preview_only) {
      title = "Только предпросмотр";
      hint = "Измерение отклонено. Этот снимок нельзя привязать к UCS. Устраните причину и переснимите.";
    }
    if (photo && sfLoad === "error") {
      title = "Сервер получил кадр";
      hint = "Браузер не загрузил изображение. Нажмите «Загрузить снимок снова». Повторная съёмка не нужна.";
    }
    if (auto && p.fit_mm != null) hint += "\nПо 3 меткам · невязка " + fx(p.fit_mm, 2) + " мм";
    $("sf-title").textContent = title;
    $("sf-info").textContent = hint;
    setHtml($("sf-progress"), bar(100*found/total));
    $("sf-warning").textContent = (quality && quality.interrupted && quality.interrupted.reason) ||
      p.notice || (!active && !g && p.error) || (!g && frame === 0 && !p.scanning ?
      "Джойстик в осях базы. Цель и смещения указаны в осях детали." : "");
    var sr = scan && p.scan && p.scan.touches ? p.scan : null;
    $("sf-errors").textContent = sr ? "Наклон к касаниям "+fx(sr.tilt,2)+"°, сдвиг Z "+fx(sr.shift,2)+" мм, покрыто "+fx(sr.cover,1)+"%\n" +
      "Расхождение на перекрытиях (P90) до " + fx(sr.seam_error, 3) + " мм\n" +
      sr.touches.map(function (q) { return "Касание "+q.n+": "+(q.raw == null ? "нет данных" :
        "карта − касание "+fx(q.raw,2)+" мм"+(q.loo == null ? "" : ", по очереди "+fx(q.loo,2)+" мм")); }).join("\n") +
      (sr.notes && sr.notes.length ? "\n" + sr.notes.join("\n") : "") :
      auto && p.count ? "Сдвиг Z "+fx(p.bias,2)+" мм (до 1 мм)\nОтклонения "+(p.errors.map(function(e){return fx(e,2);}).join(" / ") || "—")+" мм (до ±0,50)" : "";
    var failed = scan && p.scan && p.scan.quality && p.scan.quality.failed_touches;
    if (failed) $("sf-errors").textContent = "Проверка Z в мм. Ошибка рассчитана без проверяемой точки.\n" +
      failed.map(function (q) {
        return q.n+" · X "+fx(q.xy[0],2)+" Y "+fx(q.xy[1],2)+" · касание "+fx(q.z,2)+
          (q.map_z == null ? " · нет данных карты" : " · карта "+fx(q.map_z,2)+
           (q.loo == null ? "" : " · ошибка "+fx(q.loo,2)));
      }).join("\n");
    $("sf-scan").hidden = active || p.scanning || (scan ? !!p.views || !!g : !auto || !p.missing);
    $("sf-three").hidden = scan || $("sf-scan").hidden || !!p.views || (photo && p.mark_mode) || p.mark_mode === undefined;
    $("sf-three").disabled = !free;
    $("sf-scan").textContent = scan ? "Снять кадр 0" : photo ? (p.mark_mode ? "Переснять по 3 меткам" : "Переснять") : p.views ? "Добавить кадр" : "Снять кадр";
    $("sf-touch").hidden = active || !t;
    $("sf-undo").hidden = active || !p.count;
    var needVerify = !!(scan && p.scan && p.scan.need_verify);
    $("sf-apply").hidden = !!g || !p.applicable || p.ready || needVerify;
    if (needVerify) $("sf-verify-count").value = "3";
    $("sf-verify-count").disabled = needVerify;
    prep.quality(p, free, m.zero);
    $("sf-control").hidden = !scan || !!g || !(p.scan && p.scan.can_control);
    $("sf-extra").hidden = $("sf-control").hidden || !p.scan.can_extend;
    $("sf-extra").disabled = !free;
    $("sf-strategy").hidden = $("sf-control").hidden;
    $("sf-strategy").disabled = $("sf-control").disabled = !free;
    $("sf-control").textContent = sr && sr.control ? "Повторить контрольные касания" : "Рассчитать касания";
    $("sf-done").hidden = !p.ready || !!g;
    ["scan","undo","apply"].forEach(function(cmd){ $("sf-"+cmd).disabled = !free; });
    $("sf-touch").disabled = !free || !targetOk;
  }

  if (tab === "ucs") contactJog();
  var calibration = window.MillCalibration && window.MillCalibration(send, owner, calibrationVisible);
  document.body.classList.toggle("tab-calibration", tab === "calibration");
  var prep = window.MillPrep({api:api, send:send, open:openSaved, list:loadList, setTab:setTab});
  document.body.classList.toggle("tab-prep", tab === "prep");
  document.body.classList.toggle("tab-surface", tab === "surface");
  document.body.classList.toggle("tab-ucs", tab === "ucs");
  $("tabs").querySelectorAll("button").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-tab") === tab); });

  poll();
})();
