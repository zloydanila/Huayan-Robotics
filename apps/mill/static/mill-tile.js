// Фрезеровщик -- встраивается в родной пульт контроллера (/ui/ на сервере apps/mill/server.py).
//
// Как общая панель (apps/web/static/panel.js): остаются плитки «Готовность» (первая, всегда),
// «Управление», «Программа», «Движение», добавляется плитка «Milling»; остальные плитки и
// «Руководство» скрыты (display:none -- сам пульт на контроллере не меняется).
// «Milling» открывает страницу фрезеровщика (/mill/) под строкой плиток, во фрейме:
// её стили и скрипты не смешиваются со стилями пульта.
(function () {
  if (window.__millTile) return;
  window.__millTile = true;

  var KEEP_TAB_LABELS = ["Готовность", "Ready", "Управление", "Control", "Программа", "Program",
                         "Движение", "Move", "Motion"];
  var HIDE_EXTRA_LABELS = ["Руководство", "Guide", "User Guide", "Manual"];
  var ANCHOR_TAB_LABELS = ["HRApp"];   // наша плитка -- копия этой (сама она скрыта)
  var BLUE = "#3790fc";
  var open = false, autoOpened = false;

  var ICON = '<svg class="ml-icon" viewBox="0 0 32 32" width="30" height="30" fill="none" stroke="currentColor" ' +
    'stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">' +
    '<path d="M13 3h6v6h-6zM14 9h4v8l-2 3-2-3z"/><path d="M16 20v3"/><path d="M4 28h24M7 28v-3h18v3"/></svg>';

  var css = [
    ".ml-tile{cursor:pointer}",
    ".ml-tile.ml-on{background:" + BLUE + " !important}",
    ".ml-dimmed{background:transparent !important}",
    ".ml-tile .ml-icon{display:block;margin:0 auto;color:#fff}",
    ".ml-tile .ml-dot{position:absolute;top:8px;left:calc(50% + 14px);width:8px;height:8px;border-radius:50%;background:#8b929d}",
    "#mill-page{position:fixed;left:0;right:0;bottom:0;z-index:1500;background:#2b3038;display:none}",
    "#mill-page.open{display:block}",
    "#mill-page iframe{width:100%;height:100%;border:0;display:block;background:#2b3038}"
  ].join("\n");

  function el(html) { var d = document.createElement("div"); d.innerHTML = html.trim(); return d.firstChild; }
  var style = document.createElement("style"); style.textContent = css; document.head.appendChild(style);
  var page = el('<div id="mill-page"></div>');
  var frame = null;
  document.body.appendChild(page);

  // --- плитки пульта ------------------------------------------------------------------------
  function navBar() { return document.querySelector(".nav-wrap"); }
  function leafWithText(scope, labels) {
    var all = scope.querySelectorAll("*");
    for (var i = 0; i < all.length; i++) {
      var e = all[i];
      if (e.children.length === 0 && labels.indexOf((e.textContent || "").trim()) >= 0) return e;
    }
    return null;
  }
  function tileOf(label, nav) {
    var t = label;
    while (t.parentElement && t.parentElement !== nav && t.parentElement.children.length < 4) t = t.parentElement;
    return t;
  }
  function findTile(labels) {
    var nav = navBar();
    if (!nav) return null;
    var lab = leafWithText(nav, labels);
    return lab ? tileOf(lab, nav) : null;
  }

  var tile = null, tileRow = null;
  function buildTile(ref) {
    var t = ref.cloneNode(true);
    t.classList.add("ml-tile");
    Array.prototype.slice.call(t.classList).forEach(function (c) { if (/active|current|select/i.test(c)) t.classList.remove(c); });
    t.removeAttribute("href"); t.removeAttribute("id"); t.style.display = "";
    t.querySelectorAll("[href]").forEach(function (a) { a.removeAttribute("href"); });
    var lab = leafWithText(t, ANCHOR_TAB_LABELS);
    if (lab) lab.textContent = "Milling";
    t.title = "Фрезеровщик: инструмент, UCS, G-code, запуск";
    if (getComputedStyle(ref).position === "static") t.style.position = "relative";
    t.appendChild(el('<span class="ml-dot"></span>'));
    t.addEventListener("click", function (e) { e.preventDefault(); e.stopPropagation(); setOpen(true); }, true);
    return t;
  }
  function swapIcon(t) {
    if (t.__mlIcon) return;
    var icon = el(ICON), done = false;
    var imgs = t.querySelectorAll("img,svg:not(.ml-icon)");
    if (imgs.length) { imgs[0].parentNode.replaceChild(icon, imgs[0]); done = true; }
    var all = t.querySelectorAll("*");
    for (var i = 0; i < all.length; i++) {
      var e = all[i];
      if (e.classList.contains("ml-dot") || e === icon || icon.contains(e)) continue;
      var cs = getComputedStyle(e);
      if (cs.backgroundImage && cs.backgroundImage !== "none") {
        e.style.backgroundImage = "none";
        if (!done) { e.appendChild(icon); done = true; }
      }
      var before = getComputedStyle(e, "::before").content;
      if (before && before !== "none" && before !== "normal" && before !== '""' && e.children.length === 0 && !(e.textContent || "").trim()) {
        e.style.display = "none";
        if (!done) { e.parentNode.insertBefore(icon, e); done = true; }
      }
    }
    if (!done) t.insertBefore(icon, t.firstChild);
    t.__mlIcon = true;
  }
  function tidyNav() {
    if (!tileRow) return;
    var kids = tileRow.children;
    for (var i = 0; i < kids.length; i++) {
      var k = kids[i];
      if (k === tile) continue;
      // первая плитка -- состояние робота («Готовность»); её подпись меняется, держим по позиции
      var keep = i === 0 || KEEP_TAB_LABELS.indexOf((k.textContent || "").trim()) >= 0;
      if (!keep && k.style.display !== "none") k.style.display = "none";
    }
    var extra = findTile(HIDE_EXTRA_LABELS);
    if (extra && extra.style.display !== "none") extra.style.display = "none";
  }
  function placeTile() {
    var nav = navBar();
    if (!nav) {
      if (tile && tile.parentNode) tile.parentNode.removeChild(tile);
      tile = null; tileRow = null;
      if (open) setOpen(false);
      autoOpened = false;
      return;
    }
    if (!(tile && nav.contains(tile))) {
      var ref = findTile(ANCHOR_TAB_LABELS);
      if (!ref) return;
      tile = buildTile(ref);
      tileRow = ref.parentNode;
      tileRow.insertBefore(tile, ref.nextSibling);
      swapIcon(tile);
      if (!autoOpened) { autoOpened = true; setOpen(true); }
    }
    tidyNav();
    page.style.top = Math.max(0, nav.getBoundingClientRect().bottom) + "px";
    renderTile();
  }
  var placeQueued = false;
  new MutationObserver(function (muts) {
    if (placeQueued) return;
    for (var i = 0; i < muts.length; i++) if (!page.contains(muts[i].target) && muts[i].target !== page) {
      placeQueued = true;
      requestAnimationFrame(function () { placeQueued = false; placeTile(); });
      return;
    }
  }).observe(document.documentElement, { childList: true, subtree: true });
  window.addEventListener("resize", placeTile);
  document.addEventListener("click", function (e) {   // нажата их плитка -> уходим со своей страницы
    if (!open || !tileRow) return;
    if (tileRow.contains(e.target) && !(tile && tile.contains(e.target))) setOpen(false);
  }, true);
  function dimTheirActive(on) {
    if (!tileRow) return;
    var kids = tileRow.children;
    for (var i = 0; i < kids.length; i++) {
      var k = kids[i];
      if (k === tile) continue;
      if (!on) { k.classList.remove("ml-dimmed"); continue; }
      if (/rgb\(\s*55,\s*144,\s*252/.test(getComputedStyle(k).backgroundColor)) k.classList.add("ml-dimmed");
    }
  }
  function renderTile() {
    if (!tile) return;
    tile.classList.toggle("ml-on", open);
  }

  // --- состояние на точке плитки: зелёная -- подключено, оранжевая -- идёт программа или проверка, красная -- ошибка --
  var dotState = "";
  function pollDot() {
    fetch("/mill/api/state").then(function (r) { return r.json(); }).then(function (s) {
      var m = s.machine || {}, c = "#8b929d";
      if (s.status === "error") c = "#ff4066";
      else if (m.run || m.checking) c = "#e6a23c";
      else if (s.status === "ready") c = "#4cc192";
      if (c !== dotState && tile) { dotState = c; var d = tile.querySelector(".ml-dot"); if (d) d.style.background = c; }
    })["catch"](function () {});
  }
  setInterval(pollDot, 1000);

  // --- открыть / закрыть ---------------------------------------------------------------------
  function stopJogInside() {
    try { if (frame && frame.contentWindow && frame.contentWindow.millStopJog) frame.contentWindow.millStopJog(); } catch (e) { /* ничего */ }
  }
  function setOpen(v) {
    open = v;
    if (v && !frame) {
      frame = document.createElement("iframe");
      frame.src = "/mill/?embed=1";
      frame.title = "Фрезеровщик";
      page.appendChild(frame);
    }
    if (!v) stopJogInside();
    page.classList.toggle("open", v);
    dimTheirActive(v);
    renderTile();
  }
})();
