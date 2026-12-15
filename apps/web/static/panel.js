// Rawshan -- injected on top of the Huayan web pendant (/ui/ on our server).
//
// On OUR site the pendant is trimmed to what the scanning workflow needs:
// tabs "Готовность" (first tile, always) and "Движение" stay, plus our
// "Rawshan" tab; the rest of the tile row and "Руководство" are hidden
// (display:none -- the controller's own /dist is untouched).
//
// The Rawshan page is self-contained -- no tab switching:
//   left : live camera (distance on the picture) + hold-to-move JOG pad
//          (base axes before calibration, wall directions after)
//   right: 1 Калибровка (auto / load / manual / hold check)
//          2 Область     (corner 1 / corner 2 / overlap / grid summary)
//          3 Скан        (dry run / scan / progress)
//          result + history
// A small floating card shows scan progress while another pendant tab is open.
// Look: the pendant's dark chrome + its active-tile blue (#3790fc).
(function () {
  if (window.__rawshanPanel) return;
  window.__rawshanPanel = true;

  // ---- configuration ------------------------------------------------------------------
  var KEEP_TAB_LABELS = ["Готовность", "Ready", "Движение", "Move", "Motion"];
  var HIDE_EXTRA_LABELS = ["Руководство", "Guide", "User Guide", "Manual"];
  var ANCHOR_TAB_LABELS = ["HRApp"];   // our tile is cloned from this one (then it is hidden)
  var JOG_REPEAT_MS = 100;

  var API = "/rawshan/api";
  var open = false, autoOpened = false;
  var coachOn = false;
  var state = {}, runs = [], lastResultRun = null;
  var jogSpeed = 20;
  try { jogSpeed = +localStorage.getItem("rawshan.jog.speed") || 20; } catch (e) {}
  var mapMode = "shape";                              // heightmap view: "shape" (whole wall) | "detail" (small defects)
  try { mapMode = localStorage.getItem("rawshan.map.mode") === "detail" ? "detail" : "shape"; } catch (e) {}
  var view3d = null, loading3d = null;              // 3D heightmap view (wall3d.js; three.js loaded on first use)
  var layer3d = "height", exag3d = { height: 10, thickness: 10, relief: 30 };
  var fillLayer = 5, shownRun = null, fillKey = "";   // plaster plan: min layer (mm), scan picked in history
  var tab = "scan", newResult = false;                // page tab: "scan" | "results"
  try { fillLayer = +localStorage.getItem("rawshan.fill.layer") || 5; } catch (e) {}
  var fillPlumb = 0;                                  // plan: 0 = parallel to the wall, 1 = plumb (vertical)
  try { fillPlumb = localStorage.getItem("rawshan.fill.plumb") === "1" ? 1 : 0; } catch (e) {}
  function plumbSeg() {
    return '<span class="rs-seg" style="margin-left:8px" title="Готовая стена параллельно нынешней или строго вертикально ' +
      '(по калибровке камеры на руке; верно, если робот стоит по уровню)"><button data-plumb="0"' + (fillPlumb ? "" : ' class="on"') +
      '>параллельно</button><button data-plumb="1"' + (fillPlumb ? ' class="on"' : "") + ">по отвесу</button></span>";
  }
  var trajWidth = 60, trajPass = 10;                  // application path: strip width, max mm per pass
  try { trajWidth = +localStorage.getItem("rawshan.traj.width") || 60; trajPass = +localStorage.getItem("rawshan.traj.pass") || 10; } catch (e) {}
  var autoArmUntil = 0;              // two-step confirm for auto-calibration
  var MOTION = { RUNNING: 1, RECOVERING: 1, AVOIDING: 1 };

  var C = { blue: "#3790fc", blueHover: "#5ea6fd", green: "#4cc192", red: "#ff4066", redHover: "#ff6683",
            orange: "#e6a23c", bg: "#2b3038", surface: "#343a43", surface2: "#3d444f", border: "#4b5360",
            text: "#e8eaed", text2: "#b9bfc8", text3: "#8b929d" };
  var FONT = "'Helvetica Neue',Helvetica,'PingFang SC','Hiragino Sans GB','Microsoft YaHei',Arial,sans-serif";

  var ICON = '<svg class="rs-icon" viewBox="0 0 32 32" width="30" height="30" fill="none" stroke="currentColor" ' +
    'stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">' +
    '<path d="M4 10V5h5M23 5h5v5M28 22v5h-5M9 27H4v-5"/>' +
    '<path d="M9 12h14M9 16h14M9 20h9" stroke-dasharray="2.5 2.5"/></svg>';

  var css = [
    "#rawshan-root{all:initial}",
    "#rawshan-root *,.rs-tile *{box-sizing:border-box}",
    ".rs-tile{cursor:pointer}",
    ".rs-tile.rs-on{background:" + C.blue + " !important}",
    ".rs-dimmed{background:transparent !important}",
    ".rs-tile .rs-icon{display:block;margin:0 auto;color:#fff}",
    ".rs-tile .rs-dot{position:absolute;top:8px;left:calc(50% + 14px);width:8px;height:8px;border-radius:50%;background:#8b929d}",
    ".rs-ui{font-family:" + FONT + ";font-size:14px;line-height:1.5;color:" + C.text + "}",
    // buttons / tags
    ".rs-b{display:inline-flex;align-items:center;justify-content:center;gap:6px;height:34px;padding:0 14px;font-size:14px;font-family:" + FONT + ";",
    " border-radius:4px;border:1px solid " + C.border + ";background:" + C.surface2 + ";color:" + C.text + ";cursor:pointer;white-space:nowrap;user-select:none}",
    ".rs-b:hover{border-color:" + C.blue + ";color:#fff}",
    ".rs-b.primary{background:" + C.blue + ";border-color:" + C.blue + ";color:#fff}",
    ".rs-b.primary:hover{background:" + C.blueHover + ";border-color:" + C.blueHover + "}",
    ".rs-b.success{background:" + C.green + ";border-color:" + C.green + ";color:#fff}",
    ".rs-b.warn{background:" + C.orange + ";border-color:" + C.orange + ";color:#fff}",
    ".rs-b.danger{background:" + C.red + ";border-color:" + C.red + ";color:#fff;font-weight:500}",
    ".rs-b.danger:hover{background:" + C.redHover + ";border-color:" + C.redHover + "}",
    ".rs-b.stop{background:#fff;border-color:#fff;color:" + C.red + ";font-weight:700;height:36px;padding:0 22px;letter-spacing:1px}",
    ".rs-b.ghost{background:transparent;border-color:rgba(255,255,255,.6);color:#fff}",
    ".rs-b.small{height:28px;padding:0 10px;font-size:13px}",
    ".rs-b.wide{flex:1}",
    ".rs-b:disabled,.rs-b:disabled:hover{opacity:.38;cursor:not-allowed;border-color:" + C.border + ";color:" + C.text2 + "}",
    ".rs-b.primary:disabled,.rs-b.primary:disabled:hover{background:" + C.blue + ";color:#fff}",
    ".rs-tag{display:inline-block;height:22px;line-height:20px;padding:0 8px;font-size:12px;border-radius:4px;border:1px solid;white-space:nowrap}",
    ".rs-tag.info{color:" + C.text2 + ";background:rgba(255,255,255,.05);border-color:" + C.border + "}",
    ".rs-tag.ok{color:" + C.green + ";background:rgba(76,193,146,.12);border-color:rgba(76,193,146,.4)}",
    ".rs-tag.warn{color:" + C.orange + ";background:rgba(230,162,60,.12);border-color:rgba(230,162,60,.4)}",
    ".rs-tag.err{color:" + C.red + ";background:rgba(255,64,102,.12);border-color:rgba(255,64,102,.4)}",
    ".rs-tag.hd{color:#fff;background:rgba(255,255,255,.18);border-color:rgba(255,255,255,.35)}",
    ".rs-muted{color:" + C.text3 + ";font-size:12px}",
    ".rs-err{color:" + C.red + "}",
    ".rs-row{display:flex;align-items:center;gap:8px;margin:8px 0;flex-wrap:wrap}",
    ".rs-bar{height:6px;border-radius:3px;background:" + C.surface2 + ";overflow:hidden;margin:6px 0}",
    ".rs-bar i{display:block;height:100%;background:" + C.blue + ";width:0;transition:width .25s}",
    ".rs-seg{display:inline-flex;border:1px solid " + C.border + ";border-radius:4px;overflow:hidden}",
    ".rs-seg button{height:28px;padding:0 10px;border:0;background:" + C.surface2 + ";color:" + C.text2 + ";font-family:" + FONT + ";font-size:13px;cursor:pointer}",
    ".rs-seg button+button{border-left:1px solid " + C.border + "}",
    ".rs-seg button.on{background:" + C.blue + ";color:#fff}",
    // page
    "#rawshan-page{position:fixed;left:0;right:0;bottom:0;z-index:1500;background:" + C.bg + ";display:none;flex-direction:column}",
    "#rawshan-page.open{display:flex}",
    ".rs-top{display:flex;align-items:center;gap:10px;height:54px;flex:0 0 auto;padding:0 16px;background:" + C.blue + ";color:#fff}",
    ".rs-top .t{font-size:16px;font-weight:500;margin-right:6px}",
    ".rs-top .sp{flex:1}",
    ".rs-x{background:none;border:0;color:#fff;opacity:.85;font-size:18px;cursor:pointer;padding:0 4px;line-height:1}",
    ".rs-x:hover{opacity:1}",
    ".rs-body{flex:1;overflow:auto;padding:16px 20px 28px;display:grid;grid-template-columns:minmax(0,1.25fr) minmax(380px,1fr);gap:18px;align-items:start}",
    "@media (max-width:1000px){.rs-body{grid-template-columns:1fr;padding:12px}}",
    ".rs-col{min-width:0;display:flex;flex-direction:column;gap:14px}",
    ".rs-box{background:" + C.surface + ";border:1px solid " + C.border + ";border-radius:6px;overflow:hidden}",
    ".rs-box>.h{display:flex;align-items:center;gap:8px;padding:8px 12px;font-size:13px;font-weight:500;color:#fff;background:rgba(55,144,252,.85)}",
    ".rs-box>.in{padding:12px}",
    // camera
    ".rs-camwrap{position:relative;background:#1f2329}",
    ".rs-cam{width:100%;max-height:52vh;object-fit:contain;display:block;min-height:180px}",
    ".rs-camdist{position:absolute;left:10px;top:8px;padding:4px 10px;border-radius:4px;background:rgba(0,0,0,.55);color:#fff;font-size:22px;font-weight:500}",
    ".rs-camdist small{font-size:12px;color:" + C.text2 + ";font-weight:400;margin-left:6px}",
    ".rs-camwarn{position:absolute;left:10px;right:10px;bottom:8px;padding:5px 10px;border-radius:4px;background:rgba(255,64,102,.9);color:#fff;font-size:13px;display:none}",
    ".rs-camstate{position:absolute;right:10px;top:8px}",
    ".rs-edge{position:absolute;display:none;border-radius:2px}",
    ".rs-camj5{position:absolute;left:10px;top:54px;padding:3px 10px;border-radius:4px;background:rgba(0,0,0,.55);color:#fff;font-size:13px;display:none}",
    // jog
    ".rs-jog{display:grid;grid-template-columns:auto auto;gap:18px;align-items:center;justify-content:center;padding:12px}",
    ".rs-cross{display:grid;grid-template-columns:repeat(3,64px);grid-template-rows:repeat(3,48px);gap:6px}",
    ".rs-depth{display:grid;grid-template-rows:48px 48px;gap:6px;width:116px}",
    ".rs-jb{border-radius:6px;border:1px solid " + C.border + ";background:" + C.surface2 + ";color:#fff;font-family:" + FONT + ";font-size:13px;",
    " cursor:pointer;user-select:none;touch-action:none;display:flex;flex-direction:column;align-items:center;justify-content:center;line-height:1.15}",
    ".rs-jb .ar{font-size:18px}",
    ".rs-jb:hover{border-color:" + C.blue + "}",
    ".rs-jb.held{background:" + C.blue + ";border-color:" + C.blue + "}",
    ".rs-jb:disabled{opacity:.35;cursor:not-allowed}",
    ".rs-jb.ctr{background:transparent;border:1px dashed " + C.border + ";color:" + C.text3 + ";font-size:11px;cursor:default}",
    ".rs-jogfoot{display:flex;align-items:center;justify-content:space-between;gap:8px;padding:0 12px 12px;flex-wrap:wrap}",
    // steps
    ".rs-step{background:" + C.surface + ";border:1px solid " + C.border + ";border-radius:6px;overflow:hidden}",
    ".rs-step.locked{opacity:.55}",
    ".rs-step>.h{display:flex;align-items:center;gap:10px;padding:10px 12px;border-bottom:1px solid " + C.border + "}",
    ".rs-step>.h .n{width:24px;height:24px;border-radius:50%;flex:0 0 24px;display:inline-flex;align-items:center;justify-content:center;",
    " font-size:13px;font-weight:700;background:" + C.surface2 + ";color:" + C.text2 + ";border:1px solid " + C.border + "}",
    ".rs-step.cur>.h .n{background:" + C.blue + ";border-color:" + C.blue + ";color:#fff}",
    ".rs-step.done>.h .n{background:" + C.green + ";border-color:" + C.green + ";color:#fff}",
    ".rs-step>.h .t{flex:1;font-weight:500;color:#fff}",
    ".rs-step>.in{padding:10px 12px 12px}",
    ".rs-sum{color:" + C.text + ";margin-bottom:8px}",
    ".rs-sum b{color:#fff}",
    "details.rs-more{margin-top:8px;border-top:1px solid " + C.border + ";padding-top:6px}",
    "details.rs-more>summary{cursor:pointer;color:" + C.text2 + ";font-size:13px;list-style:none}",
    "details.rs-more>summary::before{content:'▸ ';color:" + C.text3 + "}",
    "details.rs-more[open]>summary::before{content:'▾ '}",
    ".rs-check{display:flex;align-items:center;gap:8px;margin:5px 0;color:" + C.text2 + ";font-size:13px}",
    ".rs-check .ic{width:18px;height:18px;border-radius:50%;flex:0 0 18px;display:inline-flex;align-items:center;justify-content:center;font-size:12px;color:#fff;background:" + C.border + "}",
    ".rs-check.ok .ic{background:" + C.green + "}",
    ".rs-check.warn .ic{background:" + C.orange + "}",
    ".rs-cbtn{display:flex;gap:8px}",
    ".rs-cbtn .rs-b{flex:1;height:44px;flex-direction:column;gap:0;line-height:1.2}",
    ".rs-cbtn .rs-b small{font-size:11px;opacity:.8}",
    // result & history
    // tabs in the blue bar
    ".rs-tabs{display:inline-flex;gap:2px;height:54px;margin-right:6px}",
    ".rs-proc{display:inline-flex;border:1px solid rgba(255,255,255,.55);border-radius:4px;overflow:hidden;margin-right:8px}",
    ".rs-proc button{height:30px;padding:0 12px;border:0;background:transparent;color:#fff;font-family:" + FONT + ";font-size:13px;cursor:pointer}",
    ".rs-proc button+button{border-left:1px solid rgba(255,255,255,.55)}",
    ".rs-proc button.on{background:#fff;color:" + C.blue + ";font-weight:500}",
    ".rs-proc button:disabled{opacity:.5;cursor:default}",
    ".rs-proc .dev{opacity:.7;font-size:11px;margin-left:4px}",
    "#rawshan-page.no-wallscan [data-wallscan]{display:none!important}",
    ".rs-tabs button{position:relative;height:54px;padding:0 16px;border:0;background:transparent;color:rgba(255,255,255,.75);",
    " font-family:" + FONT + ";font-size:15px;cursor:pointer;border-bottom:3px solid transparent}",
    ".rs-tabs button:hover{color:#fff}",
    ".rs-tabs button.on{color:#fff;font-weight:500;border-bottom-color:#fff;background:rgba(255,255,255,.1)}",
    ".rs-new{display:none;margin-left:6px;padding:0 6px;border-radius:9px;background:" + C.green + ";color:#fff;font-size:11px;line-height:18px;vertical-align:2px}",
    ".rs-new.on{display:inline-block}",
    "#rawshan-page.tab-results .rs-body,#rawshan-page.tab-wall .rs-body{display:none}",
    "#rawshan-page.tab-results #rs-tab-results{display:grid}",
    // demo tab: the scan page (camera + jog on the left), only the demo card on the right
    "#rs-demo{display:none}",
    "#rawshan-page.tab-demo #rs-demo{display:block}",
    "#rawshan-page.tab-demo #rs-tab-scan>.rs-col:last-child>:not(#rs-demo){display:none!important}",
    ".rs-demo-lim{width:100%;border-collapse:collapse;margin:6px 0}",
    ".rs-demo-lim td{padding:3px 4px;font-size:13px;color:" + C.text2 + "}",
    ".rs-demo-lim input[type=range]{width:100%}",
    ".rs-demo-big{font-size:22px;font-weight:500;color:#fff}",
    "#rawshan-page.tab-wall #rs-tab-wall{display:grid}",
    ".rs-wallres{grid-template-columns:300px minmax(0,1fr)}",
    ".rs-inp{flex:1;min-width:120px;height:34px;padding:0 10px;border-radius:4px;border:1px solid " + C.border + ";background:" + C.surface2 + ";",
    " color:" + C.text + ";font-family:" + FONT + ";font-size:14px}",
    ".rs-inp:focus{outline:none;border-color:" + C.blue + "}",
    "select.rs-inp{height:34px}",
    ".rs-chk{display:flex;align-items:center;gap:8px;color:" + C.text2 + ";font-size:13px;cursor:pointer}",
    ".rs-patch td{vertical-align:middle}",
    ".rs-x2{background:none;border:0;color:" + C.text3 + ";cursor:pointer;font-size:15px}",
    ".rs-x2:hover{color:" + C.red + "}",
    // results tab
    ".rs-res{flex:1;overflow:auto;padding:16px 20px 28px;display:none;grid-template-columns:250px minmax(0,1fr);gap:18px;align-items:start}",
    "@media (max-width:1000px){.rs-res{grid-template-columns:1fr;padding:12px}}",
    ".rs-runs .in{padding:6px;display:flex;flex-direction:column;gap:4px;max-height:calc(100vh - 200px);overflow:auto}",
    ".rs-run{display:block;width:100%;text-align:left;padding:8px 10px;border-radius:4px;border:1px solid transparent;background:transparent;",
    " color:" + C.text2 + ";font-family:" + FONT + ";font-size:13px;cursor:pointer;line-height:1.45}",
    ".rs-run b{color:#fff;font-weight:500;font-size:14px}",
    ".rs-run:hover{background:" + C.surface2 + "}",
    ".rs-run.on{background:rgba(55,144,252,.18);border-color:" + C.blue + "}",
    ".rs-result{min-width:0;display:flex;flex-direction:column;gap:14px}",
    ".rs-rhead{display:flex;align-items:center;gap:12px;flex-wrap:wrap}",
    ".rs-rhead .d{font-size:20px;font-weight:500;color:#fff}",
    ".rs-kpis{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}",
    ".rs-kpi{background:" + C.surface + ";border:1px solid " + C.border + ";border-radius:6px;padding:10px 12px}",
    ".rs-kpi .l{font-size:12px;color:" + C.text3 + "}",
    ".rs-kpi .v{font-size:20px;font-weight:500;color:#fff;line-height:1.3;white-space:nowrap}",
    ".rs-kpi .s{font-size:12px;color:" + C.text2 + "}",
    ".rs-pair{display:grid;grid-template-columns:1fr 1fr;gap:14px;align-items:start}",
    "@media (max-width:1300px){.rs-pair{grid-template-columns:1fr}}",
    ".rs-pair .rs-box>.h{height:42px}",
    ".rs-pair .rs-box>.h .sp{flex:1}",
    ".rs-pair .in{padding:8px}",
    ".rs-pair img{width:100%;max-height:calc(100vh - 330px);min-height:200px;object-fit:contain;border-radius:4px;background:#fff;cursor:zoom-in;display:block}",
    ".rs-pair .rs-seg button{height:24px;font-size:12px}",
    ".rs-last{margin-top:10px;padding-top:10px;border-top:1px solid " + C.border + ";display:flex;align-items:center;gap:8px;flex-wrap:wrap}",
    ".rs-hist{width:100%;border-collapse:collapse;font-size:13px;margin-top:6px}",
    ".rs-hist td,.rs-hist th{padding:5px 6px;border-bottom:1px solid " + C.border + ";text-align:left;color:" + C.text2 + "}",
    ".rs-hist th{color:" + C.text3 + ";font-weight:400;font-size:12px}",
    ".rs-hist a{color:" + C.blue + ";text-decoration:none}",
    ".rs-msg{font-size:12px;margin:2px 0;color:" + C.text2 + "}",
    ".rs-msg.warn{color:" + C.orange + "}.rs-msg.error{color:" + C.red + "}",
    // floating progress card (scan running while another pendant tab is open)
    "#rawshan-coach{position:fixed;right:16px;bottom:90px;width:min(340px,calc(100vw - 32px));z-index:3001;background:" + C.bg + ";",
    " border:1px solid " + C.border + ";border-radius:6px;box-shadow:0 4px 18px rgba(0,0,0,.45);display:none;overflow:hidden}",
    "#rawshan-coach.open{display:block}",
    "#rawshan-coach .hd{display:flex;align-items:center;gap:8px;height:38px;padding:0 12px;background:" + C.blue + ";color:#fff;font-weight:500}",
    "#rawshan-coach .hd .t{flex:1}",
    "#rawshan-coach .bd{padding:10px 12px}",
    "#rawshan-coach .ft{display:flex;gap:8px;justify-content:flex-end;padding:0 12px 12px}"
  ].join("\n");

  function el(html) { var d = document.createElement("div"); d.innerHTML = html.trim(); return d.firstChild; }

  var root = el('<div id="rawshan-root"></div>');
  var style = document.createElement("style"); style.textContent = css; root.appendChild(style);

  function step(n, id, title, inner, attrs) {
    return '<div class="rs-step" id="' + id + '"' + (attrs || "") + '><div class="h"><span class="n">' + n + '</span><span class="t">' + title +
      '</span><span id="' + id + '-tag"></span></div><div class="in">' + inner + "</div></div>";
  }
  function jb(dir, cls, html) { return '<button class="rs-jb ' + (cls || "") + '" data-jog="' + dir + '">' + html + "</button>"; }

  var page = el(
    '<div id="rawshan-page" class="rs-ui">' +
    ' <div class="rs-top"><span class="t">Rawshan</span>' +
    '  <span class="rs-proc" id="rs-proc" title="Процесс: что робот делает"></span>' +
    '  <span class="rs-tabs"><button data-tab="scan">Сканирование</button>' +
    '   <button data-tab="results" data-wallscan>Результаты<span class="rs-new" id="rs-new">новый</span></button>' +
    '   <button data-tab="wall" data-wallscan>Стена</button>' +
    '   <button data-tab="demo" title="размах и скорость робота: две точки, ход туда-обратно">Демо</button></span>' +
    '  <span class="rs-tag hd" id="rs-conn">—</span>' +
    '  <span class="rs-tag warn" id="rs-battery" style="display:none;background:#fff" title="Windows урезает процессор от батареи">от батареи: скан в ~3 раза медленнее</span>' +
    '  <span class="sp"></span>' +
    '  <button class="rs-b ghost" data-cmd="connect" id="rs-connect">Подключить</button>' +
    '  <button class="rs-b ghost" data-cmd="disconnect" id="rs-disconnect">Отключить</button>' +
    '  <button class="rs-b stop" data-cmd="stop">СТОП</button>' +
    '  <button class="rs-x" id="rs-close" title="Закрыть">&#x2715;</button></div>' +
    ' <div class="rs-body" id="rs-tab-scan">' +
    '  <div class="rs-col">' +
    '   <div class="rs-box"><div class="rs-camwrap"><img class="rs-cam" id="rs-img" alt="">' +
    '    <div class="rs-camdist" id="rs-dist">— см<small>цель 26.0</small></div>' +
    '    <span class="rs-camstate" id="rs-camstate"></span>' +
    '    <div class="rs-camwarn" id="rs-obstacle"></div>' +
    '    <div class="rs-edge" id="rs-edge-right"></div><div class="rs-edge" id="rs-edge-left"></div>' +
    '    <div class="rs-edge" id="rs-edge-up"></div><div class="rs-edge" id="rs-edge-down"></div>' +
    '    <div class="rs-camj5" id="rs-camj5"></div></div>' +
    '    <div class="rs-jog">' +
    '     <div class="rs-cross">' +
    '      <span></span>' + jb("up", "", '<span class="ar">&#9650;</span><span id="jl-up">вверх</span>') + '<span></span>' +
    jb("left", "", '<span class="ar">&#9664;</span><span id="jl-left">влево</span>') +
    '      <button class="rs-jb ctr" disabled id="jl-mode">оси<br>стены</button>' +
    jb("right", "", '<span class="ar">&#9654;</span><span id="jl-right">вправо</span>') +
    '      <span></span>' + jb("down", "", '<span class="ar">&#9660;</span><span id="jl-down">вниз</span>') + '<span></span>' +
    '     </div>' +
    '     <div class="rs-depth">' + jb("toward", "", '<span id="jl-toward">к стене</span>') +
    jb("away", "", '<span id="jl-away">от стены</span>') + '</div>' +
    '    </div>' +
    '    <div class="rs-jogfoot"><span class="rs-muted" id="rs-jognote">Держите кнопку — рука едет; отпустили — стоит.</span>' +
    '     <span class="rs-seg" id="rs-speed"><button data-speed="5">5</button><button data-speed="20">20</button>' +
    '      <button data-speed="50">50 мм/с</button></span></div>' +
    '   </div>' +
    '   <div class="rs-box"><div class="h">Инструмент (QuickLink)</div><div class="in"><div class="rs-row" style="margin:0">' +
    '    <span class="rs-tag info" id="rs-ql-lock">—</span><span class="rs-muted" id="rs-ql-info"></span><span style="flex:1"></span>' +
    '    <button class="rs-b small" data-ql="lock" id="rs-ql-take">Взять</button>' +
    '    <button class="rs-b small" data-ql="unlock" id="rs-ql-drop">Отпустить</button></div>' +
    '    <div class="rs-row" style="margin:8px 0 0"><span class="rs-muted">Гнездо</span><span class="rs-seg" id="rs-tool-slot">' +
    '     <button data-tslot="1">1</button><button data-tslot="2">2</button><button data-tslot="3">3</button></span>' +
    '     <button class="rs-b small" data-tteach="0" id="rs-tool-ta">Запомнить подход</button>' +
    '     <button class="rs-b small" data-tteach="1" id="rs-tool-td">Запомнить стыковку</button></div>' +
    '    <div class="rs-row" style="margin:6px 0 0"><button class="rs-b small primary" data-tool="pick" id="rs-tool-pick">Взять инструмент</button>' +
    '     <button class="rs-b small" data-tool="place" id="rs-tool-place">Вернуть инструмент</button>' +
    '     <button class="rs-b small warn" data-cmd="tool_continue" id="rs-tool-go" style="display:none">Продолжить: вниз в стыковку</button>' +
    '     <span class="rs-muted" id="rs-tool-info"></span></div></div></div>' +
    '   <div class="rs-box"><div class="h">Сообщения · <a href="/rawshan/api/trace.zip" download>Журнал ZIP</a></div><div class="in" id="rs-msgs"></div></div>' +
    '  </div>' +
    '  <div class="rs-col">' +
    step(1, "rs-s1", "Калибровка",
      '<div class="rs-sum" id="rs-cal-sum">—</div>' +
      '<div class="rs-row"><button class="rs-b primary wide" id="rs-auto">Автокалибровка</button>' +
      '<button class="rs-b" data-cmd="load_calibration" id="rs-load">Загрузить сохранённую</button></div>' +
      '<div class="rs-muted" id="rs-auto-note">Поставьте камеру ~26 см перпендикулярно стене. Рука сама сдвинется на 15 мм по каждой оси и вернётся.</div>' +
      '<div id="rs-autoprog"></div>' +
      '<details class="rs-more" id="rs-manual"><summary>Вручную (если автокалибровка не справилась)</summary>' +
      ' <div class="rs-row"><button class="rs-b small" data-cmd="cal_distance_start">К стене</button>' +
      '  <button class="rs-b small" data-cmd="cal_x_start">Влево-вправо</button>' +
      '  <button class="rs-b small" data-cmd="cal_y_start">Вверх-вниз</button></div>' +
      ' <div id="rs-man-live"></div>' +
      ' <div class="rs-row" id="rs-man-act"><button class="rs-b primary" data-cmd="cal_confirm" id="rs-man-ok">Готово</button>' +
      '  <button class="rs-b" data-cmd="cal_cancel">Отмена</button></div>' +
      ' <div class="rs-row"><button class="rs-b small" data-cmd="save_calibration" id="rs-save">Сохранить калибровку</button></div>' +
      '</details>' +
      '<details class="rs-more"><summary>Проверка удержания дистанции</summary>' +
      ' <div class="rs-row"><span class="rs-tag info" id="rs-hold-state">—</span>' +
      '  <button class="rs-b small primary" data-cmd="hold_start" id="rs-hold">Старт</button>' +
      '  <button class="rs-b small" data-cmd="stop">Стоп</button>' +
      '  <button class="rs-b small" data-cmd="reset_fault" id="rs-reset">Сбросить ошибку</button></div>' +
      ' <div class="rs-muted">Рука сама держит 26 см. Без связи со страницей > 3 с рука встаёт.</div>' +
      '</details>', " data-wallscan") +
    step(2, "rs-s2", "Область скана",
      '<div class="rs-muted" style="margin-bottom:8px">Джогом наведите жёлтый крестик на угол области и нажмите кнопку угла. Затем — на противоположный угол.</div>' +
      '<div class="rs-cbtn"><button class="rs-b" data-corner="1" id="rs-c1">Угол 1<small id="rs-c1s">не задан</small></button>' +
      '<button class="rs-b" data-corner="2" id="rs-c2">Угол 2<small id="rs-c2s">не задан</small></button></div>' +
      '<div class="rs-row"><span class="rs-muted">Максимальная область от камеры:</span><span class="rs-seg" id="rs-area-btns">' +
      '<button data-area-dir="1,1" title="камера — левый нижний угол области">&#8599; вверх-вправо</button>' +
      '<button data-area-dir="1,-1" title="камера — левый верхний угол области">&#8600; вниз-вправо</button>' +
      '<button data-area-dir="-1,1" title="камера — правый нижний угол области">&#8598; вверх-влево</button>' +
      '<button data-area-dir="-1,-1" title="камера — правый верхний угол области">&#8601; вниз-влево</button></span></div>' +
      '<div class="rs-muted" style="margin:-4px 0 6px">Камера — в угол, с которого начать; скан пойдёт только в выбранную сторону. Рука при расчёте не двигается.</div>' +
      '<div id="rs-area" style="margin:0 0 8px;font-size:13px"></div>' +
      '<div id="rs-rot" style="margin:4px 0 8px;font-size:13px;display:none"></div>' +
      '<div class="rs-row"><span class="rs-muted">Перекрытие</span><span class="rs-seg" id="rs-overlap">' +
      '<button data-ov="0.65">65%</button><button data-ov="0.5">50%</button></span>' +
      '<span style="flex:1"></span><button class="rs-b small" data-cmd="corners_clear">Сбросить углы</button></div>' +
      '<div class="rs-sum" id="rs-plan">—</div>' +
      '<div id="rs-reach" style="margin:6px 0 8px;font-size:13px"></div>' +
      '<div class="rs-row" id="rs-shift"><span class="rs-muted">Соседний участок — сдвинуть область:</span>' +
      '<span class="rs-seg"><button data-shift="-100,0">&larr; 10 см</button><button data-shift="100,0">10 см &rarr;</button>' +
      '<button data-shift="0,100">&uarr; 10 см</button><button data-shift="0,-100">&darr; 10 см</button></span>' +
      '<span class="rs-muted" id="rs-shift-tot"></span></div>', " data-wallscan") +
    step(3, "rs-s3", "Скан",
      '<div class="rs-row"><button class="rs-b" data-cmd="dry_run" id="rs-dry">Сухой прогон</button>' +
      '<button class="rs-b primary wide" data-cmd="scan" id="rs-scan">Скан</button></div>' +
      '<div class="rs-row" id="rs-guard-row" style="display:none"></div>' +
      '<div class="rs-row" id="rs-resume-row" style="display:none"><button class="rs-b warn wide" data-cmd="scan_resume" id="rs-resume">Продолжить скан</button></div>' +
      '<div id="rs-progress" class="rs-muted">Сухой прогон проезжает точки медленно, без съёмки — для проверки маршрута.</div>' +
      '<div id="rs-last"></div>', " data-wallscan") +
    '   <div class="rs-step" id="rs-obj-card" style="display:none"><div class="h"><span class="n">1</span>' +
    '    <span class="t">Скан детали</span><span id="rs-obj-tag"></span></div><div class="in">' +
    '    <div class="rs-muted" style="margin-bottom:8px">Калибровка стены здесь не нужна — камера на руке уже откалибрована (hand-eye). ' +
    '     Один раз: камеру вниз над пустым местом стола (джог Z−: пока стол не виден, рука ползёт медленно, увидев — встаёт в 17 см), ' +
    '     ~26 см над столом — «Запомнить стол». Потом деталь на это место, стол вокруг пустой, — «Скан детали»: робот сам найдёт ' +
    '     деталь и обойдёт её сверху и с боков; корпус камеры и запястье держатся от стола не ближе 10 см. Вокруг детали — ' +
    '     не меньше 25–30 см стола: у края камера сбоку деталь почти не видит.</div>' +
    '    <div class="rs-row"><span class="rs-tag info" id="rs-obj-table">—</span><span style="flex:1"></span>' +
    '     <button class="rs-b small" data-cmd="object_table" id="rs-obj-tbtn">Запомнить стол</button></div>' +
    '    <div class="rs-row"><button class="rs-b primary wide" data-cmd="object_scan" id="rs-obj-go">Скан детали</button></div>' +
    '    <div id="rs-obj-prog" class="rs-muted"></div><div id="rs-obj-last"></div>' +
    '    <div id="rs-obj-3d" style="display:none;margin-top:8px"><div class="rs-row" style="margin:0 0 6px">' +
    '     <b id="rs-obj-3d-t">3D-модель</b><span style="flex:1"></span>' +
    '     <button class="rs-b small" data-obj3d-reset>Вид</button><button class="rs-b small" data-obj3d-close>Закрыть</button></div>' +
    '     <div id="rs-obj-3d-view" style="border-radius:4px;overflow:hidden;background:#fff"></div>' +
    '     <div class="rs-muted" style="margin-top:4px">Мышь: левая — вращать, колесо — зум, правая — сдвиг. Цвет — высота над столом.</div></div>' +
    '    <div id="rs-obj-hist"></div></div></div>' +
    '   <div class="rs-step" id="rs-paint-card" style="display:none"><div class="h"><span class="n">2</span>' +
    '    <span class="t">Покраска — траектория и запуск</span><span id="rs-paint-tag"></span></div><div class="in">' +
    '    <div id="rs-p-simulator" style="display:none;margin-bottom:12px"><a class="rs-b primary" target="_blank" rel="noopener" id="rs-p-preview" style="display:inline-block;text-decoration:none">Покраска 3D · автоподбор и карта слоя ↗</a></div>' +
    '    <div class="rs-row" style="margin-top:0"><span class="rs-muted">Дистанция</span><input class="rs-inp" id="rs-p-standoff" type="number" min="80" max="400" style="width:64px">' +
    '     <span class="rs-muted">факел</span><input class="rs-inp" id="rs-p-fan" type="number" min="30" max="500" style="width:64px">' +
    '     <span class="rs-muted">перекр. %</span><input class="rs-inp" id="rs-p-ov" type="number" min="0" max="90" style="width:52px">' +
    '     <span class="rs-muted">мм/с</span><input class="rs-inp" id="rs-p-speed" type="number" min="20" max="800" style="width:64px">' +
    '     <button class="rs-b small" id="rs-p-set">Задать</button></div>' +
    '    <div class="rs-muted" id="rs-p-film"></div>' +
    '    <div class="rs-row"><span class="rs-muted">скан</span><select class="rs-inp" id="rs-p-scan" style="width:auto"></select>' +
    '     <button class="rs-b primary" id="rs-p-plan" title="по выбранному скану детали (сетка mesh.ply, иначе облако model.ply)">Траектория</button>' +
    '     <span class="rs-muted" id="rs-p-plansum"></span></div>' +
    '    <div id="rs-p-quality" style="margin-bottom:6px"></div>' +
    '    <div class="rs-row"><button class="rs-b warn" id="rs-p-check" title="весь путь через кинематику контроллера. Рука не двигается">Проверить</button>' +
    '     <span class="rs-muted">отступ</span><input class="rs-inp" id="rs-p-away" type="number" min="0" max="200" value="50" style="width:56px"><span class="rs-muted">мм</span>' +
    '     <button class="rs-b" id="rs-p-air" title="тот же путь дальше от детали на отступ, клапан закрыт">Прогон в воздухе</button></div>' +
    '    <div id="rs-p-cres" style="font-size:13px"></div>' +
    '    <div class="rs-row"><button class="rs-b primary" id="rs-p-start" title="сначала камера сверит деталь со сканом">Покрасить</button>' +
    '     <button class="rs-b small" id="rs-p-resume" style="display:none" title="с начала полосы, на которой остановились">Продолжить с полосы</button>' +
    '     <button class="rs-b small" data-cmd="paint_pause" id="rs-p-pause" style="display:none">Пауза</button>' +
    '     <button class="rs-b small warn" data-cmd="paint_continue" id="rs-p-cont" style="display:none">Продолжить</button>' +
    '     <span class="rs-muted" id="rs-p-why"></span></div>' +
    '    <div id="rs-p-run"></div>' +
    '    <details class="rs-more"><summary>Пистолет на фланце и клапан</summary>' +
    '     <div class="rs-row"><span class="rs-muted">сопло X Y Z, мм</span><input class="rs-inp" id="rs-p-gx" type="number" style="width:60px">' +
    '      <input class="rs-inp" id="rs-p-gy" type="number" style="width:60px"><input class="rs-inp" id="rs-p-gz" type="number" style="width:60px"></div>' +
    '     <div class="rs-row"><span class="rs-muted">клапан: открыть за</span><input class="rs-inp" id="rs-p-lo" type="number" min="0" max="200" style="width:52px">' +
    '      <span class="rs-muted">закрыть за</span><input class="rs-inp" id="rs-p-lc" type="number" min="0" max="200" style="width:52px"><span class="rs-muted">мм</span>' +
    '      <select class="rs-inp" id="rs-p-mode" style="width:auto"><option value="pose">станция по позе</option><option value="target">контроллер (SetIOBeforeTarget)</option></select>' +
    '      <button class="rs-b small" id="rs-p-gset">Задать</button></div>' +
    '     <div class="rs-muted">Крепление пистолета не измерено: по умолчанию сопло 200 мм по оси фланца, распыл вдоль неё. Клапан — DO бокса из calib/tool_io.json (по умолчанию DO1).</div>' +
    '    </details></div></div>' +
    '   <div class="rs-step" id="rs-mill-card" style="display:none"><div class="h"><span class="n">1</span>' +
    '    <span class="t">Фрезеровка — программа G-code</span><span id="rs-mill-tag"></span></div><div class="in">' +
    '    <div class="rs-row" style="margin-top:0"><span class="rs-muted">Режим</span><span class="rs-seg">' +
    '     <button class="on">3-осевой</button><button disabled title="этап 2">5-осевой</button>' +
    '     <button disabled title="этап 3">5-осевой + скан</button></span></div>' +
    '    <div class="rs-row"><label class="rs-b primary" for="rs-mill-file">Открыть G-code…</label>' +
    '     <input type="file" id="rs-mill-file" accept=".nc,.gcode,.ngc,.tap,.cnc,.txt" style="display:none">' +
    '     <select class="rs-inp" id="rs-mill-list"><option value="">— загруженные ранее —</option></select></div>' +
    '    <div id="rs-mill-sum" class="rs-muted">Программа из CAM (.nc / .gcode): постпроцессор Grbl / generic, мм, G0 G1 G2 G3. ' +
    '     Ноль программы — угол детали сверху, Z вверх из материала.</div>' +
    '    <div id="rs-mill-view" style="margin-top:8px"></div>' +
    '    <div class="rs-row" id="rs-mill-ctl" style="display:none"><label class="rs-chk"><input type="checkbox" id="rs-mill-rap" checked> холостые ходы</label>' +
    '     <span class="rs-muted">строка</span><input class="rs-inp" id="rs-mill-ln" type="number" min="1" style="flex:0 0 90px;min-width:0">' +
    '     <button class="rs-b small" id="rs-mill-reset">Вид</button></div>' +
    '    <div id="rs-mill-probs" style="max-height:170px;overflow:auto;font-size:12px"></div>' +
    '    <details class="rs-more" id="rs-mill-ucsbox" open><summary>UCS детали — система координат по трём точкам</summary>' +
    '     <div class="rs-row"><span class="rs-muted">Длина инструмента</span>' +
    '      <input class="rs-inp" id="rs-mill-len" type="number" min="0" max="400" step="0.1" style="flex:0 0 90px;min-width:0">' +
    '      <span class="rs-muted">мм от фланца</span><button class="rs-b small" id="rs-mill-lenset">Задать</button>' +
    '      <span class="rs-muted" id="rs-mill-lencur"></span></div>' +
    '     <div class="rs-muted" style="margin:4px 0">Подведите кончик инструмента джогом к точке и нажмите её кнопку. ' +
    '      1 — угол детали (начало), 2 — вдоль края (это +X), 3 — по другому краю или в стороне (+Y). Точки — в 10–30 см друг от друга.</div>' +
    '     <div class="rs-cbtn" style="margin-bottom:6px"><button class="rs-b" data-mpt="1">Точка 1<small id="rs-mpt1">не задана</small></button>' +
    '      <button class="rs-b" data-mpt="2">Точка 2<small id="rs-mpt2">не задана</small></button>' +
    '      <button class="rs-b" data-mpt="3">Точка 3<small id="rs-mpt3">не задана</small></button></div>' +
    '     <div class="rs-row"><button class="rs-b primary" data-cmd="mill_ucs_compute" id="rs-mill-calc">Посчитать UCS</button>' +
    '      <span id="rs-mill-ucs" class="rs-muted">UCS не задан</span></div>' +
    '     <div class="rs-row"><span class="rs-muted">Сейчас в UCS:</span><b id="rs-mill-live" style="color:#fff">—</b>' +
    '      <span class="rs-muted" id="rs-mill-liveh"></span></div>' +
    '     <div class="rs-row"><span class="rs-muted">Ноль программы:</span><span id="rs-mill-zero">—</span><span style="flex:1"></span>' +
    '      <button class="rs-b small" data-cmd="mill_zero_here" id="rs-mill-zh" title="кончик инструмента сейчас = X0 Y0 Z0 программы">Ноль здесь</button>' +
    '      <button class="rs-b small" data-cmd="mill_zero_reset" id="rs-mill-zr">Ноль = точка 1</button></div>' +
    '     <div class="rs-row"><input class="rs-inp" id="rs-mill-uname" placeholder="Имя, напр. «Стол 1»" maxlength="40">' +
    '      <button class="rs-b small" id="rs-mill-usave">Сохранить UCS</button></div>' +
    '     <div class="rs-row"><select class="rs-inp" id="rs-mill-ulist"><option value="">— сохранённые UCS —</option></select>' +
    '      <button class="rs-b small" id="rs-mill-uload">Загрузить</button><button class="rs-b small" id="rs-mill-udel">Удалить</button></div>' +
    '    </details>' +
    '    <div class="rs-row" style="margin-top:10px"><button class="rs-b warn" data-cmd="mill_check" id="rs-mill-check" ' +
    '      title="вся траектория через кинематику контроллера: сингулярности, недосягаемость, пределы суставов. Рука не двигается">Проверить</button>' +
    '     <button class="rs-b small" data-cmd="mill_check_cancel" id="rs-mill-ccancel" style="display:none">Остановить</button>' +
    '     <span class="rs-muted" id="rs-mill-cwhy"></span></div>' +
    '    <div id="rs-mill-cres" style="font-size:13px"></div>' +
    '    <div class="rs-row" style="margin-top:10px"><button class="rs-b" id="rs-mill-air" ' +
    '      title="та же траектория, поднятая над деталью: шпиндель выключен, проверка движения">Прогон в воздухе</button>' +
    '     <span class="rs-muted">выше на</span><input class="rs-inp" id="rs-mill-lift" type="number" min="1" step="1" value="10" style="width:64px"><span class="rs-muted">мм</span>' +
    '     <button class="rs-b primary" id="rs-mill-start" title="резка по программе: перед M3 рука остановится и попросит включить шпиндель">Старт</button>' +
    '     <button class="rs-b warn" id="rs-mill-pause" style="display:none">Пауза</button>' +
    '     <button class="rs-b primary" data-cmd="mill_continue" id="rs-mill-cont" style="display:none">Продолжить</button>' +
    '     <span class="rs-muted" id="rs-mill-rwhy"></span></div>' +
    '    <div class="rs-row"><span class="rs-muted">Скорость</span><input type="range" id="rs-mill-spd" min="1" max="100" value="30" style="flex:1">' +
    '     <b id="rs-mill-spdv">30%</b></div>' +
    '    <div id="rs-mill-run" style="font-size:13px"></div></div></div>' +
    '   <div class="rs-step" id="rs-proc-card" style="display:none"><div class="h"><span class="n">2</span>' +
    '    <span class="t" id="rs-proc-title">Процесс</span><span class="rs-tag info">в разработке</span></div>' +
    '    <div class="in" id="rs-proc-in"></div></div>' +
    '   <div class="rs-step" id="rs-demo"><div class="h"><span class="n">&#9654;</span>' +
    '    <span class="t">Демо: размах и скорость</span><span id="rs-demo-tag"></span></div><div class="in">' +
    '    <div class="rs-muted">Подведите руку джогом слева (или с пульта) в первую точку — «Точка A», потом во вторую — «Точка B». ' +
    '     Чем дальше точки и чем сильнее разворот руки между ними, тем нагляднее. Ход — по суставам (MoveJ): самый быстрый, кончик идёт дугой.</div>' +
    '    <div class="rs-cbtn" style="margin:8px 0"><button class="rs-b" data-demo-pt="1">Точка A<small id="rs-demo-a">не задана</small></button>' +
    '     <button class="rs-b" data-demo-pt="2">Точка B<small id="rs-demo-b">не задана</small></button></div>' +
    '    <div class="rs-row"><button class="rs-b small" data-demo-go="1" id="rs-demo-goa">&rarr; к A</button>' +
    '     <button class="rs-b small" data-demo-go="2" id="rs-demo-gob">&rarr; к B</button><span class="rs-muted" id="rs-demo-geo"></span></div>' +
    '    <table class="rs-demo-lim">' +
    '     <tr><td>Скорость суставов</td><td style="width:45%"><input type="range" id="rs-demo-spd"></td><td><b id="rs-demo-spdv"></b> °/с</td></tr>' +
    '     <tr><td>Ускорение</td><td><input type="range" id="rs-demo-acc"></td><td><b id="rs-demo-accv"></b> °/с²</td></tr>' +
    '     <tr><td>Ходов туда-обратно</td><td><input class="rs-inp" id="rs-demo-cyc" type="number" min="1" max="50" step="1" style="width:70px;flex:none"></td><td></td></tr>' +
    '    </table>' +
    '    <div class="rs-row"><button class="rs-b primary wide" id="rs-demo-start">&#9654; Старт демо</button>' +
    '     <button class="rs-b danger" data-cmd="demo_stop" id="rs-demo-stop">&#9632; Стоп</button></div>' +
    '    <div class="rs-muted">Ползунок скорости контроллера (override) тоже действует. Ускорение больше предела контроллера — ошибка 40083.</div>' +
    '    <div id="rs-demo-run" style="margin-top:8px"></div><div id="rs-demo-last"></div></div></div>' +
    '  </div>' +
    ' </div>' +
    ' <div class="rs-res" id="rs-tab-results">' +
    '  <div class="rs-box rs-runs"><div class="h">Сканы</div><div class="in" id="rs-history"><span class="rs-muted">—</span></div></div>' +
    '  <div class="rs-result" id="rs-result"><div class="rs-box"><div class="in rs-muted">Сканов ещё не было.</div></div></div>' +
    ' </div>' +
    ' <div class="rs-res rs-wallres" id="rs-tab-wall">' +
    '  <div class="rs-col">' +
    '   <div class="rs-box rs-runs"><div class="h">Стены</div><div class="in" id="rs-walls"><span class="rs-muted">—</span></div></div>' +
    '   <div class="rs-box"><div class="in"><div class="rs-row" style="margin:0">' +
    '    <input class="rs-inp" id="rs-wname" placeholder="Название, напр. «Кухня, левая»" maxlength="60">' +
    '    <button class="rs-b primary" id="rs-wcreate">Новая стена</button></div></div></div>' +
    '  </div>' +
    '  <div class="rs-result" id="rs-wall"></div>' +
    ' </div>' +
    '</div>');

  var coach = el(
    '<div id="rawshan-coach" class="rs-ui"><div class="hd"><span class="t" id="rc-title">Скан</span></div>' +
    ' <div class="bd" id="rc-body"></div><div class="ft" id="rc-foot"></div></div>');
  root.appendChild(page);
  root.appendChild(coach);

  function $(id) { return root.querySelector("#" + id); }

  // --- pendant DOM: our tile, trimmed tab row ------------------------------------------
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
    t.classList.add("rs-tile");
    Array.prototype.slice.call(t.classList).forEach(function (c) { if (/active|current|select/i.test(c)) t.classList.remove(c); });
    t.removeAttribute("href"); t.removeAttribute("id"); t.style.display = "";
    t.querySelectorAll("[href]").forEach(function (a) { a.removeAttribute("href"); });
    var lab = leafWithText(t, ANCHOR_TAB_LABELS);
    if (lab) lab.textContent = "Rawshan";
    t.title = "Rawshan: калибровка и скан стены";
    if (getComputedStyle(ref).position === "static") t.style.position = "relative";
    t.appendChild(el('<span class="rs-dot"></span>'));
    t.addEventListener("click", function (e) { e.preventDefault(); e.stopPropagation(); setOpen(true); }, true);
    return t;
  }
  function swapIcon(t) {
    if (t.__rsIcon) return;
    var icon = el(ICON), done = false;
    var imgs = t.querySelectorAll("img,svg:not(.rs-icon)");
    if (imgs.length) { imgs[0].parentNode.replaceChild(icon, imgs[0]); done = true; }
    var all = t.querySelectorAll("*");
    for (var i = 0; i < all.length; i++) {
      var e = all[i];
      if (e.classList.contains("rs-dot") || e === icon || icon.contains(e)) continue;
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
    t.__rsIcon = true;
  }
  function tidyNav() {
    if (!tileRow) return;
    var kids = tileRow.children;
    for (var i = 0; i < kids.length; i++) {
      var k = kids[i];
      if (k === tile) continue;
      // first tile = robot state ("Готовность"); its caption may change, so keep it by position
      var keep = i === 0 || KEEP_TAB_LABELS.indexOf((k.textContent || "").trim()) >= 0;
      if (!keep && k.style.display !== "none") k.style.display = "none";
    }
    var extra = findTile(HIDE_EXTRA_LABELS);
    if (extra && extra.style.display !== "none") extra.style.display = "none";
  }
  function placeTile() {
    if (document.body && document.body.dataset.station) {
      if (!autoOpened) {
        autoOpened = true;
        page.style.top = "0";
        page.querySelector(".rs-top .t").textContent = document.body.dataset.station;
        setOpen(true);
      }
      return;
    }
    var nav = navBar();
    if (!nav) {
      if (tile && tile.parentNode) tile.parentNode.removeChild(tile);
      tile = null; tileRow = null;
      if (open) setOpen(false);
      showCoach(false);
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
  new MutationObserver(function () {
    if (placeQueued) return;
    placeQueued = true;
    requestAnimationFrame(function () { placeQueued = false; placeTile(); });
  }).observe(document.documentElement, { childList: true, subtree: true });
  window.addEventListener("resize", placeTile);
  document.addEventListener("click", function (e) {   // their tab clicked -> leave our page
    if (!open || !tileRow) return;
    if (tileRow.contains(e.target) && !(tile && tile.contains(e.target))) setOpen(false);
  }, true);
  function dimTheirActive(on) {
    if (!tileRow) return;
    var kids = tileRow.children;
    for (var i = 0; i < kids.length; i++) {
      var k = kids[i];
      if (k === tile) continue;
      if (!on) { k.classList.remove("rs-dimmed"); continue; }
      if (/rgb\(\s*55,\s*144,\s*252/.test(getComputedStyle(k).backgroundColor)) k.classList.add("rs-dimmed");
    }
  }

  // --- open / close / commands ---------------------------------------------------------------
  function setOpen(v) {
    open = v;
    page.classList.toggle("open", v);
    dimTheirActive(v);
    var img = $("rs-img");
    if (v) { img.src = API + "/stream.mjpg?t=" + Date.now(); loadRuns(); showCoach(false); } else { img.removeAttribute("src"); stopJog(); }
    renderTile();
    poll();
  }
  function showCoach(v) { coachOn = v; coach.classList.toggle("open", v); }
  function setTab(t) {
    tab = t === "results" || t === "wall" || t === "demo" ? t : "scan";
    page.classList.toggle("tab-demo", tab === "demo");
    page.classList.toggle("tab-results", tab === "results");
    page.classList.toggle("tab-wall", tab === "wall");
    page.querySelectorAll("[data-tab]").forEach(function (b) {
      if (b.parentNode.className === "rs-tabs") b.classList.toggle("on", b.getAttribute("data-tab") === tab);
    });
    if (tab === "results") { newResult = false; loadRuns(); }
    if (tab === "wall") { loadRuns(); loadWalls(); }
    if (mapMode === "3d" && tab !== "scan" && tab !== "demo") showMap(tab === "wall" ? "rs-wmap" : "rs-map");   // the 3D view lives in one tab at a time
    $("rs-new").classList.toggle("on", newResult);
  }

  // --- wall tab: several scans merged into one wall ------------------------------------------
  var walls = [], curWall = null, wallDir = "right", wallBusy = false, wallFillKey = "";
  try { curWall = localStorage.getItem("rawshan.wall") || null; } catch (e) {}
  function api(method, path, body) {
    var opt = { method: method, cache: "no-store" };
    if (body) { opt.headers = { "Content-Type": "application/json" }; opt.body = JSON.stringify(body); }
    return fetch(API + path, opt).then(function (r) { return r.json(); });
  }
  function esc(s) { return String(s == null ? "" : s).replace(/[&<>"]/g, function (c) { return { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]; }); }
  function kpiBox(id, label, value, sub) {
    return '<div class="rs-kpi"' + (id ? ' id="' + id + '"' : "") + '><div class="l">' + label + '</div><div class="v">' + value +
      '</div><div class="s">' + (sub || "&nbsp;") + "</div></div>";
  }
  function loadWalls() {
    api("GET", "/walls").then(function (list) {
      walls = list || [];
      if (curWall && !walls.some(function (w) { return w.id === curWall; })) curWall = null;
      if (!curWall && walls.length) curWall = walls[0].id;
      renderWalls(); renderWall();
    })["catch"](function () {});
  }
  function curWallObj() { for (var i = 0; i < walls.length; i++) if (walls[i].id === curWall) return walls[i]; return null; }
  function renderWalls() {
    var box = $("rs-walls");
    if (!walls.length) { box.innerHTML = '<span class="rs-muted" style="padding:6px">Стен пока нет — создайте ниже.</span>'; return; }
    box.innerHTML = walls.map(function (w) {
      var r = w.result;
      return '<button class="rs-run' + (w.id === curWall ? " on" : "") + '" data-wall="' + w.id + '"><b>' + esc(w.name) + "</b><br>" +
        w.patches.length + " уч. · станций " + (w.stations || 1) + (r ? "<br>" + (r.size_mm[0] / 10).toFixed(0) + "×" + (r.size_mm[1] / 10).toFixed(0) + " см" : "") +
        "</button>";
    }).join("");
  }
  function placedTag(p) {
    if (p.placed_by === "first") return '<span class="rs-tag info">основа</span>';
    if (p.placed_by === "poses") return '<span class="rs-tag ok">по позам руки</span>';
    if (p.placed_by === "robot") {
      var ri = p.info || {};
      return '<span class="rs-tag ok">по роботу (калибровка руки)</span>' +
        (ri.robot_vs_wall_mm != null ? ' <span class="rs-muted">стена поправила на ' + ri.robot_vs_wall_mm + " мм" +
          (ri.overlap_rms_mm != null ? ", шов " + ri.overlap_rms_mm.toFixed(2) + " мм" : "") + "</span>" : "") +
        (ri.note ? ' <span class="rs-muted">' + esc(ri.note) + "</span>" : "");
    }
    var lead = p.placed_by === "poses+wall" ? "позы + стена" : "по стене";
    var inf = p.info || {}, weak = inf.score < 0.3 || (inf.second && inf.second / inf.score > 0.85);
    return '<span class="rs-tag ' + (weak ? "warn" : "ok") + '">' + lead + ' · ' + (inf.score != null ? inf.score.toFixed(2) : "?") + "</span>" +
      (weak ? ' <span class="rs-muted">ненадёжно: мало перекрытия или стена без рельефа</span>' : "") +
      (inf.overlap_rms_mm != null ? ' <span class="rs-muted">шов ' + inf.overlap_rms_mm.toFixed(2) + " мм</span>" : "");
  }
  function renderWall() {
    var box = $("rs-wall"), w = curWallObj();
    if (!w) {
      box.innerHTML = '<div class="rs-box"><div class="in"><b style="color:#fff">Стена из нескольких сканов</b>' +
        '<div class="rs-muted" style="margin-top:6px">Для стены больше, чем рука достаёт с одного места. Снимите участок, добавьте его в стену, ' +
        "снимите соседний (с перекрытием ≥ 10 см) и добавьте его. Пока робот стоит на месте, участки ставятся по позам руки; " +
        "после перестановки робота — по рельефу самой стены.</div></div></div>";
      return;
    }
    try { localStorage.setItem("rawshan.wall", w.id); } catch (e) {}
    var used = {}; w.patches.forEach(function (p) { used[p.run] = 1; });
    var cand = runs.filter(function (r) { return r.heightmap && !used[r.run]; });
    var r = w.result;
    var rows = w.patches.map(function (p, i) {
      return '<tr class="rs-patch"><td>' + (i + 1) + "</td><td>" + runDate(p.run) + "</td><td>ст. " + p.station + "</td><td>" + placedTag(p) +
        (p.info && p.info.note ? '<div class="rs-muted">' + esc(p.info.note) + "</div>" : "") + "</td><td>" +
        (i > 0 || w.patches.length === 1 ? '<button class="rs-x2" data-wremove="' + i + '" title="Убрать из стены">&#x2715;</button>' : "") + "</td></tr>";
    }).join("");
    var nb = w.patches.map(function (p, i) { return '<option value="' + i + '"' + (i === w.patches.length - 1 ? " selected" : "") + ">участка " + (i + 1) + " (" + runDate(p.run) + ")</option>"; }).join("");
    box.innerHTML =
      '<div class="rs-rhead"><span class="d">' + esc(w.name) + '</span><span class="rs-muted">' + w.patches.length + " участков · станций " + (w.stations || 1) + "</span>" +
      '<span style="flex:1"></span>' + (r ? '<a class="rs-b small" data-report="wall=' + encodeURIComponent(w.id) + '" href="#">Отчёт PDF</a>' : "") + "</div>" +
      '<div class="rs-box"><div class="h">Участки</div><div class="in">' +
      (rows ? '<table class="rs-hist">' + rows + "</table>" : '<div class="rs-muted">Пока пусто. Добавьте первый скан — он станет основой стены.</div>') +
      '<div class="rs-row" style="margin-top:12px"><select class="rs-inp" id="rs-wrun">' +
      (cand.length ? cand.map(function (c) { return '<option value="' + c.run + '">' + runDate(c.run) + (c.grid ? " · " + c.grid : "") + "</option>"; }).join("") :
        "<option value=''>нет новых сканов</option>") + "</select>" +
      '<button class="rs-b primary" id="rs-wadd"' + (cand.length && !wallBusy ? "" : " disabled") + ">" + (wallBusy ? "Склеиваю…" : "Добавить участок") + "</button></div>" +
      (w.patches.length ? '<label class="rs-chk"><input type="checkbox" id="rs-wmoved"> Робота передвигали после прошлого участка</label>' +
        '<div class="rs-row" id="rs-wwhere" style="display:none"><span class="rs-muted">Новый участок</span><span class="rs-seg">' +
        ["left", "right", "up", "down"].map(function (d) {
          return '<button data-wdir="' + d + '"' + (d === wallDir ? ' class="on"' : "") + ">" + { left: "&larr; слева", right: "справа &rarr;", up: "&uarr; сверху", down: "&darr; снизу" }[d] + "</button>";
        }).join("") + '</span><span class="rs-muted">от</span><select class="rs-inp" id="rs-wnb" style="flex:0 1 220px">' + nb + "</select></div>" : "") +
      '<div class="rs-muted" id="rs-wstatus"></div></div></div>' +
      (r ? '<div class="rs-kpis">' +
        kpiBox("rs-wk-relief", "Неровность стены", r.p05_mm + " … +" + r.p95_mm + " мм", "90% поверхности · std " + r.std_mm + " мм") +
        kpiBox("rs-wk-layer", "Слой штукатурки", "…", "") + kpiBox("rs-wk-mat", "Материал", "…", "") +
        kpiBox("rs-wk-area", "Размер", (r.size_mm[0] / 10).toFixed(0) + "×" + (r.size_mm[1] / 10).toFixed(0) + " см", "") + "</div>" +
        '<div class="rs-pair"><div class="rs-box"><div class="h">Карта высот стены<span class="sp"></span>' + mapModeSeg() + '</div>' +
        '<div class="in" id="rs-wmap" data-src="wall=' + encodeURIComponent(w.id) + '" data-shape="' + r.heightmap + "?v=" +
        encodeURIComponent(r.updated) + '"></div></div>' +
        '<div class="rs-box"><div class="h">План штукатурки<span class="sp"></span><span style="font-weight:400;opacity:.85">мин. слой</span><span class="rs-seg">' +
        [2, 5, 10].map(function (l) { return '<button data-wlayer="' + l + '"' + (l === fillLayer ? ' class="on"' : "") + ">" + l + (l === 10 ? " мм" : "") + "</button>"; }).join("") +
        '</span>' + plumbSeg() + '</div><div class="in" id="rs-wfill"><div class="rs-muted" style="padding:20px">Считаю…</div></div></div></div>' +
        trajBox("rs-wtraj", "wall=" + encodeURIComponent(w.id)) : "");
    var mv = $("rs-wmoved");
    if (mv) mv.addEventListener("change", function () { $("rs-wwhere").style.display = mv.checked ? "" : "none"; });
    wallFillKey = "";
    if (r) { loadWallFill(); showMap("rs-wmap"); loadTraj("rs-wtraj"); }
  }
  function setWKpi(id, v, s) { var k = $(id); if (k) { k.querySelector(".v").innerHTML = v; k.querySelector(".s").innerHTML = s || "&nbsp;"; } }
  function loadWallFill() {
    var w = curWallObj();
    if (!w || !w.result || !$("rs-wfill")) return;
    var key = w.id + "/" + w.result.updated + "/" + fillLayer + "/" + fillPlumb;
    if (key === wallFillKey) return;
    wallFillKey = key;
    page.querySelectorAll("[data-wlayer]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-wlayer") === fillLayer); });
    api("GET", "/walls/" + w.id + "/fill?layer=" + fillLayer + "&plumb=" + fillPlumb).then(function (f) {
      if (wallFillKey !== key || !$("rs-wfill")) return;
      if (f.error) { $("rs-wfill").innerHTML = '<div class="rs-err" style="padding:20px">' + esc(f.error) + "</div>"; return; }
      setWKpi("rs-wk-layer", f.t_min_mm + " … " + f.t_max_mm + " мм", "в среднем " + f.t_mean_mm + " мм");
      setWKpi("rs-wk-mat", f.litres + " л ≈ " + f.kg + " кг", f.kg_per_m2 + " кг/м² на " + f.area_m2 + " м²");
      if (f.h_p05_mm != null) setWKpi("rs-wk-relief", f.h_p05_mm + " … +" + f.h_p95_mm + " мм", "90% поверхности · std " + f.h_std_mm + " мм" +
        (f.not_wall_cm2 > 0 ? " · без краёв (" + f.not_wall_cm2 + " см² не стена)" : ""));
      $("rs-wfill").innerHTML = '<a href="' + f.png_url + '" target="_blank" rel="noopener"><img src="' + f.png_url + "?v=" + encodeURIComponent(key) + '" alt=""></a>';
    })["catch"](function () { wallFillKey = ""; });
  }
  function wallAction(promise, doneText) {
    wallBusy = true; renderWall();
    var st = $("rs-wstatus"); if (st) st.textContent = "Склеиваю участки… (10–30 с)";
    promise.then(function (res) {
      wallBusy = false;
      if (res && res.error) { loadWalls(); setTimeout(function () { var s = $("rs-wstatus"); if (s) s.innerHTML = '<span class="rs-err">' + esc(res.error) + "</span>"; }, 300); return; }
      loadWalls();
      setTimeout(function () { var s = $("rs-wstatus"); if (s) s.textContent = doneText; }, 300);
    })["catch"](function () { wallBusy = false; loadWalls(); });
  }
  root.addEventListener("click", function (e) {
    var wb = e.target.closest("[data-wall]");
    if (wb) { curWall = wb.getAttribute("data-wall"); renderWalls(); renderWall(); }
    var wd = e.target.closest("[data-wdir]");
    if (wd) { wallDir = wd.getAttribute("data-wdir"); page.querySelectorAll("[data-wdir]").forEach(function (b) { b.classList.toggle("on", b === wd); }); }
    var wl = e.target.closest("[data-wlayer]");
    if (wl) { fillLayer = +wl.getAttribute("data-wlayer"); try { localStorage.setItem("rawshan.fill.layer", fillLayer); } catch (x) {} loadWallFill(); loadTraj("rs-wtraj"); if (mapMode === "3d") showMap("rs-wmap"); }
    if (e.target.closest("#rs-wcreate")) {
      api("POST", "/walls", { name: $("rs-wname").value }).then(function (w) { curWall = w.id; $("rs-wname").value = ""; loadWalls(); });
    }
    var add = e.target.closest("#rs-wadd");
    if (add && !add.disabled && curWall) {
      var mv = $("rs-wmoved");
      var body = { run: $("rs-wrun").value, moved: !!(mv && mv.checked), neighbor: $("rs-wnb") ? +$("rs-wnb").value : -1, dir: wallDir };
      if (body.run) wallAction(api("POST", "/walls/" + curWall + "/add", body), "Участок добавлен.");
    }
    var rm = e.target.closest("[data-wremove]");
    if (rm && curWall && !wallBusy && window.confirm("Убрать участок " + (+rm.getAttribute("data-wremove") + 1) + " из стены?")) {
      wallAction(api("POST", "/walls/" + curWall + "/remove", { index: +rm.getAttribute("data-wremove") }), "Участок убран.");
    }
  });

  function send(cmd, args, quiet) {
    var opt = { method: "POST" };
    if (args) { opt.headers = { "Content-Type": "application/json" }; opt.body = JSON.stringify(args); }
    return fetch(API + "/cmd/" + cmd, opt).then(function () { if (!quiet) poll(); })["catch"](function () {});
  }

  // process switch (service: select_process) -- the station refuses while the arm is busy
  root.addEventListener("click", function (e) {
    var pp = e.target.closest("[data-proc-pick]");
    if (pp && !pp.disabled && !pp.classList.contains("on")) send("select_process", { process: pp.getAttribute("data-proc-pick") });
  });

  // tool pick-up / return at a taught slot (service: tools)
  var toolSlot = 1;
  var TOOL_ASK = {
    pick: "Взять инструмент из гнезда {n}?\nРука поедет к точке подхода, медленно опустится в стыковку и закроет замок. Путь свободен?",
    place: "Вернуть инструмент в гнездо {n}?\nРука поедет к гнезду, медленно опустится, откроет замок и отъедет. Место свободно?" };
  root.addEventListener("click", function (e) {
    var ts = e.target.closest("[data-tslot]");
    if (ts) { toolSlot = +ts.getAttribute("data-tslot"); render(); return; }
    var tt = e.target.closest("[data-tteach]");
    if (tt && !tt.disabled) { send("tool_teach", { slot: toolSlot, which: +tt.getAttribute("data-tteach") }); return; }
    var to = e.target.closest("[data-tool]");
    if (to && !to.disabled) {
      var op = to.getAttribute("data-tool");
      if (window.confirm(TOOL_ASK[op].replace("{n}", toolSlot))) send(op === "pick" ? "tool_pick" : "tool_place", { slot: toolSlot });
    }
  });
  function renderTools(s, busy) {
    var tl = s.tools, sl = tl ? tl.filter(function (t) { return t.n === toolSlot; })[0] : null, q = s.quicklink;
    page.querySelectorAll("[data-tslot]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-tslot") === toolSlot); });
    var off = !ready_(s) || busy || !!s.scan;
    $("rs-tool-ta").disabled = $("rs-tool-td").disabled = off;
    $("rs-tool-ta").classList.toggle("success", !!(sl && sl.approach));
    $("rs-tool-td").classList.toggle("success", !!(sl && sl.dock));
    var usable = sl && !sl.problem, locked = !!(q && !q.error && q.locked);
    var far = !!(usable && sl.start);                  // the arm is too far from / below the approach point
    $("rs-tool-pick").disabled = off || !usable || locked || far;
    $("rs-tool-place").disabled = off || !usable || !(q && !q.error && q.locked) || far;
    var info = !sl ? "" : sl.problem ? sl.problem : sl.start ? sl.start :
      "готово: подход в " + (sl.dist_mm / 10).toFixed(1) + " см от стыковки";
    if (s.scan && s.scan.kind === "tool") info = s.scan.phase_ru + " (" + s.scan.done + "/" + s.scan.total + ")";
    var waiting = !!(s.scan && s.scan.kind === "tool" && s.scan.waiting);
    $("rs-tool-go").style.display = waiting ? "" : "none";
    guard($("rs-tool-info")).innerHTML = esc(info);
  }

  // QuickLink: both directions ask first (unlock drops whatever the arm is holding)
  var qlBusyUntil = 0;
  var QL_ASK = { lock: "Закрыть замок QuickLink (взять инструмент)?\nОтветная деталь должна быть прижата к замку.",
                 unlock: "Открыть замок QuickLink (отпустить инструмент)?\nИнструмент упадёт, если его не держать или он не на стойке." };
  root.addEventListener("click", function (e) {
    var q = e.target.closest("[data-ql]");
    if (!q || q.disabled) return;
    var op = q.getAttribute("data-ql");
    if (!window.confirm(QL_ASK[op])) return;
    qlBusyUntil = Date.now() + 3000;   // the service may take up to 2 s to confirm
    render();
    send(op === "lock" ? "ql_lock" : "ql_unlock").then(function () { qlBusyUntil = 0; poll(); });
  });

  root.addEventListener("click", function (e) {
    var b = e.target.closest("[data-cmd]");
    if (b && !b.disabled) send(b.getAttribute("data-cmd"));
    var ad = e.target.closest("[data-area-dir]");
    if (ad && !ad.disabled) {
      var sxy = ad.getAttribute("data-area-dir").split(",");
      send("area_map", { sx: +sxy[0], sy: +sxy[1] });
    }
    var ap = e.target.closest("[data-area-apply]");
    if (ap && !ap.disabled) send("area_apply", { warn: +ap.getAttribute("data-area-apply") });
    var c = e.target.closest("[data-corner]");
    if (c && !c.disabled) send("corner", { n: +c.getAttribute("data-corner") });
    var sh = e.target.closest("[data-shift]");
    if (sh && !sh.disabled) {
      var d = sh.getAttribute("data-shift").split(",");
      send("shift_area", { dx: +d[0], dy: +d[1] });
    }
    var ov = e.target.closest("[data-ov]");
    if (ov && !ov.disabled) send("set_overlap", { value: +ov.getAttribute("data-ov") });
    var sp = e.target.closest("[data-speed]");
    if (sp) { jogSpeed = +sp.getAttribute("data-speed"); try { localStorage.setItem("rawshan.jog.speed", jogSpeed); } catch (x) {} render(); }
    var fl = e.target.closest("[data-layer]");
    if (fl) { fillLayer = +fl.getAttribute("data-layer"); try { localStorage.setItem("rawshan.fill.layer", fillLayer); } catch (x) {} loadFill(); loadTraj("rs-traj"); if (mapMode === "3d") showMap("rs-map"); }
    if (e.target.id === "rs-img" && state && state.aim && state.aim.awaiting) {
      var im = e.target, rc = im.getBoundingClientRect(), nw = im.naturalWidth, nh = im.naturalHeight;
      if (nw && nh) {
        var k = Math.min(rc.width / nw, rc.height / nh), cw = nw * k, ch = nh * k;    // object-fit: contain
        var fx = (e.clientX - rc.left - (rc.width - cw) / 2) / cw, fy = (e.clientY - rc.top - (rc.height - ch) / 2) / ch;
        if (fx >= 0 && fx <= 1 && fy >= 0 && fy < 0.5) send("point_miss", { x: fx, y: fy * 2 });   // color = top half
      }
    }
    var rl = e.target.closest("[data-reloc]");
    if (rl) send("relocalize", { run: rl.getAttribute("data-reloc") });
    var se = e.target.closest("[data-scanend]");
    if (se) send("goto_scan_end", { run: se.getAttribute("data-scanend") });
    var rlt = e.target.closest("[data-reloctest]");
    if (rlt) send("relocalize", { run: rlt.getAttribute("data-reloctest"), test: 1 });
    var pvm = e.target.closest("[data-pvmode]");
    if (pvm) { pvMode = pvm.getAttribute("data-pvmode"); loadPointView(true); }
    var pvs = e.target.closest("#rs-pv svg");
    if (pvs && pvs.getScreenCTM()) {
      var pt = pvs.createSVGPoint();
      pt.x = e.clientX; pt.y = e.clientY;
      var q = pt.matrixTransform(pvs.getScreenCTM().inverse());
      pointPick = { run: $("rs-pv").getAttribute("data-run"), u: Math.round(q.x), v: Math.round(-q.y) };
      drawPointView();
    }
    if (e.target.closest("[data-pointgo]") && pointPick) send("point_at", { run: pointPick.run, u: pointPick.u, v: pointPick.v });
    var td = e.target.closest("[data-trajdry]");
    if (td) {
      var q = {};
      td.getAttribute("data-trajdry").split("&").forEach(function (kv) { var a = kv.split("="); q[a[0]] = decodeURIComponent(a[1] || ""); });
      send("traj_dry", { run: q.run || q.wall, layer: +q.layer, width: +q.width, pass_mm: +q.pass_mm, plumb: +(q.plumb || 0) });
    }
    var pb = e.target.closest("[data-plumb]");
    if (pb) {
      fillPlumb = +pb.getAttribute("data-plumb");
      try { localStorage.setItem("rawshan.fill.plumb", String(fillPlumb)); } catch (x) {}
      page.querySelectorAll("[data-plumb]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-plumb") === fillPlumb); });
      loadFill(); loadWallFill(); loadTraj("rs-traj"); loadTraj("rs-wtraj");
    }
    var tw = e.target.closest("[data-tw]"), tp = e.target.closest("[data-tp]");
    if (tw || tp) {
      if (tw) trajWidth = +tw.getAttribute("data-tw");
      if (tp) trajPass = +tp.getAttribute("data-tp");
      try { localStorage.setItem("rawshan.traj.width", trajWidth); localStorage.setItem("rawshan.traj.pass", trajPass); } catch (x) {}
      loadTraj("rs-traj"); loadTraj("rs-wtraj");
    }
    var pick = e.target.closest("[data-run]");
    if (pick) { e.preventDefault(); shownRun = pick.getAttribute("data-run"); renderResult(state || {}); renderHistory(true); }
    var mm = e.target.closest("[data-mapmode]");
    if (mm) {
      mapMode = mm.getAttribute("data-mapmode");
      try { localStorage.setItem("rawshan.map.mode", mapMode); } catch (x) {}
      showMap(tab === "wall" ? "rs-wmap" : "rs-map");
    }
    var l3 = e.target.closest("[data-layer3d]");
    if (l3 && view3d) {
      layer3d = l3.getAttribute("data-layer3d");
      page.querySelectorAll("[data-layer3d]").forEach(function (b) { b.classList.toggle("on", b === l3); });
      view3d.setLayer(layer3d);
      view3d.setExaggeration(exag3d[layer3d]);
      var sl = page.querySelector("[data-exag3d]");
      if (sl) sl.value = exag3d[layer3d];
    }
    var rp = e.target.closest("[data-report]");
    if (rp) { e.preventDefault(); window.open(API + "/report?" + rp.getAttribute("data-report") + "&layer=" + fillLayer, "_blank"); }
    var tb = e.target.closest("[data-tab]");
    if (tb) setTab(tb.getAttribute("data-tab"));
    if (e.target.closest("#rs-close")) setOpen(false);
    if (e.target.closest("[data-open]")) setOpen(true);
    if (e.target.closest("#rs-auto")) {
      var btn = $("rs-auto");
      if (btn.disabled) return;
      if (Date.now() < autoArmUntil) { autoArmUntil = 0; send("auto_calibrate"); }
      else { autoArmUntil = Date.now() + 5000; render(); setTimeout(render, 5100); }
    }
  });
  root.addEventListener("input", function (e) {
    if (e.target.hasAttribute && e.target.hasAttribute("data-exag3d") && view3d) {
      exag3d[layer3d] = +e.target.value;
      view3d.setExaggeration(exag3d[layer3d]);
    }
  });

  // --- hold-to-move jog ------------------------------------------------------------------------
  var jogTimer = null, jogBtn = null;
  function jogDir(btn) {
    var d = btn.getAttribute("data-jog");
    var s = state || {};
    if (wallJog(s)) return d;
    return { up: "z+", down: "z-", left: "x-", right: "x+", toward: "y+", away: "y-" }[d];
  }
  function wallJog(s) {      // wall directions only in a process that scans walls (a table / a part: base axes)
    var cur = null;
    (s.processes || []).forEach(function (p) { if (p.name === s.process) cur = p; });
    return !!(s.distance_cal && s.wall_x && s.wall_y) && (!cur || cur.uses_wall_scan);
  }
  function startJog(btn) {
    stopJog();
    var dir = jogDir(btn);
    if (!dir) return;
    jogBtn = btn; btn.classList.add("held");
    var tick = function () { send("jog", { dir: dir, speed: jogSpeed }, true); };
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
  page.addEventListener("pointerdown", function (e) {
    var b = e.target.closest("[data-jog]");
    if (!b || b.disabled) return;
    e.preventDefault();
    try { b.setPointerCapture(e.pointerId); } catch (x) {}
    startJog(b);
  });
  ["pointerup", "pointercancel", "lostpointercapture"].forEach(function (t) {
    page.addEventListener(t, function () { stopJog(); });
  });
  window.addEventListener("blur", stopJog);
  document.addEventListener("visibilitychange", function () { if (document.hidden) stopJog(); });

  // --- rendering -----------------------------------------------------------------------------
  // Which way along the wall the arm can go from here (service: live_reach): the service paints a strip
  // on that edge of the camera picture -- green / orange / red -- and the wrist angle J5.
  var EDGE_WORD = { right: "вправо", left: "влево", up: "вверх", down: "вниз" };
  // Trajectory dry run pop-up: the plan with the strokes and where the camera looks right now
  // (service: traj_view -- the optical axis hitting the wall, in map coordinates). Floats over any tab.
  var trajWinClosed = "";
  function renderTrajWin(v) {
    var win = document.getElementById("rs-trajwin");
    var key = v ? v.run + "/" + v.t0 : "";
    if (!v || trajWinClosed === key) { if (win) win.style.display = "none"; return; }
    if (!win) {
      win = document.createElement("div");
      win.id = "rs-trajwin";
      win.style.cssText = "position:fixed;right:16px;top:70px;width:460px;max-width:calc(100vw - 32px);z-index:99999;" +
        "background:#1f2329;border:1px solid #3a4250;border-radius:8px;box-shadow:0 8px 30px rgba(0,0,0,.5);color:#ddd;" +
        "font:13px/1.35 " + FONT;
      win.innerHTML = '<div style="display:flex;align-items:center;gap:8px;padding:8px 10px;background:#3790fc;color:#fff;' +
        'border-radius:8px 8px 0 0"><b style="flex:1">Прогон траектории — где смотрит камера</b><span id="rs-tw-st"></span>' +
        '<button id="rs-tw-x" title="Закрыть" style="background:none;border:0;color:#fff;font-size:20px;line-height:1;cursor:pointer">×</button></div>' +
        '<div id="rs-tw-body" style="padding:8px"></div>';
      document.body.appendChild(win);
      win.querySelector("#rs-tw-x").addEventListener("click", function () {
        trajWinClosed = win.getAttribute("data-key");
        win.style.display = "none";
      });
    }
    win.setAttribute("data-key", key);
    win.style.display = "";
    var n = v.segs.length, cur = Math.min(v.cur, n);
    win.querySelector("#rs-tw-st").textContent = v.running ? "мазок " + Math.min(cur + 1, n) + " из " + n : "завершён";
    var e = v.extent, W = e[1] - e[0], H = e[3] - e[2];
    var svg = '<svg viewBox="' + e[0] + " " + (-e[3]) + " " + W + " " + H + '" style="width:100%;display:block;background:#fff;border-radius:4px">' +
      '<image href="' + v.bg + '" x="' + e[0] + '" y="' + (-e[3]) + '" width="' + W + '" height="' + H + '" preserveAspectRatio="none" opacity="0.75"/>';
    (v.missed || []).forEach(function (m) {     // what the robot will not do from this stand (by hand / another stand)
      svg += '<line x1="' + m[1] + '" y1="' + (-m[0]) + '" x2="' + m[2] + '" y2="' + (-m[0]) + '" stroke="#d61f1f" stroke-width="6"' +
        ' stroke-dasharray="10 6" opacity="0.75"/>';
    });
    v.segs.forEach(function (sg, i) {
      var col = i < cur ? "#2e9e44" : i === cur && v.running ? "#ffb300" : "#3790fc";
      svg += '<line x1="' + sg[0] + '" y1="' + (-sg[2]) + '" x2="' + sg[1] + '" y2="' + (-sg[2]) + '" stroke="' + col +
        '" stroke-width="' + (i === cur ? 9 : 6) + '" stroke-linecap="round" opacity="0.9"/>';
    });
    if (v.trail && v.trail.length > 1) {
      svg += '<polyline fill="none" stroke="#d61f1f" stroke-width="2.5" opacity="0.8" points="' +
        v.trail.map(function (p) { return p[0] + "," + (-p[1]); }).join(" ") + '"/>';
    }
    if (v.cross) {
      svg += '<circle cx="' + v.cross[0] + '" cy="' + (-v.cross[1]) + '" r="10" fill="#d61f1f" stroke="#fff" stroke-width="3"/>';
    }
    svg += "</svg>";
    guard(win.querySelector("#rs-tw-body")).innerHTML = svg +
      (v.reach && v.reach.missed_m2 > 0 ? '<div style="margin-top:6px;color:#ffb3b3">С этой стоянки робот сделает ' + v.reach.robot_m2 +
        " м² (" + v.reach.robot_pct + " %), красный пунктир — " + v.reach.missed_m2 + " м², ~" + v.reach.missed_l +
        " л на проход: руками или с другой стоянки.</div>" : "") +
      '<div style="margin-top:6px;color:#aab">Зелёное — пройдено, жёлтое — сейчас, синее — дальше. Красная точка и след — ' +
      "куда смотрит крестик камеры. Те же линии — на картинке камеры: они должны «прилипнуть» к стене. " +
      "Прогон идёт по последнему (сплошному) проходу.</div>";
  }
  function renderLiveReach(lv) {
    // the edges and J5 are drawn by the service straight into the camera picture (always on its edges,
    // as fresh as the video); here only the reasons, as the picture's tooltip
    ["right", "left", "up", "down"].forEach(function (d) { var el = $("rs-edge-" + d); if (el) el.style.display = "none"; });
    var b = $("rs-camj5"); if (b) b.style.display = "none";
    var img = $("rs-img");
    if (!img) return;
    var t = "";
    if (lv && lv.dirs) {
      t = ["right", "left", "up", "down"].map(function (d) {
        var st = lv.dirs[d];
        return st ? "10 см " + EDGE_WORD[d] + ": " + (st.why || "можно") : "";
      }).filter(Boolean).join("\n");
      if (lv.here && lv.here.why) t = "здесь: " + lv.here.why + "\n" + t;
    }
    if (img.title !== t) img.title = t;
  }


  function guard(node) {
    var o = {};
    Object.defineProperty(o, "innerHTML", { set: function (h) { if (node.__rsHtml !== h) { node.__rsHtml = h; node.innerHTML = h; } } });
    return o;
  }
  function renderQuickLink(s, busy) {
    var q = ready_(s) ? s.quicklink : null, lk = $("rs-ql-lock"), wait = Date.now() < qlBusyUntil;
    if (wait) tag(lk, "info", "выполняю…");
    else if (!ready_(s)) tag(lk, "info", "робот не подключён");
    else if (!q) tag(lk, "info", "читаю…");
    else if (q.error) tag(lk, "err", "нет связи");
    else tag(lk, q.locked ? "ok" : "warn", q.locked ? "замок закрыт" : "замок открыт");
    guard($("rs-ql-info")).innerHTML = q && !q.error ? "питание " + (q.powered ? "есть" : "нет") + " · " + q.temp_c + " °C" :
      q && q.error ? esc(q.error) : "";
    var off = !ready_(s) || busy || wait || !!s.wall_step || s.state === "CALIBRATING";
    $("rs-ql-take").disabled = off || !!(q && q.locked);
    $("rs-ql-drop").disabled = off || !!(q && !q.error && !q.locked);
    $("rs-ql-take").title = $("rs-ql-drop").title = busy ? "Сначала остановите руку" : "";
  }
  function ready_(s) { return s.status === "ready"; }
  // "max area from this stand": the IK map around the current pose (service: area) and the biggest scan
  // rectangle in it. Rows come top first, one letter per cell: g / y / r = ok / near a singularity / not
  // reachable, "." = behind a red cell, never probed.
  function renderArea(s, canRun) {
    var a = s.area, html = "";
    page.querySelectorAll("[data-area-dir]").forEach(function (b) {
      b.disabled = !canRun || !!(a && a.running);
      b.classList.toggle("on", !!(a && a.rows && b.getAttribute("data-area-dir") === a.sx + "," + a.sy));
    });
    if (a && a.running) html = '<div class="rs-muted">Ищу максимальную область… ' + a.running.pct + "%</div>";
    else if (a && a.rows) {
      var px = 9, W = a.rows[0].length, H = a.rows.length, col = { g: C.green, y: C.orange, r: C.red, ".": "#3a3d44" };
      html += '<svg width="' + (W * px + 14) + '" height="' + (H * px + 14) + '" style="vertical-align:top;margin-right:10px"><g transform="translate(6,6)">';
      a.rows.forEach(function (row, y) {
        for (var x = 0; x < W; x++) {
          html += '<rect x="' + (1 + x * px) + '" y="' + (1 + y * px) + '" width="' + (px - 1) + '" height="' + (px - 1) +
            '" fill="' + col[row.charAt(x)] + '" opacity="' + (row.charAt(x) === "." ? 1 : 0.75) + '"/>';
        }
      });
      var box = function (r, stroke, dash) {
        return r ? '<rect x="' + (r.c0 * px + 0.5) + '" y="' + (r.top * px + 0.5) + '" width="' + ((r.c1 - r.c0 + 1) * px + 1) +
          '" height="' + ((r.bottom - r.top + 1) * px + 1) + '" fill="none" stroke="' + stroke + '" stroke-width="2"' +
          (dash ? ' stroke-dasharray="3 2"' : "") + "/>" : "";
      };
      var same = a.rect && a.rect_warn && a.rect.area_m2 >= a.rect_warn.area_m2;
      if (!same) html += box(a.rect_warn, C.orange, true);
      html += box(a.rect, "#fff", false);
      var cx = 1 + a.cx * px + px / 2, cy = 1 + a.cy * px + px / 2;
      html += '<path d="M' + (cx - 5) + " " + cy + "h10M" + cx + " " + (cy - 5) + 'v10" stroke="#ffd400" stroke-width="2"><title>Камера сейчас</title></path>';
      html += "</g></svg>";
      var txt = function (r) { return "≈ <b>" + String(r.area_m2).replace(".", ",") + " м²</b> (" + r.w_cm + "×" + r.h_cm + " см), " + r.frames + " кадров"; };
      html += '<div style="display:inline-block;vertical-align:top;max-width:330px">';
      if (a.stale) html += '<div style="color:' + C.orange + '">Рука сдвинулась после расчёта — пересчитайте.</div>';
      if (a.rect) {
        var hw = a.sx < 0 ? "влево" : "вправо", vw = a.sy < 0 ? "вниз" : "вверх";
        var lim = [a.rect.limit_h ? hw + ": " + esc(a.rect.limit_h) : "", a.rect.limit_v ? vw + ": " + esc(a.rect.limit_v) : ""]
          .filter(Boolean).join("; ");
        html += "<div>Максимум " + esc(a.dir_words || "") + ": " + txt(a.rect) + "</div>" + (lim ? '<div class="rs-muted">Упирается ' + lim + "</div>" : "") +
          '<div class="rs-row" style="margin:6px 0">' +
          '<button class="rs-b small primary" data-area-apply="0"' + (a.stale || !canRun ? " disabled" : "") + '>Взять эту область</button></div>';
      } else html += '<div style="color:' + C.red + '">Без жёлтых кадров отсюда ничего не снять.</div>';
      if (a.rect_warn && !same) {
        html += '<div class="rs-muted">С кадрами у сингулярности (жёлтыми): ' + txt(a.rect_warn) + '</div><div class="rs-row" style="margin:6px 0">' +
          '<button class="rs-b small warn" data-area-apply="1"' + (a.stale || !canRun ? " disabled" : "") + '>Взять с жёлтыми</button></div>';
      }
      var b = a.budget;
      if (b) {
        var bp = function (x) { return x.cm > 0 ? x.word + " — <b>не дальше " + x.cm + " см</b>" : x.word + " — некуда (" + esc(x.why) + ")"; };
        html += '<div style="margin:6px 0;padding:6px 8px;border:1px solid rgba(255,255,255,.15);border-radius:4px">Скан закончится в ' +
          esc(b.end_words) + " углу. Продолжить дальше: переставьте робота " + bp(b.h) + "; " + bp(b.v) +
          '.<div class="rs-muted">После переезда: «Автокалибровка» → «Результаты» → этот скан → «Привязаться» (камера ~15 см внутрь скана от угла) → ' +
          "«К концу скана» → здесь «Максимальная область» в новую сторону.</div></div>";
      } else if (a.budget_running) html += '<div class="rs-muted">Считаю, насколько можно будет переставить робота…</div>';
      html += '<div class="rs-muted">Крестик — камера сейчас, это ' + esc(a.corner_words || "") + ' угол области, скан начнётся отсюда. Сетка ' + a.cell_mm / 10 + ' см по центру камеры; ' +
        "зелёный — свободно, жёлтый — близко к сингулярности, красный — нельзя, серый — за красным. Размер — сколько снимет скан " +
        "(с полями кадра). Трубы и выступы рука здесь не знает: перед сканом — сухой прогон, во время скана выступ больше 6 см " +
        "впереди камеры остановит его.</div></div>";
    }
    guard($("rs-area")).innerHTML = html;
  }
  function tag(node, cls, text) { node.className = "rs-tag " + cls; node.textContent = text; }
  function cm(mm) { return (mm / 10).toFixed(1) + " см"; }
  function fmtTime(s) { s = Math.max(0, Math.round(s)); return Math.floor(s / 60) + ":" + ("0" + (s % 60)).slice(-2); }
  function runDate(name) {
    var m = /^(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})/.exec(name || "");
    return m ? m[3] + "." + m[2] + " " + m[4] + ":" + m[5] : name;
  }
  function check(ok, warn, text) {
    return '<div class="rs-check ' + (ok ? "ok" : warn ? "warn" : "") + '"><span class="ic">' +
      (ok ? "&#10003;" : warn ? "!" : "&middot;") + "</span><span>" + text + "</span></div>";
  }
  function bar(pct) { return '<div class="rs-bar"><i style="width:' + Math.max(0, Math.min(100, pct)) + '%"></i></div>'; }
  function ax(cal, sgn) { return cal.axis + ((sgn > 0) ? "+" : "−"); }
  function stepState(node, st) {
    node.classList.toggle("done", st === "done"); node.classList.toggle("cur", st === "cur"); node.classList.toggle("locked", st === "locked");
  }

  function renderProcess(s, busy) {
    var list = s.processes || [], cur = null;
    list.forEach(function (p) { if (p.name === s.process) cur = p; });
    guard($("rs-proc")).innerHTML = list.map(function (p) {
      var on = p.name === s.process;
      return '<button data-proc-pick="' + esc(p.name) + '"' + (on ? ' class="on"' : "") + (busy && !on ? " disabled" : "") +
        ' title="' + esc(p.summary) + '">' + esc(p.title) + (p.ready ? "" : '<span class="dev">опытный</span>') + "</button>";
    }).join("");
    var wall = !cur || cur.uses_wall_scan;           // no state yet (server without robot): everything as before
    var obj = !!(cur && cur.uses_object_scan);
    page.classList.toggle("no-wallscan", !wall);
    if (!wall && tab !== "scan") setTab("scan");
    $("rs-obj-card").style.display = obj ? "" : "none";
    if (obj) renderObject(s, busy, cur);
    var paintOn = !!(cur && cur.name === "paint");
    $("rs-paint-card").style.display = paintOn ? "" : "none";
    if (paintOn) renderPaint(s, busy);
    var mill = !!(cur && cur.name === "milling");
    $("rs-mill-card").style.display = mill ? "" : "none";
    if (mill && !millListed) { millListed = true; loadMillList(); }
    if (mill) renderMill(s, busy);
    $("rs-proc-card").style.display = wall || obj || mill || paintOn ? "none" : "";
    if (!wall && !obj && !mill) {
      $("rs-proc-title").textContent = cur.title;
      guard($("rs-proc-in")).innerHTML = "<div>" + esc(cur.summary) + "</div>" +
        '<div class="rs-muted" style="margin-top:6px">Своих операций у процесса пока нет. Уже работает общее для всех процессов: ' +
        "подключение, джог, инструмент (QuickLink, взять / вернуть). Скан, план и траектории для него появятся позже.</div>";
    }
  }

  // milling: load a G-code program, see it in 3D (apps/web/routes/milling.py; gcode3d.js). Needs no robot.
  var millView = null, millLoading = null, millListed = false, millRunLine = 0;
  function loadGcode3d() {
    if (window.RawshanGcode3D && window.THREE && THREE.OrbitControls) return Promise.resolve();
    if (millLoading) return millLoading;
    function one(src) {
      return new Promise(function (ok, bad) {
        var el = document.createElement("script");
        el.src = "/rawshan/static/" + src; el.onload = ok; el.onerror = function () { bad(new Error(src)); };
        document.head.appendChild(el);
      });
    }
    millLoading = (window.THREE ? Promise.resolve() : one("vendor/three/three.min.js"))
      .then(function () { return window.THREE.OrbitControls ? null : one("vendor/three/OrbitControls.js"); })
      .then(function () { return one("gcode3d.js"); })["catch"](function (e) { millLoading = null; throw e; });
    return millLoading;
  }
  function loadMillList(select) {
    api("GET", "/milling/programs").then(function (list) {
      var sel = $("rs-mill-list");
      sel.innerHTML = '<option value="">— загруженные ранее —</option>' + (list || []).map(function (p) {
        return '<option value="' + esc(p.name) + '">' + esc(p.name) + " · " + esc(p.saved_at) + "</option>";
      }).join("");
      if (select) sel.value = select;
    })["catch"](function () {});
  }
  function millBusy(text) {
    guard($("rs-mill-sum")).innerHTML = '<span class="rs-muted">' + esc(text) + "</span>";
  }
  function showMill(d) {
    var tg = $("rs-mill-tag");
    if (!d || d.error) {
      guard($("rs-mill-sum")).innerHTML = '<span class="rs-err">' + esc(d ? d.error : "нет ответа") + "</span>";
      tag(tg, "err", "ошибка");
      return;
    }
    send("mill_program", { program: d.name }, true);
    var st = d.stats || {}, b = d.cut_bounds || d.bounds;
    tag(tg, d.ok ? "ok" : "err", d.ok ? "программа годится" : "есть ошибки");
    guard($("rs-mill-sum")).innerHTML = "<div><b style=\"color:#fff\">" + esc(d.name) + "</b> · строк " + d.lines +
      " · перемещений " + st.moves + "</div>" +
      "<div>резание <b>" + st.cut_mm + "</b> мм, холостые " + st.rapid_mm + " мм, время ≈ <b>" + fmtTime(st.time_s) + "</b>" +
      ' <span class="rs-muted">(холостые 50 мм/с)</span></div>' +
      (b ? "<div>габарит резания: X " + b[0][0].toFixed(1) + "…" + b[1][0].toFixed(1) + ", Y " + b[0][1].toFixed(1) + "…" +
        b[1][1].toFixed(1) + ", Z " + b[0][2].toFixed(2) + "…" + b[1][2].toFixed(2) + " мм</div>" : "") +
      (d.thinned > 1 ? '<div class="rs-muted">длинная программа: в просмотре каждая ' + d.thinned + "-я точка</div>" : "");
    guard($("rs-mill-probs")).innerHTML = (d.errors || []).map(function (e) {
      return '<div class="rs-err">строка ' + e[0] + ": " + esc(e[1]) + "</div>";
    }).join("") + (d.warnings || []).map(function (w) {
      return '<div style="color:' + C.orange + '">строка ' + w[0] + ": " + esc(w[1]) + "</div>";
    }).join("");
    loadGcode3d().then(function () {
      if (millView) millView.dispose();
      millView = RawshanGcode3D.mount($("rs-mill-view"), d, { height: 360, background: 0xf4f6f8 });
      millShown = d.name; millMarksKey = "";
      millView.showRapids($("rs-mill-rap").checked);
      $("rs-mill-ctl").style.display = "";
    })["catch"](function () { guard($("rs-mill-view")).innerHTML = '<div class="rs-err">Не удалось открыть 3D</div>'; });
  }
  var millShown = "", millMarksKey = "", millUcsKey = "", millResync = 0;
  function xyz(v, d) { return v ? v.map(function (c) { return c.toFixed(d == null ? 1 : d); }).join(", ") : "—"; }
  function renderMill(s, busy) {
    var m = s.milling || {}, rd = ready_(s), free = rd && !busy && !s.scan, chk = m.checking;
    // the server forgets the open program on restart; the page still shows it -> tell it again
    if (millShown && m.program !== millShown && Date.now() - millResync > 3000) {
      millResync = Date.now();
      send("mill_program", { program: millShown });
    }
    var tc = m.tcp_mm || [0, 0, m.tool_len_mm || 0];
    $("rs-mill-lencur").textContent = m.tcp_at ? "TCP откалиброван " + m.tcp_at.slice(5) + ": X " + tc[0].toFixed(2) +
      " Y " + tc[1].toFixed(2) + " Z " + tc[2].toFixed(2) + " мм (±" + m.tcp_rms_mm + ")" : "сейчас " + (m.tool_len_mm || 0) + " мм";
    if (document.activeElement !== $("rs-mill-len") && $("rs-mill-len").value === "") $("rs-mill-len").value = m.tool_len_mm || 0;
    [1, 2, 3].forEach(function (n) {
      var p = (m.points || [])[n - 1], u = (m.ucs_points || [])[n - 1], b = page.querySelector('[data-mpt="' + n + '"]');
      b.disabled = !free;
      b.className = "rs-b" + (p ? " success" : "");
      $("rs-mpt" + n).textContent = !p ? "не задана" : u ? "UCS: " + xyz(u) : "база: " + xyz(p, 0);
    });
    $("rs-mill-calc").disabled = !(m.points && m.points.every(Boolean));
    guard($("rs-mill-ucs")).innerHTML = m.ucs ? '<span class="rs-tag ok">UCS установлен' + (m.ucs_name ? ": " + esc(m.ucs_name) : "") +
      "</span> начало " + xyz(m.ucs.slice(0, 3), 0) + " мм, углы " + xyz(m.ucs.slice(3), 1) + "°" : "UCS не задан";
    var lv = m.live;
    $("rs-mill-live").textContent = lv && lv.ucs ? "X " + lv.ucs[0].toFixed(1) + "  Y " + lv.ucs[1].toFixed(1) + "  Z " + lv.ucs[2].toFixed(1) : "—";
    $("rs-mill-liveh").textContent = lv && lv.prog ? "от нуля программы: " + xyz(lv.prog) : lv && lv.base ? "база: " + xyz(lv.base) : "";
    $("rs-mill-zero").textContent = m.ucs ? "X " + m.zero[0].toFixed(1) + "  Y " + m.zero[1].toFixed(1) + "  Z " + m.zero[2].toFixed(1) + " мм в UCS" : "—";
    $("rs-mill-zh").disabled = !free || !m.ucs;
    $("rs-mill-zr").disabled = !m.ucs;
    $("rs-mill-usave").disabled = !m.ucs;
    var key = (m.saved || []).map(function (u) { return u.name; }).join("|");
    if (key !== millUcsKey) {
      millUcsKey = key;
      $("rs-mill-ulist").innerHTML = '<option value="">— сохранённые UCS —</option>' + (m.saved || []).map(function (u) {
        return '<option value="' + esc(u.name) + '">' + esc(u.name) + " · " + esc(u.created) + "</option>";
      }).join("");
    }
    // check
    var why = !rd ? "подключите робота" : !m.ucs ? "задайте UCS" : !m.program ? "откройте программу" : busy || s.scan ? "рука занята" : "";
    $("rs-mill-check").disabled = !!why || !!chk;
    $("rs-mill-cwhy").textContent = chk ? "" : why;
    $("rs-mill-ccancel").style.display = chk ? "" : "none";
    var c = m.check, h = "";
    if (chk) h = '<div class="rs-muted">Проверяю «' + esc(chk.program) + "»… " + chk.pct + "%</div>" + bar(chk.pct);
    else if (c && c.program === m.program) {
      var col = c.worst === "ok" ? C.green : c.worst === "warn" ? C.orange : C.red;
      h = '<div style="color:' + col + '">' + (c.worst === "ok" ? "Проверка: вся траектория в порядке ✓" :
        "Проверка: красных " + c.counts.bad + ", жёлтых " + c.counts.warn + (c.worst === "bad" ? " — запускать нельзя" : "")) +
        '</div><div class="rs-muted">' + c.calls + " расчётов кинематики за " + c.seconds + " с. На просмотре: красные точки — нельзя, " +
        "жёлтые — близко к пределу.</div>" + (c.issues || []).map(function (it) {
          return '<div style="color:' + (it[0] === "bad" ? C.red : C.orange) + '">' + esc(it[1]) + "</div>";
        }).join("") + (c.n_issues > (c.issues || []).length ? '<div class="rs-muted">… и ещё ' + (c.n_issues - c.issues.length) + "</div>" : "");
    }
    guard($("rs-mill-cres")).innerHTML = h;
    // run
    var r = m.run, ok = c && c.program === m.program && c.worst !== "bad";
    var rwhy = r ? "" : why || (chk ? "идёт проверка" : !c || c.program !== m.program ? "сначала «Проверить»" : c.worst === "bad" ? "в проверке есть красные точки" : "");
    $("rs-mill-air").disabled = $("rs-mill-start").disabled = !!rwhy || !ok || !!r;
    $("rs-mill-rwhy").textContent = rwhy;
    $("rs-mill-pause").style.display = r && !r.paused ? "" : "none";
    $("rs-mill-cont").style.display = r && r.paused ? "" : "none";
    if (document.activeElement !== $("rs-mill-spd") && m.speed_pct) { $("rs-mill-spd").value = m.speed_pct; $("rs-mill-spdv").textContent = m.speed_pct + "%"; }
    var rh = "";
    if (r) {
      var pct = r.total ? Math.round(100 * r.done / r.total) : 0;
      rh = '<div>' + (r.lift ? "Прогон в воздухе (+" + r.lift + " мм)" : "Резка") + " «" + esc(r.program) + "»: " + r.done + " / " + r.total +
        (r.line ? ", строка " + r.line : "") + ", " + Math.round(r.elapsed_s || 0) + " с" + (r.paused ? " — <b>пауза</b>" : "") + "</div>" + bar(pct) +
        (r.prompt ? '<div style="color:' + C.orange + '">' + esc(r.prompt) + "</div>" : "");
      if (millView && r.line && r.line !== millRunLine) { millRunLine = r.line; millView.highlightLine(r.line); $("rs-mill-ln").value = r.line; }
    } else millRunLine = 0;
    guard($("rs-mill-run")).innerHTML = rh;
    var mk = c && c.program === millShown ? c.program + "/" + c.seconds + "/" + c.marks.length : "";
    if (millView && mk !== millMarksKey) { millMarksKey = mk; millView.setMarks(mk ? c.marks : null); }
  }
  root.addEventListener("click", function (e) {
    var b = e.target.closest("[data-mpt]");
    if (b && !b.disabled) send("mill_ucs_point", { n: +b.getAttribute("data-mpt") });
    if (e.target.closest("#rs-mill-air")) send("mill_run", { lift: Math.max(1, +$("rs-mill-lift").value || 10) });
    if (e.target.closest("#rs-mill-start") && window.confirm("Старт резки: рука пойдёт по программе на детали.\n" +
        "Шпиндель включите, когда панель попросит (перед M3). Держите руку на «СТОП». Начать?")) send("mill_run", { lift: 0 });
    if (e.target.closest("#rs-mill-pause")) send("mill_pause");
    if (e.target.closest("#rs-mill-lenset")) send("mill_tool", { length: +$("rs-mill-len").value || 0 });
    if (e.target.closest("#rs-mill-usave")) {
      var nm = $("rs-mill-uname").value.trim();
      if (nm) { send("mill_ucs_save", { ucs: nm }); $("rs-mill-uname").value = ""; }
    }
    if (e.target.closest("#rs-mill-uload") && $("rs-mill-ulist").value) send("mill_ucs_load", { ucs: $("rs-mill-ulist").value });
    if (e.target.closest("#rs-mill-udel") && $("rs-mill-ulist").value &&
        window.confirm("Удалить UCS «" + $("rs-mill-ulist").value + "» из списка?")) send("mill_ucs_delete", { ucs: $("rs-mill-ulist").value });
  });
  $("rs-mill-file").addEventListener("change", function (e) {
    var f = e.target.files && e.target.files[0];
    e.target.value = "";
    if (!f) return;
    millBusy("Читаю " + f.name + "…");
    var rd = new FileReader();
    rd.onload = function () {
      api("POST", "/milling/program", { name: f.name, text: String(rd.result) }).then(function (d) {
        showMill(d);
        if (d && !d.error) loadMillList(d.name);
      })["catch"](function () { showMill(null); });
    };
    rd.onerror = function () { showMill({ error: "не удалось прочитать файл" }); };
    rd.readAsText(f);
  });
  $("rs-mill-list").addEventListener("change", function (e) {
    var n = e.target.value;
    if (!n) return;
    millBusy("Открываю " + n + "…");
    api("GET", "/milling/program?name=" + encodeURIComponent(n)).then(showMill)["catch"](function () { showMill(null); });
  });
  $("rs-mill-spd").addEventListener("input", function (e) { $("rs-mill-spdv").textContent = e.target.value + "%"; });
  $("rs-mill-spd").addEventListener("change", function (e) { send("mill_speed", { pct: +e.target.value }); });
  $("rs-mill-rap").addEventListener("change", function (e) { if (millView) millView.showRapids(e.target.checked); });
  $("rs-mill-ln").addEventListener("input", function (e) { if (millView) millView.highlightLine(+e.target.value); });
  $("rs-mill-reset").addEventListener("click", function () { if (millView) millView.resetView(); });

  // scan of an object from all sides (service: object_table / object_scan, state.object_scan, scan.kind "object")
  var objHistKey = null, objHist = [];               // null: load the history on the first render
  // 3D view of a scanned part (static/obj3d.js, mesh.bin from rawshan/scan/object/mesh.py)
  var obj3dView = null, obj3dLoading = null;
  function loadObj3d() {
    if (window.RawshanObject3D && window.THREE && THREE.OrbitControls) return Promise.resolve();
    if (obj3dLoading) return obj3dLoading;
    function one(src) {
      return new Promise(function (ok, bad) {
        var el = document.createElement("script");
        el.src = "/rawshan/static/" + src; el.onload = ok; el.onerror = function () { bad(new Error(src)); };
        document.head.appendChild(el);
      });
    }
    obj3dLoading = (window.THREE ? Promise.resolve() : one("vendor/three/three.min.js"))
      .then(function () { return window.THREE.OrbitControls ? null : one("vendor/three/OrbitControls.js"); })
      .then(function () { return window.RawshanObject3D ? null : one("obj3d.js"); });
    obj3dLoading["catch"](function () { obj3dLoading = null; });
    return obj3dLoading;
  }
  function closeObj3d() {
    if (obj3dView) { obj3dView.dispose(); obj3dView = null; }
    $("rs-obj-3d").style.display = "none";
  }
  function showObj3d(url, name) {
    var host = $("rs-obj-3d-view"), title = $("rs-obj-3d-t");
    if (obj3dView) { obj3dView.dispose(); obj3dView = null; }
    $("rs-obj-3d").style.display = "";
    title.textContent = "3D-модель · " + runDate(name);
    host.innerHTML = '<div class="rs-muted" style="padding:12px">загружаю…</div>';
    loadObj3d().then(function () { return window.RawshanObject3D.mount(host, url + "?v=" + encodeURIComponent(name), { height: 380 }); })
      .then(function (v) {
        obj3dView = v;
        title.textContent = "3D-модель · " + runDate(name) + " · " + v.size_mm.map(Math.round).join(" × ") + " мм";
      })["catch"](function (e) {
        host.innerHTML = '<div class="rs-muted" style="padding:12px">не удалось показать: ' + esc(String(e && e.message || e)) + "</div>";
      });
  }
  root.addEventListener("click", function (e) {
    var b = e.target.closest("[data-obj3d]");
    if (b) { e.preventDefault(); showObj3d(b.getAttribute("data-obj3d"), b.getAttribute("data-obj3d-name") || ""); return; }
    if (e.target.closest("[data-obj3d-close]")) closeObj3d();
    if (e.target.closest("[data-obj3d-reset]") && obj3dView) obj3dView.resetView();
  });

  function loadObjects() {
    fetch(API + "/objects").then(function (r) { return r.json(); }).then(function (l) { objHist = l || []; render(); })["catch"](function () {});
  }
  function scanQuality(x) {
    if (!x) return "";
    var rows = [], icp = x.icp_reasons;
    if (x.size_mm) rows.push("Размах облака XYZ " + esc(x.size_mm.join(" × ")) + " мм");
    if (x.height_mm != null) rows.push("Высота над столом " + esc(x.height_mm) + " мм");
    if (x.cloud_within_5mm_pct != null) {
      rows.push(esc(x.cloud_within_5mm_pct) + "% точек облака ближе 5 мм к сетке" +
        (x.cloud_mesh_p95_mm != null ? " (95% в пределах " + esc(x.cloud_mesh_p95_mm) + " мм)" : "") +
        ". Пропуски съёмки здесь не учитываются.");
    }
    if (icp) rows.push("Кадров с поправкой ICP " + (icp.accepted || 0) +
      ", по исходной позе " + Object.keys(icp).reduce(function (n, k) { return k === "accepted" ? n : n + Number(icp[k]); }, 0));
    var warning = x.interrupted ? "Скан прерван. " : x.need_stand ? "Есть недоступные ракурсы. " : "";
    if (!x.mesh && x.model) warning += "Нет сетки. ";
    return '<div class="rs-muted">' + rows.join(" · ") + '</div><div style="color:' +
      (warning ? C.orange : "inherit") + '">' + warning + esc(x.why || "") + "</div>";
  }
  function renderObject(s, busy, cur) {
    var o = s.object_scan || {}, tb = o.table, sc = s.scan && s.scan.kind === "object" ? s.scan : null, rd = ready_(s);
    tag($("rs-obj-table"), tb ? "ok" : "warn", tb ? "стол запомнен " + String(tb.saved_at || "").slice(5, 16) +
      (tb.rms_mm != null ? " · ровность " + tb.rms_mm + " мм" : "") : "стол не запомнен");
    $("rs-obj-tbtn").disabled = !rd || busy || !!s.scan;
    $("rs-obj-go").disabled = !rd || busy || !!s.scan || !tb;
    var tg = $("rs-obj-tag");
    if (sc) tag(tg, "warn", "идёт"); else { tg.className = ""; tg.textContent = ""; }
    guard($("rs-obj-prog")).innerHTML = sc ? "<b>" + esc(sc.phase_ru) + "</b> · снимков " + sc.done + " (не больше " + sc.total + ")" +
      " · точек " + (sc.points || 0) + (sc.frontier != null ? " · не досмотрено мест: " + sc.frontier : "") + " · " + fmtTime(sc.elapsed_s) +
      (sc.searching ? '<div>ищу деталь над серединой запомненного стола</div>' : "") :
      (cur.ready ? "" : "Покраска пока в разработке; скан детали уже работает.");
    var last = o.last;
    var key = last ? last.name : "";
    if (key !== objHistKey) { objHistKey = key; loadObjects(); }
    guard($("rs-obj-last")).innerHTML = !last ? "" :
      '<div style="margin-top:8px"><b>Последний скан</b>: ' + last.shots + " снимков, " + fmtTime(last.seconds) + ", " + last.points + " точек" +
      scanQuality(last) +
      (last.preview ? '<img src="' + esc(last.preview) + "?v=" + esc(last.name) + '" style="width:100%;margin-top:6px;background:#fff;border-radius:4px">' : "") +
      (last.mesh ? '<div class="rs-row" style="margin:6px 0 0"><button class="rs-b small primary" data-obj3d="' + esc(last.mesh) +
        '" data-obj3d-name="' + esc(last.name) + '">3D-модель</button><span class="rs-muted">' + (last.triangles || "") +
        " треугольников</span></div>" : "") +
      (last.model ? '<div><a href="' + esc(last.model) + '" style="color:' + C.blue + '" download>model.ply</a> — облако детали в координатах робота, м' +
        (last.mesh_ply ? ' · <a href="' + esc(last.mesh_ply) + '" style="color:' + C.blue + '" download>mesh.ply</a> — сетка' : "") + "</div>" : "") + "</div>";
    guard($("rs-obj-hist")).innerHTML = objHist.length > 1 ? '<details class="rs-more"><summary>Прошлые сканы (' + objHist.length + ")</summary>" +
      objHist.map(function (r) {
        return '<div class="rs-muted">' + esc(runDate(r.name)) + " · " + r.shots + " снимков · " + (r.size_mm ? "облако " + r.size_mm.join("×") + " мм" : "—") +
          (r.model ? ' · <a href="' + esc(r.model) + '" style="color:' + C.blue + '" download>model.ply</a>' : "") +
          (r.mesh ? ' · <a href="#" data-obj3d="' + esc(r.mesh) + '" data-obj3d-name="' + esc(r.name) + '" style="color:' + C.blue + '">3D</a>' : "") + "</div>";
      }).join("") + "</details>" : "";
  }

  // painting: spray path over the last object scan, IK check, air run, paint (state.paint, scan.kind "paint")
  function setIf(id, v) { var n = $(id); if (document.activeElement !== n && v != null) n.value = v; }
  function renderPaint(s, busy) {
    $("rs-p-simulator").style.display = s.sim ? "" : "none";
    if (s.sim) $("rs-p-preview").href = "/rawshan/paint/?scene=" + encodeURIComponent(s.sim);
    var m = s.paint || {}, rd = ready_(s), st = m.settings || {}, g = m.gun_tcp || [];
    setIf("rs-p-standoff", st.standoff); setIf("rs-p-fan", st.fan); setIf("rs-p-ov", st.overlap != null ? Math.round(st.overlap * 100) : null);
    setIf("rs-p-speed", st.speed); setIf("rs-p-gx", g[0]); setIf("rs-p-gy", g[1]); setIf("rs-p-gz", g[2]);
    setIf("rs-p-lo", m.open_lead_mm); setIf("rs-p-lc", m.close_lead_mm); setIf("rs-p-mode", m.io_mode);
    $("rs-p-film").textContent = st.film_um ? "мокрая плёнка ~" + st.film_um + " мкм (расход " + st.flow + " мл/мин)" : "";
    var pl = m.plan;
    var sel = $("rs-p-scan"), names = (m.scans || []).map(function (x) { return x.name; }).join("|");
    if (sel.getAttribute("data-k") !== names) {
      var keep = sel.value;
      sel.innerHTML = (m.scans || []).map(function (x, i) {
        return '<option value="' + esc(x.name) + '">' + esc(x.at) + (i === 0 ? " (последний)" : "") + (x.mesh ? "" : " · без сетки") + "</option>";
      }).join("");
      if (keep && names.split("|").indexOf(keep) >= 0) sel.value = keep;
      sel.setAttribute("data-k", names);
    }
    var selected = (m.scans || []).find(function (x) { return x.name === sel.value; });
    var locked = !!(m.planning || m.checking || m.run);
    sel.disabled = locked;
    $("rs-p-set").disabled = $("rs-p-gset").disabled = locked;
    $("rs-p-plan").disabled = locked || !selected;
    guard($("rs-p-quality")).innerHTML = scanQuality(selected);
    var mismatch = pl && pl.scan !== sel.value;
    if (mismatch) pl = null;
    var sum = pl && pl.stats;
    $("rs-p-plansum").innerHTML = m.planning ? "считаю по скану " + esc(m.planning.scan) + "… " + m.planning.elapsed_s + " с" :
      mismatch ? "Выбран другой скан. Постройте траекторию заново." :
      sum ? "скан " + esc(pl.scan_at || pl.scan) + " (" + (pl.source === "mesh" ? "по сетке" : "по облаку") + "): " + sum.patches +
        " участков, " + sum.stripes + " полос, " + Math.round(sum.time_s) + " с, ~" + Math.round(sum.paint_ml) + " мл" +
        (sum.unpaintable_points ? ' · низ (к столу) не красится: ' + sum.unpaintable_points + " точек — после переворота" : "") +
        (pl.table_newer ? ' <b style="color:' + C.orange + '">стол перезапомнен после скана — деталь могли переложить</b>' : "") :
      (m.scans || []).length ? "" : "нет скана детали";
    var c = pl && m.check, chk = m.checking, r = m.run, free = rd && !busy && !s.scan && !m.planning;
    $("rs-p-check").disabled = !free || !pl || !!chk;
    var h = "";
    if (chk) h = '<div class="rs-muted">Проверяю… ' + chk.pct + "%</div>" + bar(chk.pct);
    else if (c) {
      var col = c.worst === "ok" ? C.green : c.worst === "warn" ? C.orange : C.red;
      h = '<div style="color:' + col + '">' + (c.worst === "ok" ? "Проверка: путь в порядке ✓" : "Проверка: красных " + c.counts.bad +
        ", жёлтых " + c.counts.warn + (c.worst === "bad" ? " — запускать нельзя" : "")) + " (отступ " + c.away + " мм)</div>" +
        (c.issues || []).map(function (it) { return '<div style="color:' + (it[0] === "bad" ? C.red : C.orange) + '">' + esc(it[1]) + "</div>"; }).join("") +
        (c.body ? '<div class="rs-muted">корпус пистолета/камеры: до детали ≥ ' + c.body.min_part_mm + " мм, до стола ≥ " + c.body.min_table_mm + " мм</div>" : "");
    }
    guard($("rs-p-cres")).innerHTML = h;
    var away = $("rs-p-away").valueAsNumber;
    var sameAway = c && c.away === away;
    var okc = c && c.current && c.worst !== "bad" && sameAway && !locked;
    var why = r ? "" : !rd ? "подключите робота" : !pl ? "сначала «Траектория»" : !okc ? "сначала «Проверить»" : busy || s.scan ? "рука занята" : "";
    $("rs-p-air").disabled = !!why || !!r;
    $("rs-p-start").disabled = !!why || !!r || !(c && c.away === 0);
    $("rs-p-why").textContent = why || (c && c.away !== 0 && !r ? "покраска — после проверки с отступом 0" : "");
    var rs = pl && m.resume;
    $("rs-p-resume").style.display = rs && !r ? "" : "none";
    $("rs-p-resume").disabled = !!why || !okc || !rs || c.away !== rs.away;
    if (rs) $("rs-p-resume").textContent = (rs.air ? "Прогон" : "Покраска") + ": продолжить с точки " + rs.wp + " из " + rs.total;
    $("rs-p-pause").style.display = r && !r.paused && !r.verifying ? "" : "none";
    $("rs-p-cont").style.display = r && r.paused ? "" : "none";
    var tg = $("rs-paint-tag");
    if (r) tag(tg, r.air ? "info" : "warn", r.air ? "прогон" : "красит"); else { tg.className = ""; tg.textContent = ""; }
    guard($("rs-p-run")).innerHTML = r ? "<div>" + (r.air ? "Прогон в воздухе" + (r.away ? " (+" + r.away + " мм)" : "") : "Покраска") + ": " +
      (r.verifying ? "сверка детали со сканом…" : r.done + " / " + r.total + ", " + Math.round(r.elapsed_s || 0) + " с") +
      (r.verify && r.verify.matched ? " · деталь на месте (" + r.verify.shift_mm + " мм)" : "") +
      (r.air ? "" : " · клапан " + (r.valve ? "<b>открыт</b>" : "закрыт")) +
      (r.paused ? " — <b>пауза</b>" : "") + "</div>" + bar(r.total ? 100 * r.done / r.total : 0) : "";
  }
  root.addEventListener("change", function (e) {
    if (e.target.id === "rs-p-scan") render();
  });
  root.addEventListener("input", function (e) {
    if (e.target.id === "rs-p-away") render();
  });
  root.addEventListener("click", function (e) {
    var num = function (id) { return +$(id).value; };
    if (e.target.closest("#rs-p-set")) send("paint_settings", { standoff: num("rs-p-standoff"), fan: num("rs-p-fan"),
      overlap: num("rs-p-ov") / 100, speed: num("rs-p-speed") });
    if (e.target.closest("#rs-p-gset")) send("paint_gun", { x: num("rs-p-gx"), y: num("rs-p-gy"), z: num("rs-p-gz"),
      open_lead: num("rs-p-lo"), close_lead: num("rs-p-lc"), io_mode: $("rs-p-mode").value });
    if (e.target.closest("#rs-p-plan")) send("paint_plan", { scan: $("rs-p-scan").value || "" });
    if (e.target.closest("#rs-p-resume")) {
      var rr = ((state || {}).paint || {}).resume;
      if (rr && (rr.air || window.confirm("Продолжить ПОКРАСКУ с начала полосы, на которой остановились? Сначала сверка детали.")))
        send("paint_run", { air: rr.air ? 1 : 0, away: rr.away, resume: 1 });
    }
    if (e.target.closest("#rs-p-check")) {
      var away = $("rs-p-away");
      if (away.reportValidity() && Number.isFinite(away.valueAsNumber)) send("paint_check", { away: away.valueAsNumber });
    }
    if (e.target.closest("#rs-p-air")) {
      var c = ((state || {}).paint || {}).check;
      send("paint_run", { air: 1, away: c ? c.away : 0 });
    }
    if (e.target.closest("#rs-p-start") && window.confirm("ПОКРАСКА: рука пойдёт по траектории, клапан пистолета будет открываться на полосах.\n" +
        "Сначала — прогон в воздухе. Держите руку на «СТОП». Начать?")) send("paint_run", { air: 0, away: 0 });
  });

  function renderTile() {
    if (!tile) return;
    var s = state || {};
    tile.classList.toggle("rs-on", open);
    var moving = !!MOTION[s.state] || !!s.scan;
    var dot = s.state === "FAULT" || s.status === "error" ? C.red :
      s.status === "ready" ? (moving ? C.orange : C.green) : (s.status === "warming" || s.status === "connecting") ? C.orange : "#8b929d";
    var d = tile.querySelector(".rs-dot");
    if (d) d.style.background = dot;
  }

  function renderCoach() {
    var s = state || {}, sc = s.scan;
    if (!coachOn) return;
    var body = guard($("rc-body")), foot = guard($("rc-foot"));
    if (sc) {
      $("rc-title").textContent = sc.kind === "autocal" ? "Автокалибровка" : sc.kind === "dry" ? "Сухой прогон" :
        sc.kind === "object" ? "Скан детали" : "Скан";
      body.innerHTML = "<div><b>" + sc.phase_ru + "</b>" + (sc.row ? " · ряд " + sc.row + " из " + sc.rows : "") + "</div>" +
        '<div class="rs-muted">' + sc.done + " из " + sc.total + " · " + fmtTime(sc.elapsed_s) + "</div>" + bar(sc.total ? 100 * sc.done / sc.total : 0);
      foot.innerHTML = '<button class="rs-b small" data-open>Rawshan</button><button class="rs-b small danger" data-cmd="stop">СТОП</button>';
    } else {
      var r = s.result;
      $("rc-title").textContent = "Готово";
      body.innerHTML = r ? "Скан готов за " + fmtTime(r.seconds) + (r.p05_mm != null ? '<div class="rs-muted">90%: ' + r.p05_mm + " … " + r.p95_mm + " мм</div>" : "") : "Завершено.";
      foot.innerHTML = '<button class="rs-b small primary" data-open data-tab="results">Открыть результат</button>';
    }
  }

  function shownResult(s) {
    if (shownRun) for (var i = 0; i < runs.length; i++) if (runs[i].run === shownRun) return runs[i];
    return s.result || (runs.length ? runs[0] : null);
  }
  function renderResult(s) {
    var r = shownResult(s), box = $("rs-result");
    var key = r ? r.run + (r.heightmap || "") : "";
    if (box.getAttribute("data-key") === key) return;
    box.setAttribute("data-key", key);
    if (!r) { box.innerHTML = '<div class="rs-box"><div class="in rs-muted">Сканов ещё не было.</div></div>'; return; }
    if (r.error) { box.innerHTML = '<div class="rs-box"><div class="in rs-err">Скан ' + runDate(r.run) + ": " + r.error + "</div></div>"; return; }
    function kpi(id, label, value, sub) {
      return '<div class="rs-kpi"' + (id ? ' id="' + id + '"' : "") + '><div class="l">' + label + '</div><div class="v">' + value +
        '</div><div class="s">' + (sub || "&nbsp;") + "</div></div>";
    }
    box.innerHTML =
      '<div class="rs-rhead"><span class="d">Скан ' + runDate(r.run) + "</span>" +
      '<span class="rs-muted">' + (r.grid ? "сетка " + r.grid + " · " : "") + (r.frames ? r.frames + " кадров · " : "") +
      (r.seconds != null ? fmtTime(r.seconds) : "") + '</span><span style="flex:1"></span>' +
      (r.heightmap ? '<a class="rs-b small" data-report="run=' + encodeURIComponent(r.run) + '" href="#">Отчёт PDF</a>' : "") + "</div>" +
      '<div class="rs-kpis">' +
      kpi("rs-k-relief", "Неровность стены", r.p05_mm != null ? r.p05_mm + " … +" + r.p95_mm + " мм" : "—", "90% поверхности" + (r.std_mm != null ? " · std " + r.std_mm + " мм" : "")) +
      kpi("rs-k-layer", "Слой штукатурки", "…", "") +
      kpi("rs-k-mat", "Материал", "…", "") +
      kpi("rs-k-plumb", "Отвес (по роботу)", "…", "") +
      kpi("rs-k-area", "Площадь", "…", r.area_mm ? "центры кадров: " + (r.area_mm[0] / 10).toFixed(0) + "×" + (r.area_mm[1] / 10).toFixed(0) + " см" : "") +
      "</div>" +
      '<div id="rs-fill-warn"></div>' +
      (r.heightmap ?
        '<div class="rs-pair">' +
        '<div class="rs-box"><div class="h">Карта высот<span class="sp"></span>' + mapModeSeg() + '</div>' +
        '<div class="in" id="rs-map" data-src="run=' + encodeURIComponent(r.run) + '" data-shape="' + r.heightmap + "?v=" +
        encodeURIComponent(r.run) + '"></div></div>' +
        '<div class="rs-box"><div class="h">План штукатурки<span class="sp"></span><span style="font-weight:400;opacity:.85">мин. слой</span>' +
        '<span class="rs-seg"><button data-layer="2">2</button><button data-layer="5">5</button><button data-layer="10">10 мм</button></span>' +
        plumbSeg() + '</div>' +
        '<div class="in" id="rs-fill-img"><div class="rs-muted" style="padding:20px">Считаю…</div></div></div>' +
        "</div>" +
        trajBox("rs-traj", "run=" + encodeURIComponent(r.run)) + pointBox(r.run) +
        '<div class="rs-muted">Гипсовая штукатурка, ~0.85 кг на 1 л слоя. Плоскость готовой стены — параллельно средней плоскости скана ' +
        "(не по отвесу). Отвес считается по позам руки и замерам дистанции — верен, если основание робота стоит по уровню.</div>" : "");
    fillKey = "";
    if (r.heightmap) { loadFill(); showMap("rs-map"); loadTraj("rs-traj"); loadPointView(); }
  }
  // Accuracy check: click a detail on the map, the arm points the camera's cross at it (service: point_at)
  var pvMode = "detail", pointPick = null, pvData = null;
  function pointBox(run) {
    return '<div class="rs-box" style="margin-top:12px"><div class="h">Навести камеру на точку — проверка точности' +
      '<span class="sp"></span><span class="rs-seg"><button data-pvmode="shape">вся форма</button>' +
      '<button data-pvmode="detail">мелкие неровности</button></span></div>' +
      '<div class="in" id="rs-pv" data-run="' + esc(run) + '"><div class="rs-muted" style="padding:20px">Загружаю карту…</div></div>' +
      '<div class="in" id="rs-aim" style="padding-top:0"></div>' +
      '<div class="in" style="padding-top:0"><div class="rs-row" style="margin:0"><button class="rs-b" data-reloc="' + esc(run) +
      '">Робот переставлен — привязаться к этому скану</button><button class="rs-b small" data-reloctest="' + esc(run) +
      '" title="Робот стоит на месте, а расчёт делает вид, что его сдвинули на 40 см и повернули на 5°: проверка, что привязка ' +
      'находит именно это. Ничего не сохраняется">Проверить (виртуальный переезд)</button><span class="rs-muted">наведите камеру джогом на любую часть ' +
      'этой стены (~26 см, лучше где трещины или ребро): рука снимет 3 кадра (здесь, 13 см вправо и влево), вернётся и найдёт себя на карте (~30 с)' +
      '</span></div>' +
      '<div class="rs-row" style="margin:8px 0 0"><button class="rs-b primary" data-scanend="' + esc(run) + '">К концу скана</button>' +
      '<span class="rs-muted">камера едет туда, где скан закончился (последний кадр), с учётом привязки после переезда — оттуда ' +
      '«Максимальная область» в нужную сторону (шаг 2 на «Сканировании»)</span></div></div></div>';
  }
  function loadPointView(force) {
    var box = $("rs-pv");
    if (!box) return;
    page.querySelectorAll("[data-pvmode]").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-pvmode") === pvMode); });
    var key = box.getAttribute("data-run") + "/" + pvMode;
    if (!force && box.getAttribute("data-key") === key) return;
    box.setAttribute("data-key", key);
    fetch(API + "/mapview?run=" + encodeURIComponent(box.getAttribute("data-run")) + "&mode=" + pvMode, { cache: "no-store" })
      .then(function (x) { return x.json(); }).then(function (m) {
        if (!$("rs-pv") || $("rs-pv").getAttribute("data-key") !== key) return;
        if (m.error) { $("rs-pv").innerHTML = '<div class="rs-err" style="padding:20px">' + esc(m.error) + "</div>"; return; }
        pvData = m;
        drawPointView();
      })["catch"](function () {});
  }
  // the miss statistics of "point the camera at" (service: aim) + applying the correction
  function renderAim(a) {
    var box = $("rs-aim");
    if (!box) return;
    if (!a) { guard(box).innerHTML = ""; return; }
    var h = "";
    if (a.awaiting) h += '<div class="rs-tag warn" style="height:auto;white-space:normal;padding:4px 8px;margin-bottom:6px">' +
      "Рука навела камеру. Кликните на ЦВЕТНОЙ картинке камеры (верхняя половина) точно в деталь — сервис посчитает промах в мм</div>";
    if (a.n) {
      h += '<div class="rs-row" style="margin:0">' +
        '<span class="rs-tag info">проверок: ' + a.n + "</span>" +
        '<span class="rs-tag info">средний промах: ' + Math.abs(a.mean_du) + " мм " + (a.mean_du > 0 ? "вправо" : "влево") + ", " +
        Math.abs(a.mean_dv) + " мм " + (a.mean_dv > 0 ? "вверх" : "вниз") + "</span>" +
        '<span class="rs-tag info">разброс ' + a.sd_mm + " мм</span>" +
        (a.last ? '<span class="rs-muted">последний: ' + a.last.du + " / " + a.last.dv + " мм</span>" : "") + "</div>";
    }
    h += '<div class="rs-row" style="margin:6px 0 0">' +
      '<button class="rs-b small" data-cmd="aim_apply"' + (a.n >= 3 ? "" : " disabled") + '>Применить поправку</button>' +
      (a.correction_mm != null ? '<span class="rs-tag ok">поправка включена: ' + a.correction_mm + ' мм</span>' +
        '<button class="rs-b small" data-cmd="aim_reset">Сбросить</button>' : "") +
      '<span class="rs-muted">средний промах вычитается из всего: траектории, прогона, наведения (нужно ≥ 3 точки)</span></div>';
    guard(box).innerHTML = h;
  }
  function drawPointView() {
    var box = $("rs-pv"), m = pvData;
    if (!box || !m) return;
    var e = m.extent, W = e[1] - e[0], H = e[3] - e[2], run = box.getAttribute("data-run");
    var pk = pointPick && pointPick.run === run ? pointPick : null;
    var svg = '<svg viewBox="' + e[0] + " " + (-e[3]) + " " + W + " " + H + '" style="width:100%;display:block;cursor:crosshair;' +
      'border-radius:4px;background:#ddd"><image href="' + m.png_url + '" x="' + e[0] + '" y="' + (-e[3]) + '" width="' + W +
      '" height="' + H + '" preserveAspectRatio="none"/>';
    if (pk) {
      svg += '<g stroke="#ffd400" stroke-width="3"><line x1="' + (pk.u - 14) + '" y1="' + (-pk.v) + '" x2="' + (pk.u + 14) + '" y2="' + (-pk.v) +
        '"/><line x1="' + pk.u + '" y1="' + (-pk.v - 14) + '" x2="' + pk.u + '" y2="' + (-pk.v + 14) + '"/></g>' +
        '<circle cx="' + pk.u + '" cy="' + (-pk.v) + '" r="9" fill="none" stroke="#000" stroke-width="1.5"/>';
    }
    svg += "</svg>";
    box.innerHTML = svg + '<div class="rs-row" style="margin:8px 0 0">' +
      '<button class="rs-b warn" data-pointgo' + (pk ? "" : " disabled") + '>Навести камеру</button>' +
      '<span class="rs-muted">' + (pk ? "точка: вдоль стены " + pk.u + " мм, вверх " + pk.v + " мм" : "кликните по карте") + "</span></div>" +
      '<div class="rs-muted" style="margin-top:6px">Кликните по заметной детали — ребру выступа, ямке, трещине или крестику маркером на ' +
      "стене — и нажмите «Навести камеру». Рука поставит камеру на 26 см так, что жёлтый крестик смотрит в эту точку. " +
      "Крестик на детали — цепочка точная; промах в мм — её ошибка. Робот не должен был переезжать после скана.</div>";
  }
  function trajBox(id, q) {
    function seg(attr, vals, cur, unit) {
      return '<span class="rs-seg">' + vals.map(function (v, i) {
        return "<button data-" + attr + '="' + v + '"' + (v === cur ? ' class="on"' : "") + ">" + v + (i === vals.length - 1 ? " " + unit : "") + "</button>";
      }).join("") + "</span>";
    }
    return '<div class="rs-box" style="margin-top:12px"><div class="h">Траектория нанесения<span class="sp"></span>' +
      '<span style="font-weight:400;opacity:.85">полоса</span>' + seg("tw", [40, 60, 100], trajWidth, "мм") +
      '<span style="font-weight:400;opacity:.85;margin-left:8px">за проход до</span>' + seg("tp", [5, 10, 20], trajPass, "мм") + "</div>" +
      '<div class="in" id="' + id + '" data-src="' + q + '"><div class="rs-muted" style="padding:20px">Считаю…</div></div></div>';
  }
  function loadTraj(id) {
    var box = $(id);
    if (!box) return;
    page.querySelectorAll("[data-tw]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-tw") === trajWidth); });
    page.querySelectorAll("[data-tp]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-tp") === trajPass); });
    var key = box.getAttribute("data-src") + "&layer=" + fillLayer + "&width=" + trajWidth + "&pass_mm=" + trajPass + "&plumb=" + fillPlumb;
    if (box.getAttribute("data-key") === key) return;
    box.setAttribute("data-key", key);
    box.innerHTML = '<div class="rs-muted" style="padding:20px">Считаю траекторию…</div>';
    fetch(API + "/trajectory?" + key, { cache: "no-store" }).then(function (x) { return x.json(); }).then(function (t) {
      var b = $(id);
      if (!b || b.getAttribute("data-key") !== key) return;
      if (t.error) { b.innerHTML = '<div class="rs-err" style="padding:20px">' + esc(t.error) + "</div>"; return; }
      var tag = function (txt) { return '<span class="rs-tag info">' + txt + "</span>"; };
      b.innerHTML = '<div class="rs-row" style="margin:0 0 8px">' +
        tag(t.n_passes + " " + (t.n_passes === 1 ? "проход" : t.n_passes < 5 ? "прохода" : "проходов") + " · " + t.n_strokes + " мазков") +
        tag(t.lay_m + " м нанесения + " + t.travel_m + " м переездов") + tag("≈ " + fmtTime(t.time_s) + " при " + t.speed_mm_s + " мм/с") +
        tag(t.litres + " л") + tag("подача насоса до " + t.max_flow_l_min + " л/мин") +
        (t.relocalized ? '<span class="rs-tag warn">робот переставлен: привязка от ' + esc(t.relocalized) + "</span>" : "") +
        (t.in_base === true ? '<span class="rs-tag ok">в координатах робота</span>' :
          '<span class="rs-tag info" title="' + esc(t.in_base || "") + '">только по карте (нет калибровки камеры на руке)</span>') +
        '<span style="flex:1"></span>' +
        (t.in_base === true ? '<button class="rs-b small warn" data-trajdry="' + esc(key) +
          '" title="Рука ведёт камеру по мазкам на 26 см: жёлтый крестик должен идти по полосам плана. Робот не должен был ' +
          'переезжать после скана.">Прогон по стене</button> ' : "") +
        '<a class="rs-b small" href="' + t.json_url + '" download>Путь (JSON)</a></div>' +
        '<a href="' + t.png_url + '" target="_blank" rel="noopener"><img src="' + t.png_url + "?v=" + encodeURIComponent(key) + '" alt="Траектория"></a>' +
        '<div class="rs-muted" style="margin-top:4px">Полосы снизу вверх змейкой, зелёная точка — старт прохода, пунктир — переезд без материала. ' +
        "Толще «за проход» — в несколько проходов (каждый следующий после схватывания). Ширина, подача и скорость — условные, " +
        "до выбора инструмента. Время без схватывания между проходами.</div>";
    })["catch"](function () { var b = $(id); if (b && b.getAttribute("data-key") === key) { b.removeAttribute("data-key"); b.innerHTML = '<div class="rs-err" style="padding:20px">Не удалось посчитать</div>'; } });
  }
  function mapModeSeg() {
    return '<span class="rs-seg"><button data-mapmode="shape"' + (mapMode === "shape" ? ' class="on"' : "") + '>вся форма</button>' +
      '<button data-mapmode="detail"' + (mapMode === "detail" ? ' class="on"' : "") + '>мелкие неровности</button>' +
      '<button data-mapmode="3d"' + (mapMode === "3d" ? ' class="on"' : "") + '>3D</button></span>';
  }
  // --- 3D view of the heightmap (wall3d.js + three.js r147, loaded on first use) ---
  function load3d() {
    if (window.RawshanWall3D && window.THREE && THREE.OrbitControls) return Promise.resolve();
    if (loading3d) return loading3d;
    function one(src) {
      return new Promise(function (ok, bad) {
        var s = document.createElement("script");
        s.src = "/rawshan/static/" + src;
        s.onload = ok;
        s.onerror = function () { bad(new Error(src)); };
        document.head.appendChild(s);
      });
    }
    loading3d = one("vendor/three/three.min.js")
      .then(function () { return one("vendor/three/OrbitControls.js"); })
      .then(function () { return one("wall3d.js"); })["catch"](function (e) { loading3d = null; throw e; });
    return loading3d;
  }
  function seg3d() {
    return '<span class="rs-seg">' + [["height", "высоты"], ["thickness", "штукатурка"], ["relief", "мелкие"]].map(function (l) {
      return '<button data-layer3d="' + l[0] + '"' + (l[0] === layer3d ? ' class="on"' : "") + ">" + l[1] + "</button>";
    }).join("") + "</span>";
  }
  function show3d(id) {
    var box = $(id), key = box.getAttribute("data-src") + "&layer=" + fillLayer;
    box.setAttribute("data-3d", key);
    box.innerHTML = '<div class="rs-row" style="margin:0 0 8px">' + seg3d() + '<span style="flex:1"></span>' +
      '<span class="rs-muted">рельеф ×</span><input type="range" min="1" max="50" step="1" value="' + exag3d[layer3d] +
      '" data-exag3d style="width:110px"></div>' +
      '<div data-view3d><div class="rs-muted" style="padding:20px">Загружаю 3D…</div></div>' +
      '<div class="rs-muted" style="margin-top:4px">Левая кнопка мыши — вращать, колесо — приблизить, правая — сдвинуть. ' +
      "Высота усилена, чтобы миллиметры были видны глазом.</div>";
    Promise.all([load3d(), fetch(API + "/surface?" + key, { cache: "no-store" }).then(function (x) { return x.json(); })])
      .then(function (res) {
        var d = res[1], b = $(id);
        if (!b || b.getAttribute("data-3d") !== key || mapMode !== "3d") return;
        var host = b.querySelector("[data-view3d]");
        if (d.error) { host.innerHTML = '<div class="rs-err" style="padding:20px">' + esc(d.error) + "</div>"; return; }
        if (view3d) view3d.dispose();
        view3d = RawshanWall3D.mount(host, d, { layer: layer3d, exaggeration: exag3d[layer3d], height: 360 });
      })["catch"](function () {
        var b = $(id);
        if (b && b.getAttribute("data-3d") === key) b.querySelector("[data-view3d]").innerHTML =
          '<div class="rs-err" style="padding:20px">Не удалось открыть 3D</div>';
      });
  }
  function showMap(id) {
    var box = $(id);
    if (!box) return;
    page.querySelectorAll("[data-mapmode]").forEach(function (b) { b.classList.toggle("on", b.getAttribute("data-mapmode") === mapMode); });
    if (view3d) { view3d.dispose(); view3d = null; }   // one WebGL view at a time
    if (mapMode === "3d") { show3d(id); return; }
    if (mapMode === "shape") {
      var u = box.getAttribute("data-shape");
      box.innerHTML = '<a href="' + u + '" target="_blank" rel="noopener"><img src="' + u + '" alt=""></a>' +
        '<div class="rs-muted" style="margin-top:4px">Красное — бугры, синее — ямы относительно средней плоскости.</div>';
      return;
    }
    box.innerHTML = '<div class="rs-muted" style="padding:20px">Считаю мелкие неровности…</div>';
    var q = box.getAttribute("data-src");
    fetch(API + "/relief?" + q, { cache: "no-store" }).then(function (x) { return x.json(); }).then(function (f) {
      if (!$(id) || $(id).getAttribute("data-src") !== q || mapMode !== "detail") return;
      if (f.error) { $(id).innerHTML = '<div class="rs-err" style="padding:20px">' + f.error + "</div>"; return; }
      var u = f.png_url + "?v=" + f.v;
      $(id).innerHTML = '<a href="' + u + '" target="_blank" rel="noopener"><img src="' + u + '" alt=""></a>' +
        '<div class="rs-muted" style="margin-top:4px">Крупная форма (выпуклости, ступеньки, завал) убрана — видны ямки, бугорки, трещины ' +
        'и их кромки глубиной от ~0.3 мм и шириной до ~3 см. Сомневаетесь, стена это или сшивка? Снимите то же место ещё раз ' +
        'со сдвигом области: деталь стены останется на месте, след сшивки переедет вместе с краями кадров.</div>';
    })["catch"](function () {});
  }
  function setKpi(id, value, sub) {
    var k = $(id);
    if (k) { k.querySelector(".v").innerHTML = value; k.querySelector(".s").innerHTML = sub || "&nbsp;"; }
  }
  function loadFill() {
    var r = shownResult(state || {});
    page.querySelectorAll("[data-layer]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-layer") === fillLayer); });
    if (!r || !$("rs-fill-img")) return;
    var key = r.run + "/" + fillLayer + "/" + fillPlumb;
    if (key === fillKey) return;
    fillKey = key;
    setKpi("rs-k-layer", "…"); setKpi("rs-k-mat", "…");
    fetch(API + "/fill?run=" + encodeURIComponent(r.run) + "&layer=" + fillLayer + "&plumb=" + fillPlumb, { cache: "no-store" })
      .then(function (x) { return x.json(); })
      .then(function (f) {
        if (fillKey !== key || !$("rs-fill-img")) return;
        if (f.error) { $("rs-fill-img").innerHTML = '<div class="rs-err" style="padding:20px">' + f.error + "</div>"; return; }
        setKpi("rs-k-layer", f.t_min_mm + " … " + f.t_max_mm + " мм", "в среднем " + f.t_mean_mm + " мм");
        setKpi("rs-k-mat", f.litres + " л ≈ " + f.kg + " кг", f.kg_per_m2 + " кг/м²");
        var ka = $("rs-k-area"); if (ka) ka.querySelector(".v").innerHTML = f.area_m2 + " м²";
        var pl = f.plumb;
        if (pl && pl.lean_se_mm_per_m > 10) setKpi("rs-k-plumb", "—", "мало высоты (" + pl.span_up_mm + " мм) — точность ±" + Math.round(pl.lean_se_mm_per_m) + " мм/м");
        else if (pl) setKpi("rs-k-plumb", Math.abs(pl.lean_mm_per_m).toFixed(1) + " мм/м " + (pl.lean_mm_per_m > 0 ? "от" : "на") + " робота",
          "верх стены · ±" + pl.lean_se_mm_per_m + " мм/м (по " + pl.span_up_mm + " мм высоты)");
        else setKpi("rs-k-plumb", "—", "нужен скан в 2+ ряда");
        var warn = [];
        if (f.protrusion_cm2 > 0) warn.push('<span class="rs-tag warn">Выступы ' + f.protrusion_cm2 + " см²: тоньше " + f.min_layer_mm +
          " мм на ≤ " + f.protrusion_max_mm + " мм — срезать или принять тоньше (розовым)</span>");
        if (f.thick_cm2 > 0) warn.push('<span class="rs-tag warn">Толще ' + f.max_layer_mm + " мм: " + f.thick_cm2 + " см² — в два слоя</span>");
        if (f.not_wall_cm2 > 0) warn.push('<span class="rs-tag info">Не стена (край, проём, предмет): ' + f.not_wall_cm2 + " см² — исключено из плана</span>");
        if (f.levels && f.levels.length > 1) warn.push('<span class="rs-tag info">Уровни: ' + f.levels.map(function (L, i) {
          return (i ? "выступ " + (L.offset_mm > 0 ? "+" : "") + L.offset_mm + " мм" : "стена") + " (слой ~" + L.t_mean_mm + " мм)";
        }).join(", ") + " — каждый в свою плоскость; ребро " + Math.round(f.edge_cm2) + " см² — вручную</span>");
        if (f.h_p05_mm != null) setKpi("rs-k-relief", f.h_p05_mm + " … +" + f.h_p95_mm + " мм", "90% поверхности · std " + f.h_std_mm + " мм" +
          (f.not_wall_cm2 > 0 ? " · без краёв" : ""));
        $("rs-fill-warn").innerHTML = warn.length ? '<div class="rs-row" style="margin:0">' + warn.join("") + "</div>" : "";
        $("rs-fill-img").innerHTML = '<a href="' + f.png_url + '" target="_blank" rel="noopener"><img src="' + f.png_url + "?v=" +
          encodeURIComponent(key) + '" alt="Толщина слоя"></a>';
      })["catch"](function () {
        if (fillKey === key) { fillKey = ""; if ($("rs-fill-img")) $("rs-fill-img").innerHTML = '<div class="rs-err" style="padding:20px">Не удалось посчитать</div>'; }
      });
  }
  function renderHistory(force) {
    var box = $("rs-history");
    var key = runs.map(function (r) { return r.run; }).join(",") + "|" + (shownRun || "");
    if (!force && box.getAttribute("data-key") === key) return;
    box.setAttribute("data-key", key);
    if (!runs.length) { box.innerHTML = '<span class="rs-muted" style="padding:6px">Пока пусто.</span>'; return; }
    var cur = shownResult(state || {});
    box.innerHTML = runs.map(function (r) {
      return '<button class="rs-run' + (cur && cur.run === r.run ? " on" : "") + '" data-run="' + r.run + '"><b>' + runDate(r.run) + "</b><br>" +
        (r.grid ? "сетка " + r.grid + " · " : "") + (r.seconds != null ? fmtTime(r.seconds) : "") +
        (r.p05_mm != null ? "<br>" + r.p05_mm + " … +" + r.p95_mm + " мм" : r.error ? '<br><span class="rs-err">ошибка</span>' : "") + "</button>";
    }).join("");
  }
  function loadRuns() {
    fetch(API + "/runs", { cache: "no-store" }).then(function (r) { return r.json(); })
      .then(function (list) {
        runs = list || []; renderHistory(); renderResult(state || {});
        if (tab === "wall" && !wallBusy) renderWall();
      })["catch"](function () {});
  }

  function manualLive(s) {
    var cp = s.calib;
    if (!cp) return "";
    var travel = cp.travel_mm || 0, need = cp.need_travel_mm || 30, h = "";
    if (cp.kind === "distance") {
      h += '<div class="rs-sum">Джогом: <b>к стене и обратно</b> на 3–5 см, 2–3 раза.</div>';
      h += check(travel >= need, false, "Ход " + travel.toFixed(0) + " из " + need + " мм" + (cp.axis ? " (ось " + cp.axis + ")" : "")) + bar(100 * travel / need);
      var corrOk = cp.corr != null && Math.abs(cp.corr) >= cp.need_corr;
      h += check(corrOk, cp.corr != null && !corrOk, "Дистанция меняется вместе с ходом" + (cp.corr != null ? " (" + Math.abs(cp.corr).toFixed(2) + ")" : ""));
    } else {
      var isX = cp.kind === "x", second = cp.phase === "waiting_second_move";
      h += '<div class="rs-sum">' + (second ? "Короткий толчок <b>" + (isX ? "вправо" : "вверх") + "</b>." :
        "Джогом: <b>" + (isX ? "влево-вправо" : "вверх-вниз") + "</b> на 2–3 см.") + "</div>";
      h += check(travel >= need, false, "Ход " + travel.toFixed(0) + " из " + need + " мм" + (cp.axis ? " (ось " + cp.axis + ")" : "")) + bar(100 * travel / need);
      h += check(second, false, "Последнее движение — " + (isX ? "вправо" : "вверх"));
    }
    if (cp.n > 10 && !cp.single_axis) h += check(false, true, "Двигаются сразу несколько осей — одной кнопкой");
    return h;
  }

  function render() {
    var s = state || {};
    renderTile();
    if (s.result && s.result.run !== lastResultRun) {
      var fresh = lastResultRun !== null;   // the first state after page load is not "new"
      lastResultRun = s.result.run; shownRun = null; loadRuns();
      if (fresh && tab !== "results") { newResult = true; $("rs-new").classList.add("on"); }
      if (!open && coachOn) renderCoach();
    }
    if (!open) {
      if (s.scan && !coachOn) showCoach(true);
      renderCoach();
      return;
    }
    var ready = s.status === "ready";
    var calibrating = s.state === "CALIBRATING" || !!s.wall_step;
    var scanBusy = !!s.scan, holding = !!MOTION[s.state];
    var busy = scanBusy || holding;

    // top bar
    var st = { ready: "подключено", warming: "прогрев камеры…", connecting: "подключение…", error: "ошибка подключения",
               disconnected: "не подключено", offline: "нет связи с сервером" }[s.status] || (s.status || "—");
    $("rs-conn").textContent = scanBusy ? (s.scan.kind === "autocal" ? "автокалибровка" : s.scan.kind === "dry" ? "сухой прогон" :
      s.scan.kind === "object" ? "скан детали" : "скан") +
      " " + s.scan.done + "/" + s.scan.total : s.state === "FAULT" ? "ошибка удержания" : holding ? "удержание дистанции" : st;
    if (s.sim) $("rs-conn").textContent = "СИМУЛЯЦИЯ (" + s.sim + ") · " + $("rs-conn").textContent;
    $("rs-connect").style.display = ready ? "none" : "";
    $("rs-battery").style.display = s.on_battery ? "" : "none";
    $("rs-connect").disabled = s.status === "connecting" || s.status === "warming";
    $("rs-disconnect").style.display = ready ? "" : "none";
    $("rs-disconnect").disabled = busy;
    renderProcess(s, busy);

    // camera overlay
    $("rs-dist").innerHTML = (s.distance_mm != null ? cm(s.distance_mm) : "— см") + "<small>цель " + cm(s.target_mm || 260) + "</small>";
    renderLiveReach(s.live_reach);
    renderTrajWin(s.traj_view);
    renderAim(s.aim);
    var ob = $("rs-obstacle"); ob.textContent = s.obstacle || ""; ob.style.display = s.obstacle ? "block" : "none";
    var cs = $("rs-camstate");
    if (!ready) tag(cs, "info", s.status === "warming" ? "прогрев…" : "камера не подключена"); else { cs.className = ""; cs.textContent = ""; }

    // jog pad
    var wj = wallJog(s);
    $("jl-mode").innerHTML = wj ? "оси<br>стены" : "оси<br>базы";
    var labels = wj ? { up: "вверх", down: "вниз", left: "влево", right: "вправо", toward: "к стене", away: "от стены" } :
                      { up: "Z+", down: "Z−", left: "X−", right: "X+", toward: "Y+", away: "Y−" };
    Object.keys(labels).forEach(function (k) { $("jl-" + k).textContent = labels[k]; });
    var jogOk = ready && !busy;
    page.querySelectorAll("[data-jog]").forEach(function (b) { b.disabled = !jogOk; });
    if (!jogOk && jogTimer) stopJog();
    $("rs-jognote").textContent = !ready ? "Подключитесь, чтобы двигать руку отсюда." : busy ? "Рука занята (скан/удержание)." :
      wj ? "Держите кнопку — рука едет; отпустили — стоит." : "Пока нет калибровки — кнопки по осям базы робота.";
    page.querySelectorAll("[data-speed]").forEach(function (b) { b.classList.toggle("on", +b.getAttribute("data-speed") === jogSpeed); });

    // step 1: calibration
    var calOk = !!s.calibrated, dc = s.distance_cal, wx = s.wall_x, wy = s.wall_y;
    stepState($("rs-s1"), !ready ? "locked" : calOk ? "done" : "cur");
    var t1 = $("rs-s1-tag");
    if (scanBusy && s.scan.kind === "autocal") tag(t1, "warn", "идёт"); else if (calOk) tag(t1, "ok", "готово"); else { t1.className = ""; t1.textContent = ""; }
    guard($("rs-cal-sum")).innerHTML = calOk ?
      "К стене: <b>" + ax(dc, -dc.sign) + "</b> · вправо: <b>" + ax(wx, wx.sign) + "</b> · вверх: <b>" + ax(wy, wy.sign) + "</b>" +
      (dc.correlation != null && Math.abs(dc.correlation) < 0.85 ? ' <span class="rs-tag warn">точность низкая</span>' : "") :
      (s.saved_calibration ? 'Не откалибровано. Есть сохранённая от <b>' + s.saved_calibration.saved_at + "</b>." : "Не откалибровано.");
    var autoArmed = Date.now() < autoArmUntil;
    var ab = $("rs-auto");
    ab.disabled = !ready || busy || calibrating;
    ab.className = "rs-b wide " + (autoArmed ? "warn" : "primary");
    ab.textContent = autoArmed ? "Подтвердить: рука сдвинется на 15 мм" : (calOk ? "Автокалибровка заново" : "Автокалибровка");
    $("rs-load").disabled = !ready || busy || !s.saved_calibration;
    guard($("rs-autoprog")).innerHTML = scanBusy && s.scan.kind === "autocal" ?
      '<div class="rs-muted">Ось ' + (s.scan.done + 1) + " из 3: " + s.scan.phase_ru + "</div>" + bar(100 * s.scan.done / 3) : "";
    page.querySelectorAll('#rs-manual [data-cmd^="cal_"]').forEach(function (b) {
      var isAct = b.getAttribute("data-cmd") === "cal_confirm" || b.getAttribute("data-cmd") === "cal_cancel";
      b.disabled = !ready || busy || (isAct ? !calibrating : calibrating);
    });
    $("rs-man-act").style.display = calibrating ? "" : "none";
    if (calibrating) $("rs-manual").open = true;
    guard($("rs-man-live")).innerHTML = calibrating ? manualLive(s) : "";
    $("rs-man-ok").className = "rs-b " + (s.calib && s.calib.ok ? "success" : "primary");
    $("rs-save").disabled = !ready || !calOk || busy;
    var hs = $("rs-hold-state");
    tag(hs, s.state === "FAULT" ? "err" : holding ? "warn" : s.state === "READY" ? "ok" : "info",
      { IDLE: "нет калибровки", CALIBRATING: "калибровка", READY: "готово", RUNNING: "держит дистанцию", RECOVERING: "поиск стены",
        AVOIDING: "уход от препятствия", FAULT: "ошибка: " + (s.fault_reason || "") }[s.state] || (s.state || "—"));
    $("rs-hold").disabled = !ready || s.state !== "READY" || scanBusy;
    $("rs-reset").style.display = s.state === "FAULT" ? "" : "none";

    // step 2: area
    var c = s.corners || [null, null], planOk = !!s.plan;
    stepState($("rs-s2"), !ready || !calOk ? "locked" : planOk ? "done" : "cur");
    var t2 = $("rs-s2-tag");
    if (planOk) tag(t2, "ok", s.plan.cols + "×" + s.plan.rows); else { t2.className = ""; t2.textContent = ""; }
    [1, 2].forEach(function (n) {
      var btn = $("rs-c" + n);
      btn.disabled = !ready || !calOk || busy;
      btn.className = "rs-b" + (c[n - 1] ? " success" : (!c[0] && n === 1) || (c[0] && !c[1] && n === 2) ? " primary" : "");
      $("rs-c" + n + "s").textContent = c[n - 1] ? "задан — нажать ещё раз, чтобы переписать" : "не задан";
    });
    renderArea(s, ready && calOk && !busy);
    var rot = s.corner_rot_deg, rotEl = $("rs-rot");
    if (rot == null) {
      rotEl.style.display = "none";
    } else {
      var rotOk = rot <= (s.corner_rot_max || 2), deg = rot.toFixed(1).replace(".", ",") + "°";
      rotEl.style.display = "";
      rotEl.style.color = rotOk ? C.green : C.red;
      rotEl.textContent = rotOk ? "Поворот камеры от угла 1: " + deg + " ✓"
                                : "Поворот " + deg + " — верните ориентацию (допуск " + (s.corner_rot_max || 2) + "°)";
    }
    $("rs-shift").style.display = c[0] && c[1] ? "" : "none";
    var sm = s.shift_mm || [0, 0];
    $("rs-shift-tot").textContent = sm[0] || sm[1] ? "сейчас: вбок " + (sm[0] > 0 ? "+" : "") + sm[0] / 10 + " см, вверх " +
      (sm[1] > 0 ? "+" : "") + sm[1] / 10 + " см (макс. ±30)" : "";
    page.querySelectorAll("[data-shift]").forEach(function (b) { b.disabled = scanBusy; });
    page.querySelectorAll("[data-ov]").forEach(function (b) {
      b.classList.toggle("on", Math.abs(+b.getAttribute("data-ov") - (s.overlap || 0.65)) < 0.01);
      b.disabled = scanBusy;
    });
    var plan = s.plan;
    guard($("rs-plan")).innerHTML = s.plan_error ? '<span class="rs-err">' + s.plan_error + "</span>" :
      plan ? "Сетка <b>" + plan.cols + "×" + plan.rows + "</b> = " + plan.frames + " кадров · область <b>" + plan.span_x_mm + "×" +
        plan.span_y_mm + "</b> мм (по центру камеры) · ≈ <b>" + fmtTime(plan.estimate_s) + "</b>" :
        '<span class="rs-muted">Задайте оба угла.</span>';

    // reachability check of the scan route (inverse kinematics on the controller, the arm does not move)
    var rc = s.reach, reachHtml = "";
    if (rc) {
      if (rc.points) {
        var cell = 18, svgW = rc.cols * cell + 8, svgH = rc.rows * cell + 8, dotCol = { ok: C.green, warn: C.orange, bad: C.red };
        reachHtml += '<svg width="' + svgW + '" height="' + svgH + '" style="vertical-align:middle;margin-right:10px">';
        rc.points.forEach(function (p) {
          reachHtml += '<circle cx="' + (4 + p.x * cell + cell / 2) + '" cy="' + (svgH - 4 - p.y * cell - cell / 2) + '" r="6" fill="' +
            dotCol[p.s] + '"><title>Кадр ' + p.n + ": " + esc(p.why || "в порядке") + "</title></circle>";
        });
        reachHtml += "</svg>";
        reachHtml += rc.worst === "ok" ? '<span style="color:' + C.green + '">Досягаемость: все кадры в порядке ✓</span>' :
          '<span style="color:' + (rc.worst === "bad" ? C.red : C.orange) + '">Досягаемость: красных ' + rc.counts.bad +
          ", жёлтых " + rc.counts.warn + '</span><div class="rs-muted">' + esc(rc.reason || "") + "</div>";
      }
      if (rc.running) reachHtml += '<div class="rs-muted">' + (rc.running.kind === "check" ? "Проверка досягаемости" : "Подбор сдвига") +
        "… " + rc.running.pct + "%</div>";
      if (rc.shift) reachHtml += '<div class="rs-row"><span>Подсказка: ' + esc(rc.shift.text) + '</span><span style="flex:1"></span>' +
        '<button class="rs-b small" data-shift="' + rc.shift.dx + "," + rc.shift.dy + '">Сдвинуть</button></div>';
      if (rc.shift_none) reachHtml += '<div class="rs-muted">Сдвиг в пределах ±30 см не помогает — отметьте углы в другом месте или переставьте робота.</div>';
    }
    guard($("rs-reach")).innerHTML = reachHtml;

    // step 3: scan
    stepState($("rs-s3"), !ready || !planOk ? "locked" : scanBusy && s.scan.kind !== "autocal" ? "cur" : s.result ? "done" : "cur");
    var t3 = $("rs-s3-tag");
    if (scanBusy && s.scan.kind !== "autocal") tag(t3, "warn", s.scan.done + "/" + s.scan.total); else { t3.className = ""; t3.textContent = ""; }
    $("rs-dry").disabled = $("rs-scan").disabled = !ready || !planOk || busy;
    // long first move: the server asked for a second click -- make the button say so
    var cf = s.confirm;
    $("rs-dry").className = "rs-b" + (cf && cf.kind === "dry" ? " warn" : "");
    $("rs-dry").textContent = cf && cf.kind === "dry" ? (cf.reach ? "Подтвердить: есть красные кадры" : "Подтвердить: рука уедет на " + cf.dist_cm + " см") : "Сухой прогон";
    $("rs-scan").className = "rs-b wide " + (cf && cf.kind === "scan" ? "warn" : "primary");
    // look-ahead guard: the operator may accept a stop on a "protrusion" as part of the wall (a step at an angle)
    var gd = s.guard || {}, gr = $("rs-guard-row"), ghtml = "";
    if (gd.offer_cm && !busy) {
      ghtml = '<button class="rs-b small warn" data-cmd="guard_accept">Это часть стены (ступенька) — не останавливаться на выступах до ' +
        gd.offer_cm + ' см</button><span class="rs-muted">только если это не труба и не предмет: рука пройдёт над ним в ~' +
        Math.max(0, 26 - gd.offer_cm) + " см</span>";
    } else if (gd.raised) {
      ghtml = '<span class="rs-tag warn">порог выступа для этой области: ' + gd.cm + ' см</span><span class="rs-muted">новые углы — снова 6 см</span>';
    }
    gr.style.display = ghtml ? "" : "none";
    guard(gr).innerHTML = ghtml;
    var rsm = s.resumable;
    $("rs-resume-row").style.display = rsm && !busy ? "" : "none";
    $("rs-resume").disabled = !ready || busy;
    $("rs-resume").textContent = cf && cf.kind === "resume" ? "Подтвердить: рука уедет на " + cf.dist_cm + " см" :
      rsm ? "Продолжить скан (кадр " + (rsm.done + 1) + " из " + rsm.total + ")" : "Продолжить скан";
    $("rs-scan").textContent = cf && cf.kind === "scan" ? (cf.reach ? "Подтвердить: есть красные кадры" : "Подтвердить: рука уедет на " + cf.dist_cm + " см") : "Скан";
    var sc = s.scan;
    guard($("rs-progress")).innerHTML = sc && sc.kind !== "autocal" ?
      "<b style=\"color:#fff\">" + (sc.kind === "dry" ? "Сухой прогон" : sc.kind === "trajdry" ? "Прогон траектории" : sc.kind === "pointat" ? "Наведение на точку" : sc.kind === "reloc" ? "Привязка после переезда" : "Скан") + ": " + sc.phase_ru + "</b>" +
      (sc.row ? " · ряд " + sc.row + " из " + sc.rows : "") + " · " + (sc.kind === "dry" ? "точка " : "кадр ") + sc.done + " из " +
      sc.total + " · " + fmtTime(sc.elapsed_s) + bar(sc.total ? 100 * sc.done / sc.total : 0) +
      '<div class="rs-muted">Не сворачивайте вкладку — без связи со страницей рука остановится.</div>' :
      "Сухой прогон проезжает точки медленно, без съёмки — для проверки маршрута.";

    var last = s.result || (runs.length ? runs[0] : null);
    guard($("rs-last")).innerHTML = last && !(sc && sc.kind !== "autocal") ?
      '<div class="rs-last"><span class="rs-tag ' + (last.error ? "err" : "ok") + '">' + (s.result ? "Готов" : "Последний") + " · " +
      runDate(last.run) + "</span>" + (last.p05_mm != null ? '<span class="rs-muted">' + last.p05_mm + " … +" + last.p95_mm + " мм</span>" : "") +
      '<span style="flex:1"></span><button class="rs-b small primary" data-tab="results">Результаты &rarr;</button></div>' : "";
    renderResult(s);
    renderQuickLink(s, busy);
    renderTools(s, busy);
    renderDemo(s, ready, busy);
    guard($("rs-msgs")).innerHTML = (s.messages || []).slice(-8).reverse().map(function (m) {
      return '<div class="rs-msg ' + m.level + '">' + m.t + "  " + String(m.text).replace(/</g, "&lt;") + "</div>";
    }).join("") || '<span class="rs-muted">—</span>';
  }

  // --- «Демо»: две точки, ход по суставам туда-обратно (rawshan/station/demo.py) ---------------------
  var demoSet = { speed: 60, acc: 150, cycles: 3 }, demoInit = false;   // demoInit: the limits the ranges were set for
  try { var ds = JSON.parse(localStorage.getItem("rawshan.demo") || "null"); if (ds) demoSet = ds; } catch (e) {}
  function demoSave() { try { localStorage.setItem("rawshan.demo", JSON.stringify(demoSet)); } catch (e) {} }
  function xyz0(p) { return p ? p.map(function (v) { return Math.round(v); }).join(", ") : "не задана"; }
  function renderDemo(s, ready, busy) {
    var d = s.demo;
    if (!d) return;
    var limKey = JSON.stringify(d.limits);
    if (demoInit !== limKey) {                         // ranges from the server (the robot's own limits once connected)
      var first = demoInit === false;
      demoInit = limKey;
      [["spd", "speed"], ["acc", "acc"]].forEach(function (k) {
        var r = $("rs-demo-" + k[0]), lim = d.limits[k[1]];
        r.min = lim[0]; r.max = lim[1]; r.step = k[1] === "speed" ? 5 : 10;
        r.value = Math.max(lim[0], Math.min(lim[1], demoSet[k[1]]));
        demoSet[k[1]] = +r.value;
        $("rs-demo-" + k[0] + "v").textContent = r.value;
        $("rs-demo-" + k[0]).title = "до " + lim[1] + (d.robot && d.robot[k[1]] ? " — предел контроллера" : " — заводской потолок");
      });
      if (first) $("rs-demo-cyc").value = demoSet.cycles;
    }
    var run = d.run, pts = d.points || [], free = ready && !busy && !run;
    $("rs-demo-a").textContent = xyz0(pts[0]);
    $("rs-demo-b").textContent = xyz0(pts[1]);
    page.querySelectorAll("[data-demo-pt]").forEach(function (b) {
      b.disabled = !free;
      b.className = "rs-b" + (pts[+b.getAttribute("data-demo-pt") - 1] ? " success" : "");
    });
    $("rs-demo-goa").disabled = !free || !pts[0];
    $("rs-demo-gob").disabled = !free || !pts[1];
    var g = d.geometry;
    $("rs-demo-geo").textContent = g ? "A↔B: " + (g.dist_mm / 10).toFixed(1) + " см по прямой, J" + (g.joint + 1) + " поворачивается на " +
      Math.round(g.sweep_deg) + "°" : "";
    if (d.robot && d.robot.speed) $("rs-demo-geo").textContent += (g ? " · " : "") + "предел робота: " + Math.round(d.robot.speed) +
      "°/с, " + (d.robot.acc ? Math.round(d.robot.acc) + "°/с²" : "ускорение не прочитано");
    $("rs-demo-start").disabled = !free || !g;
    $("rs-demo-stop").disabled = !run;
    tag($("rs-demo-tag"), run ? "ok" : g ? "info" : "info", run ? (run.single ? "едет к точке" : "идёт") : g ? "готово" : "нет точек");
    guard($("rs-demo-run")).innerHTML = !run ? (ready ? "" : '<span class="rs-muted">Подключитесь к роботу.</span>') :
      run.single ? '<span class="rs-muted">Едет к точке…</span>' :
      '<div class="rs-row" style="margin:0"><span class="rs-demo-big">ход ' + run.leg + " из " + run.legs + "</span>" +
      (run.last_s != null ? '<span class="rs-muted">прошлый ход ' + run.last_s.toFixed(2) + " с</span>" : "") + "</div>" + bar(100 * (run.leg - 1) / run.legs);
    var L = d.last;
    guard($("rs-demo-last")).innerHTML = !L ? "" :
      '<div class="rs-last" style="flex-direction:column;align-items:flex-start;gap:2px">' +
      '<div><span class="rs-tag ' + (L.interrupted ? "warn" : "ok") + '">' + (L.interrupted ? "прервано" : "готово") + "</span> " +
      L.legs + " ходов при " + L.speed + "°/с, " + L.acc + "°/с²</div>" +
      '<div>Один ход: лучший <b>' + L.best_s.toFixed(2) + " с</b>, средний " + L.avg_s.toFixed(2) + " с</div>" +
      "<div>Кончик: <b>" + (L.dist_mm / 10).toFixed(0) + " см</b> по прямой, в среднем <b>" + L.tip_mm_s + " мм/с</b> (" +
      (L.tip_mm_s * 3.6 / 1000).toFixed(1) + " км/ч)</div>" +
      "<div>J" + L.joint + ": <b>" + L.sweep_deg + "°</b> за ход, в среднем <b>" + L.joint_deg_s + "°/с</b></div></div>";
  }
  root.addEventListener("input", function (e) {
    var id = e.target.id;
    if (id === "rs-demo-spd" || id === "rs-demo-acc") {
      $(id + "v").textContent = e.target.value;
      demoSet[id === "rs-demo-spd" ? "speed" : "acc"] = +e.target.value; demoSave();
    } else if (id === "rs-demo-cyc") { demoSet.cycles = Math.max(1, Math.min(50, +e.target.value || 1)); demoSave(); }
  });
  root.addEventListener("click", function (e) {
    var pt = e.target.closest("[data-demo-pt]");
    if (pt && !pt.disabled) { send("demo_point", { n: +pt.getAttribute("data-demo-pt") }); return; }
    var go = e.target.closest("[data-demo-go]");
    if (go && !go.disabled) {
      var n = +go.getAttribute("data-demo-go");
      if (window.confirm("Рука поедет к точке " + (n === 1 ? "A" : "B") + " по суставам (30°/с). Путь свободен?")) send("demo_go", { n: n });
      return;
    }
    if (e.target.closest("#rs-demo-start") && !$("rs-demo-start").disabled) {
      if (window.confirm("Демо: " + demoSet.cycles + " × A↔B, суставы " + demoSet.speed + "°/с, ускорение " + demoSet.acc +
          "°/с².\nРука поедет быстро и широко. Людей и предметов в зоне руки нет? Рука на «СТОП».")) {
        send("demo_start", { cycles: demoSet.cycles, speed: demoSet.speed, acc: demoSet.acc });
      }
    }
  });

  var pollTimer = null;
  function poll() {
    clearTimeout(pollTimer);
    fetch(API + "/state", { cache: "no-store" }).then(function (r) { return r.json(); })
      .then(function (s) { state = s; render(); })
      ["catch"](function () { state = { status: "offline" }; render(); })
      .then(function () { pollTimer = setTimeout(poll, (open || coachOn) ? 300 : 1500); });
  }

  // Heartbeat: the server stops the arm if this goes quiet while it drives the arm.
  setInterval(function () { fetch(API + "/heartbeat", { method: "POST" })["catch"](function () {}); }, 1000);

  function attach() { document.body.appendChild(root); setTab("scan"); placeTile(); poll(); }
  if (document.body) attach(); else document.addEventListener("DOMContentLoaded", attach);
})();
