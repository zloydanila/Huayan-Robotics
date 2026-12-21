/* Operator panel with a local DOM stub. No network, server, controller or timers. */
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const read = file => fs.readFileSync(path.join(__dirname, "../apps/mill/static", file), "utf8");
const html = read("index.html"), nodes = {};
const noop = () => {};
for (const [, id] of html.matchAll(/\bid="([^"]+)"/g)) {
  nodes[id] = {dataset:{}, style:{}, classList:{toggle:noop}, querySelectorAll:() => [],
    addEventListener(type, fn) { this["on"+type] = fn; }, reportValidity:() => true};
}
const calc = nodes["servo-calc"], period = nodes["servo-period"];
period.value = "10";
nodes["material-frame"].hidden = true;
nodes.lift.value = "10";
const m = {mode:"servo", program:"part.nc", ucs:[0,0,0], zero:[0,0,0],
  check:{program:"part.nc", digest:"abc", worst:"ok", counts:{bad:0,warn:0}, marks:[]}};
const state = {status:"ready", machine:m}, sent = [], prompts = [];
let clickHandler, allow = true;
const starts = [];
const fills = [];
const canvas = {clearRect:noop, fillText:noop, beginPath:noop, arc:noop, stroke:noop,
  fillRect() { fills.push(this.fillStyle); }};
nodes["sf-canvas"].getContext = () => canvas;
const document = {getElementById:id => nodes[id], querySelectorAll:() => [], querySelector:() => ({}),
  addEventListener(name,fn) { if (name === "click") clickHandler = fn; },
  createElement:() => ({}), head:{appendChild:noop}, body:{classList:{toggle:noop}}};
const window = {addEventListener:noop, crypto:{getRandomValues:a => a}, MillPrep:() => ({render:noop,quality:noop,outline:noop,canStartExtension:()=>true,canStartReuse:p=>!!p.scan.quality.can_rescan}),
  confirm(text) { prompts.push(text); return allow; }};
let poll;
const ctx = {window, document, console, AbortController, setTimeout:fn => fn(), clearTimeout:noop,
  setInterval(fn) { if (fn.name === "poll") poll = fn; },
  async fetch(url, opt) {
    if (url.includes("/cmd/surface_")) starts.push([url,JSON.parse(opt.body)]);
    if (url === "/mill/api/cmd/run") sent.push(JSON.parse(opt.body));
    const data = url === "/mill/api/state" ? state : url === "/mill/api/programs" ? [] :
      {ok:true, name:"part.nc", digest:"abc", stats:{moves:1}};
    return {json:() => data};
  }};
vm.runInNewContext(read("mill.js"), ctx);
const settle = () => new Promise(resolve => setImmediate(resolve));
function choose(el, val) { el.value = val; el.onchange(); }
async function click(id) {
  assert.equal(nodes[id].disabled, false);
  const before = sent.length;
  nodes[id].onclick();
  await settle();
  await poll();
  assert.equal(sent.length, before + 1);
  return sent.at(-1);
}

(async () => {
  await settle();
  await poll();
  assert.equal(calc.value, "standard");
  assert.equal(nodes["build-warning"].hidden, false);
  m.build = {version:"S18.4",revision:"e9cd0f0e",servo_stride:10};
  await poll();
  assert.equal(nodes["build-warning"].hidden, false);
  m.build = {version:"S18.5",revision:"d4eea00e",servo_stride:10};
  await poll();
  assert.equal(nodes["build-warning"].hidden, false);
  m.build = {version:"S18.6",revision:"7df9ebdd",servo_stride:10};
  await poll();
  assert.equal(nodes["build-warning"].hidden, false);
  m.build = {version:"S18.7",revision:"5531a044",servo_stride:10};
  await poll();
  assert.equal(nodes["build-warning"].hidden, false);
  m.build = {version:"S18.8",revision:"1c8613ed",servo_stride:10};
  await poll();
  assert.equal(nodes["build-warning"].hidden, false);
  m.build = {version:"S18.9",revision:"a1b2c3d4",servo_stride:10};
  m.check.timing = {ik_calls:48,ik_s:1,model:{verified:48,calls:480,full:false}};
  await poll();
  assert.equal(nodes["build-warning"].hidden, true);
  assert.match(nodes["mill-build"].textContent, /S18\.9.*a1b2c3d4.*E10-L/);
  assert.match(nodes["check-res"].innerHTML, /48.0 запросов.*сверено 48 из 480/);
  assert.doesNotMatch(nodes["check-res"].innerHTML, /четвертью подачи/);
  assert.equal((await click("b-air")).servo_fast, undefined);
  choose(calc, "fast");
  for (const id of ["b-air", "b-air", "b-start", "b-from"]) {
    nodes["from-line"].value = "7";
    const job = await click(id);
    assert.deepEqual([job.period_ms, job.servo_fast, job.expected.mode], [10,true,"servo"]);
    assert.equal(job.lift, id === "b-air" ? 10 : 0);
    if (id !== "b-air") assert.match(prompts.at(-1), /Ускоренный расчёт/);
  }
  assert.equal(sent.at(-1).from_line, 7);
  for (const value of ["20","40"]) {
    choose(calc, "fast");
    choose(period, value);
    assert.equal(nodes["servo-calc-row"].hidden, true);
    assert.equal((await click("b-air")).servo_fast, undefined);
    choose(period, "10");
    assert.equal(calc.value, "standard");
  }
  choose(calc, "fast");
  m.mode = "queue";
  await poll();
  const queued = await click("b-air");
  assert.equal(queued.period_ms, undefined);
  assert.equal(queued.servo_fast, undefined);
  m.mode = "servo";
  m.run = {servo:{period_ms:10, servo_fast:true, min_buffer_points:83, phase:"running"}};
  await poll();
  assert.ok(calc.disabled && period.disabled);
  assert.equal(calc.value, "fast");
  assert.match(nodes.run.innerHTML, /ускоренный расчёт.*83 точ.*830 мс/);
  m.last_servo_error = {...m.run.servo, min_buffer_points:0, reason:"stop",
    ik:{mode:"full",requests:38,interpolated:243,mean_ms:20.8,full_per_s:48.1,reason:"Изменение поправки"}};

  m.run = null;
  await poll();
  assert.match(nodes["servo-reason"].textContent, /ускоренный расчёт.*0 точ/);
  assert.match(nodes["servo-reason"].textContent, /контроллер в каждой точке.*48.1 запросов.*Изменение поправки/);
  assert.equal(calc.value, "standard"); // observing another client's run cannot opt us in
  m.check.worst = "bad";
  m.check.counts.bad = 1;
  m.resume_at = {program:m.program, lift:10, line:7};
  choose(calc, "fast");
  assert.ok(nodes["b-air"].disabled && nodes["b-start"].disabled && nodes["b-from"].disabled);
  assert.match(nodes["check-res"].innerHTML, /устраните красные точки/);
  const before = sent.length;
  nodes["b-air"].onclick();
  nodes["b-from"].onclick();
  assert.equal(sent.length, before);
  choose(calc, "standard");
  assert.equal((await click("b-air")).force, 1);
  m.surface = {mode:"scan", views:13, missing:3, x:[0,5], y:[0,5], z:[[null,null],[null,1]],
    error:"По скану рисунок заходит за край материала", scan:{quality:{conflict:13,zones:[],
      material_edge:{blocked:true,mask:["34","10"]}}}};
  clickHandler({target:{closest:() => ({getAttribute:() => "surface"})}});
  assert.equal(nodes["sf-title"].textContent, "Проверьте край заготовки");
  assert.doesNotMatch(nodes["sf-info"].textContent, /Кадры расходятся/);
  assert.deepEqual(fills.slice(-4,-1), ["#fa3e52","#f28ec4","#7862a6"]);
  assert.equal(nodes["sf-edge-key"].hidden, false);
  assert.ok(nodes["sf-apply"].hidden && nodes["sf-control"].hidden);
  const quality = m.surface.scan.quality;
  quality.edge_error = "Пример незавершённой оценки края";
  quality.interrupted = {phase:"scan", label:"Съёмка кадра 0", reason:"Нет сигнала от вкладки 2.31 с"};
  m.surface.error = "Обход прерван";
  await poll();
  assert.equal(nodes["sf-title"].textContent, "Обход прерван");
  assert.match(nodes["sf-info"].textContent, /Съёмка кадра 0/);
  assert.match(nodes["sf-warning"].textContent, /2.31 с/);
  delete quality.interrupted;
  quality.stitch = {shift_blocked:true};
  m.surface.error = "Для кадра 7 нужна поправка Z +6.639 мм";
  await poll();
  assert.match(nodes["sf-title"].textContent, /поправка Z/);
  assert.match(nodes["sf-warning"].textContent, /6.639/);
  assert.ok(nodes["sf-apply"].hidden && nodes["sf-control"].hidden);
  delete quality.stitch;
  m.surface.error = quality.edge_error;
  await poll();
  assert.equal(nodes["sf-title"].textContent, "Не удалось отделить деталь от фона");
  delete quality.edge_error;
  m.surface.scan.quality.material_edge = null;
  m.surface.error = "В полосе реза узлы с расхождением кадров";
  await poll();
  assert.equal(nodes["sf-edge-key"].hidden, true);
  assert.match(nodes["sf-info"].textContent, /Кадры расходятся/);
  m.surface.rev = 777;
  nodes["walk-height"].value = "70";
  for (const extension of ["survey","rescan","touch"]) {
    const touch = extension === "touch";
    m.surface.guide = {extension,control:touch,scan:!touch,rescan:extension==="rescan",
      clearance:20,corner_ids:[4,3],start:[1,2,3],active:false,index:0,
      stops:touch ? [["contact",[35,35,0]],["contact",[15,35,0]]] : [["frame",[25,33,150]]]};
    const count = starts.length;
    await poll();
    assert.equal(nodes["walk-start"].disabled,false);
    allow = false;
    nodes["walk-start"].onclick();
    assert.match(prompts.at(-1),/за границами UCS/);
    if (touch) assert.match(prompts.at(-1), /4 → 3/);
    assert.equal(starts.length,count);
    allow = true;
    nodes["walk-start"].onclick();
    await settle();
    assert.equal(starts.length,count+1);
    assert.deepEqual(starts.at(-1),["/mill/api/cmd/surface_extend_start",{rev:777,owner:1}]);
  }
  const p = m.surface, count = starts.length;
  delete p.guide;
  p.rev++;
  p.scanning = true;
  p.views = 0;
  p.scan.reuse = {frames:0,added:0,reason:"",pending:true};
  await poll();
  assert.match(nodes["sf-title"].textContent,/Пересчитываю снятые кадры в новой UCS/);
  assert.match(nodes["sf-info"].textContent,/камера не запускается/);
  assert.ok(nodes["sf-apply"].hidden && nodes["sf-scan"].hidden);
  assert.match(nodes["jog-note"].textContent,/Пересчёт кадров/);
  assert.equal(starts.length,count);
  p.scanning = false;
  p.views = 11;
  p.scan.reuse = {frames:11,added:0,reason:"",clearance:36};
  const q = p.scan.quality;
  q.can_rescan = true;
  q.extra = [{x:2,y:3}];
  p.guide = {scan:true,rescan:true,reuse:true,clearance:36,start:[0,0,36],active:false,index:0,
    stops:["lift","across","tilt","frame","dock","lower"].map(k=>[k,[2,3,150]])};
  await poll();
  assert.equal(starts.length,count);
  assert.equal(nodes["walk-start"].disabled,false);
  assert.match(nodes["sf-title"].textContent,/Досъёмка после расширения/);
  assert.equal(nodes["sf-reuse-key"].hidden,false);
  assert.ok(fills.includes("#91d5ff"));
  assert.match(nodes["walk-list"].innerHTML,/Отход Z\+.*Переход.*Наклон.*Кадр.*Возврат.*Спуск Z/);
  assert.doesNotMatch(nodes["walk-list"].innerHTML,/undefined/);
  assert.match(nodes["walk-summary"].textContent,/кадры — 1.*36 мм.*вручную/);
  assert.match(nodes["walk-start"].textContent,/Запустить досъёмку/);
  q.can_rescan = false;
  await poll();
  assert.ok(nodes["walk-start"].disabled);
  q.can_rescan = true;
  await poll();
  allow = false;
  nodes["walk-start"].onclick();
  assert.match(prompts.at(-1),/кадров в плане — 1.*маршрут, высоту.*Шпиндель выключен/is);
  assert.equal(starts.length,count);
  allow = true;
  nodes["walk-start"].onclick();
  await settle();
  assert.equal(starts.length,count+1);
  assert.deepEqual(starts.at(-1),["/mill/api/cmd/surface_start",{rev:778,owner:1}]);
  delete p.guide;
  p.views++;
  p.scan.reuse.added = 1;
  p.error = "";
  p.applicable = true;
  q.can_rescan = false;
  await poll();
  assert.ok(!nodes["sf-apply"].hidden);
  assert.equal(nodes["sf-title"].textContent,"Карта Z пересчитана");
  assert.ok(nodes["sf-reuse-key"].hidden);
  assert.ok(nodes["walk-preview"].hidden);
  assert.equal(starts.length,count+1); // no automatic surface_apply
  console.log("ServoEsJ and scan panel OK");
})().catch(err => {console.error(err); process.exitCode = 1;});
