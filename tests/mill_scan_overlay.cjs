/* Run the panel's real Ferret overlay against a canvas recorder. */
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const read = file => fs.readFileSync(path.join(__dirname, "../apps/mill/static", file), "utf8");
const nodes = {}, lines = [], images = [];
const noop = () => {};
const make = () => ({parentElement:{after:noop}, replaceChildren:noop,
  getContext:()=>({clearRect:noop, fillRect:noop, closePath:noop, setLineDash:noop, fillText:noop, beginPath:noop, stroke:noop,
    moveTo:(...xy)=>lines.push(["start", ...xy]), lineTo:(...xy)=>lines.push(["end", ...xy])})});
for (const [, id] of read("index.html").matchAll(/\bid="([^"]+)"/g)) nodes[id] = make();
const ctx = {canvas:{width:720,height:440}, drawImage:ink=>images.push(ink)};
const sent = [], prompts = [];
let accepted = false;
const window = {confirm:text=>{prompts.push(text); return accepted;}};
vm.runInNewContext(read("prep.js"), {document:{getElementById:id=>nodes[id],createElement:make},window});
const prep = window.MillPrep({send:(...args)=>sent.push(args)});
const program = {ok:true, digest:"abc", thinned:1, cut_bounds:[[0,0],[10,10]], paths:[
  {kind:"rapid",pts:[[80,5],[0,0]]}, {kind:"cut",pts:[[0,0],[10,10]]}]};
const p = {digest:"abc",x:[20,25,30], y:[10,15,20], views:11, scan:{quality:{path_nodes:9,
  state:"blocked",coverage:66.67, measured:6, weak:0, single:0, conflict:1, zones:[], extra:[],
  material_edge:{blocked:true, off_band:2, kerb_band:1, bounds_mm:[20,10,30,15]}}}};
prep.render({},program,false);
lines.length = 0;
nodes["sf-outline"].checked = true;
const draw = (z=[20,10,0])=>prep.outline(ctx,p,z,16,6);
draw();
assert.deepEqual(lines, [["start",76,46],["end",108,34]]);
draw();
assert.equal(images[0], images[1]);
draw([25,10,0]);
assert.notEqual(images[1], images[2]);
assert.deepEqual(lines[2],["start",92,46]);
p.digest = "other";
draw();
assert.ok(nodes["sf-outline-row"].hidden);
p.digest = "abc";
program.thinned = 2;
draw();
assert.ok(nodes["sf-outline-row"].hidden);
program.thinned = 1;
nodes["sf-outline"].checked = false;
draw();
assert.equal(images.length,3);
prep.quality(p,true);
assert.match(nodes["sf-quality-note"].textContent, /X 20,0…30,0.*Y 10,0…15,0.*ниже материала 2.*у кромки 1/);
assert.ok(nodes["sf-rescan"].hidden);
const small = {...p, views:2, scan:{quality:{...p.scan.quality, measured:51, path_nodes:51,
  coverage:100, single:51, consistent:51, conflict:0, material_edge:null, stitch:{connected:false}}}};
prep.quality(small,true);
assert.match(nodes["sf-coverage"].textContent, /Нет общего перекрытия/);
assert.doesNotMatch(nodes["sf-coverage"].textContent, /без расхождений/i);
Object.assign(small.scan.quality, {single:1,stitch:{connected:true}});
prep.quality(small,true);
assert.match(nodes["sf-coverage"].textContent, /Повторно измерено 50 из 51 · без расхождений 50/);
Object.assign(small.scan.quality, {conflict:94, stitch:{connected:true,shift_blocked:true, max_shift_frame:7,
  max_shift_mm:6.63882,shift_limit_mm:3,limit_mm:.5,peak_mm:12.257,worst:{frames:[2,5],x:15,y:232.61}}});
prep.quality(small,true);
assert.match(nodes["sf-quality-note"].textContent, /кадра №7.*6,64.*3,0.*Локальный разброс.*12,257.*2 и 5/);
console.log("Ferret cut preview, overlap and edge counts OK");

// The proposal stays bound to the reviewed revision. The operator must explicitly
// accept, and neither a sparse preview nor a partial measurement can enable it.
const q = p.scan.quality, zero = [20,10,-.125], button = nodes["sf-fit-apply"];
const plot = nodes["sf-fit-plot"], card = nodes["sf-fit"];
const fit = {status:"offer", reason:"Проверьте границы", zero, target:[20,15.12345678],
  delta:[0,5.12345678], bounds:[20,10,30,20], inside_ucs:true, total:8,
  missing:0, single:0, conflicts:0, corners:[[15,5],[35,5],[35,30],[15,30]],
  grid:{x:[15,20,25,30,35],y:[5,10,15,20,25,30],mask:["22222","33333","11111","11111","11111","11111"]}};
p.rev = 1234;
p.error = "Область реза у кромки";
q.placement = fit;
const show = (free=true, origin=zero) => prep.quality(p,free,origin);
Object.assign(nodes["sf-fit-canvas"], {width:1120,height:580});
lines.length = 0;
show();
assert.ok(!button.disabled && !button.hidden && !card.hidden && !plot.hidden);
assert.match(nodes["sf-fit-delta"].textContent, /ΔY \+5,12/);
assert.match(nodes["sf-fit-target"].textContent, /15,123/);
assert.equal(lines.length, 12); // Four UCS corners and exactly one cut in each panel.
const before = lines[4], after = lines[10], scale = (lines[5][1]-before[1])/10;
assert.ok(scale > 0);
assert.ok(Math.abs((before[2]-lines[5][2])/10-scale) < 1e-8);
assert.ok(Math.abs(after[1]-before[1]-560) < 1e-8);
assert.ok(Math.abs((before[2]-after[2])-scale*fit.delta[1]) < 1e-8);
show();
assert.equal(lines.length, 12);
p.rev++;
show();
assert.equal(lines.length, 24);
button.onclick();
assert.equal(sent.length,0);
assert.match(prompts.at(-1), /Z остаётся -0,125.*Робот не двинется/);
assert.match(prompts.at(-1), /Повторите скан/);
accepted = true;
button.onclick();
assert.equal(sent.length,1);
assert.deepEqual(JSON.parse(JSON.stringify(sent[0])),["surface_shift",{rev:1235,x:20,y:15.12345678}]);
assert.ok(button.disabled);
for (const test of [{status:"preview"}, {inside_ucs:false}, {missing:1}, {single:1}, {conflicts:1}]) {
  q.placement = {...fit,...test};
  show();
  assert.ok(!plot.hidden && button.hidden && button.disabled);
  assert.equal(button.onclick,null);
}
q.placement = {status:"unavailable",reason:"Нужен новый скан"};
show();
assert.ok(!card.hidden && plot.hidden && button.hidden);
assert.match(nodes["sf-fit-reason"].textContent,/Нужен новый скан/);
q.placement = fit;
show(false);
assert.ok(button.disabled);
show(true,[20,10,0]);
assert.ok(button.disabled && plot.hidden);
program.thinned = 2;
show();
assert.ok(button.disabled && plot.hidden);
program.thinned = 1;
p.digest = "mismatch";
show();
assert.ok(button.disabled && plot.hidden);
p.digest = "abc";
p.guide = {active:false};
show();
assert.ok(button.disabled);
p.guide.active = true;
show();
assert.ok(card.hidden && plot.hidden && button.disabled);
delete p.guide;
p.error = "";
show();
assert.ok(card.hidden && plot.hidden && button.disabled);
assert.equal(sent.length,1);
console.log("Ferret placement overlay, revision and explicit XY confirmation OK");

// A rejected scan can only prepare the next stage. No automatic starts or XY shifts.
const ext = {status:"rescan", reason:"Проверьте границы", targets:[{n:4,xy:[35,35]}, {n:3,xy:[15,35]}],
  extra:[{x:25,y:33}]};
const outside = {...fit, inside_ucs:false, status:"preview", extension:ext};
const plan = nodes["sf-extend"], expand = nodes["sf-expand"];
p.error = "Область реза у кромки";
q.placement = outside;
p.rev++;
lines.length = 0;
show();
assert.equal(lines.length,16); // Added proposed outline only in the second view.
assert.ok(!plan.disabled && !plan.hidden && expand.hidden && button.hidden);
assert.match(plan.textContent,/досъёмку/);
plan.onclick();
assert.deepEqual(JSON.parse(JSON.stringify(sent.at(-1))),["surface_extend",{rev:p.rev,clearance:20}]);
p.guide = {extension:"rescan",scan:true,rescan:true,stops:[["frame",[25,33,150]]]};
show();
assert.ok(plan.hidden && expand.hidden && prep.canStartExtension(p,zero));
assert.ok(!prep.canStartExtension(p,[20,10,0]));
program.thinned = 2;
assert.ok(!prep.canStartExtension(p,zero));
program.thinned = 1;
delete p.guide;
ext.status = "touch";
p.rev++;
show();
assert.match(plan.textContent,/касания/);
assert.ok(!plan.disabled && !plan.hidden && expand.hidden);
const height = nodes["walk-height"];
height.reportValidity = () => true;
height.value = "19";
const beforeTouch = sent.length;
plan.onclick();
assert.equal(sent.length,beforeTouch);
height.value = "36";
plan.onclick();
assert.deepEqual(JSON.parse(JSON.stringify(sent.at(-1))),["surface_extend",{rev:p.rev,clearance:36}]);
p.guide = {extension:"touch",control:true,clearance:36,corner_ids:[4,3],
  stops:[["contact",[35,35,0]],["contact",[15,35,0]]]};
assert.ok(prep.canStartExtension(p,zero));
assert.ok(!prep.canStartExtension({...p,guide:{...p.guide,clearance:81}},zero));
p.guide.corner_ids.reverse();
assert.ok(!prep.canStartExtension(p,zero));
ext.status = "confirm";
show();
assert.ok(plan.hidden && expand.hidden);
delete p.guide;
p.rev++;
for (const patch of [{grid:null}, {corners:[]}, {zero:[20,10,1]}, {extension:{...ext,status:"blocked"}}]) {
  q.placement = {...outside,...patch};
  show();
  assert.ok(expand.hidden && plan.hidden && button.hidden);
}
q.placement = outside;
show(false);
assert.ok(expand.hidden && expand.disabled);
show();
assert.ok(!expand.disabled && !expand.hidden && button.hidden && plan.hidden);
accepted = false;
expand.onclick();
assert.equal(sent.length,beforeTouch+1);
assert.match(prompts.at(-1),/Z остаётся -0,125/);
assert.match(prompts.at(-1),/крепления камеры и фрезы.*пересчитает кадры.*вручную/s);
assert.doesNotMatch(prompts.at(-1),/Снимите новую карту/);
accepted = true;
expand.onclick();
assert.deepEqual(JSON.parse(JSON.stringify(sent.at(-1))),["surface_expand",{rev:p.rev,x:20,y:15.12345678}]);
assert.ok(expand.disabled);
p.guide = {extension:"survey",scan:true,stops:[["frame0",[10,10,150]]]};
p.error = "";
assert.ok(!prep.canStartExtension(p,zero));
p.scan.outside_ucs = true;
assert.ok(prep.canStartExtension(p,zero));
console.log("UCS survey, rescan, corner order and explicit expansion confirmation OK");

// Reprojecting an existing series is independent of accepting a map or starting motion.
delete p.guide;
delete q.placement;
p.scan.outside_ucs = false;
p.scan.reuse = {frames:0,added:0,reason:"",pending:true};
p.scanning = true;
p.views = 0;
show(false);
assert.ok(nodes["sf-reuse"].hidden);
p.scan.reuse = {frames:0,added:0,reason:"Кадры не связаны"};
p.scanning = false;
show();
assert.ok(!nodes["sf-reuse"].hidden && !nodes["sf-reuse-reason"].hidden);
assert.equal(nodes["sf-reuse-reason"].textContent,"Кадры не связаны");
assert.ok(nodes["sf-quality"].hidden);
p.scan.reuse = {frames:11,added:2,reason:""};
p.views = 13;
q.can_rescan = true;
q.extra = [{x:2,y:4}];
p.guide = {rescan:true,scan:true,reuse:true,stops:[["lift",[0,0,150]],["frame",[2,4,150]]]};
show();
assert.ok(nodes["sf-reuse-reason"].hidden && !nodes["sf-reuse"].hidden);
assert.equal(String(nodes["sf-reused"].textContent),"11");
assert.equal(String(nodes["sf-added"].textContent),"2");
assert.equal(String(nodes["sf-planned"].textContent),"1");
assert.ok(prep.canStartReuse(p,zero));
for (const bad of [{guide:{...p.guide,active:true}}, {digest:"old"}, {applicable:true}, {scanning:true},
                   {guide:{...p.guide,stops:[]}}, {scan:{...p.scan,reuse:{frames:11,reason:"нет привязки"}}}]) {
  assert.ok(!prep.canStartReuse({...p,...bad},zero));
}
delete p.guide;
show();
assert.equal(nodes["sf-rescan"].textContent,"Рассчитать досъёмку");
assert.equal(nodes["sf-rescan"].hidden,false);
q.can_rescan = false;
assert.ok(!prep.canStartReuse(p,zero));
p.applicable = true;
show();
assert.equal(String(nodes["sf-planned"].textContent),"0");
assert.equal(sent.length,beforeTouch+2);
delete p.scan.reuse;
show();
assert.ok(nodes["sf-reuse"].hidden);
console.log("UCS frame reuse, reasons, plan and program binding OK");
