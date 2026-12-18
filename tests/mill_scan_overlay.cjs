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
  getContext:()=>({clearRect:noop, fillText:noop, beginPath:noop, stroke:noop,
    moveTo:(...xy)=>lines.push(["start", ...xy]), lineTo:(...xy)=>lines.push(["end", ...xy])})});
for (const [, id] of read("index.html").matchAll(/\bid="([^"]+)"/g)) nodes[id] = make();
const ctx = {canvas:{width:720,height:440}, drawImage:ink=>images.push(ink)};
const window = {};
vm.runInNewContext(read("prep.js"), {document:{getElementById:id=>nodes[id],createElement:make},window});
const prep = window.MillPrep({});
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
console.log("Ferret cut preview and edge counts OK");
