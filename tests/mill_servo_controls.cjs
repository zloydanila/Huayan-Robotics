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
const document = {getElementById:id => nodes[id], querySelectorAll:() => [], addEventListener:noop,
  createElement:() => ({}), head:{appendChild:noop}, body:{classList:{toggle:noop}}};
const window = {addEventListener:noop, crypto:{getRandomValues:a => a}, MillPrep:() => ({render:noop}),
  confirm(text) { prompts.push(text); return true; }};
let poll;
const ctx = {window, document, console, AbortController, setTimeout:fn => fn(), clearTimeout:noop,
  setInterval(fn) { if (fn.name === "poll") poll = fn; },
  async fetch(url, opt) {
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
  m.last_servo_error = {...m.run.servo, min_buffer_points:0, reason:"stop"};
  m.run = null;
  await poll();
  assert.match(nodes["servo-reason"].textContent, /ускоренный расчёт.*0 точ/);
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
  console.log("ServoEsJ panel OK");
})().catch(err => {console.error(err); process.exitCode = 1;});
