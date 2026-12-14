"use strict";
const assert = require("node:assert/strict");
const makeModel = require("../apps/mill/static/material-worker.js");
const cfg = {width:11,height:11,thickness:3,diameter:4,angle:90,tip:1,
             originX:0,originY:0,kind:"v",pitch:.1};
function run(segments, opts={}) {
  return makeModel({segments, lines:10}, {...cfg,...opts});
}
function near(a,b,tol=1e-5) {
  assert.ok(Math.abs(a-b)<tol, a+" != "+b);
}
const plunge=[1,0,5.5,5.5,3,5.5,5.5,-1];
let r=run([plunge],{pitch:.01})(10);
// Truncated cone, r1=.5 r2=1.5 height=1.
near(r.volume,Math.PI*(.25+.75+2.25)/3,.001);
near(r.area,Math.PI*2.25,.01);
near(r.toolWidth,3);
assert.equal(r.peak,1);
// Flat cylinder and spherical cap. Include the same plunge twice.
r=run([plunge,plunge],{kind:"flat",pitch:.01})(10);
near(r.volume,Math.PI*4,.01);
r=run([plunge],{kind:"ball",pitch:.01})(10);
near(r.volume,Math.PI*(2-1/3),.001);
// Straight slot swept by a cylindrical end mill, translated program zero.
const slot=[2,0,0,0,-1,6,0,-1];
r=run([slot],{kind:"flat",originX:2.5,originY:5.5,pitch:.01})(10);
near(r.volume,6*4+Math.PI*4,.01);
assert.equal(r.outside,0);
// Sloping cut compared to an independent dense sampling of tip positions.
for (const kind of ["flat","ball","v"]) {
  const seg=[2,0,2,2,.4,9,8,-1.8];
  r=run([seg],{kind})(10);
  const inverse=run([[2,0,9,8,-1.8,2,2,.4]],{kind})(10);
  assert.deepEqual(inverse.pixels,r.pixels);
  for (let j=2;j<110;j+=6) for (let i=0;i<110;i+=7) {
    let d=0;
    for(let k=0;k<=4000;k++){
      const t=k/4000;
      const x=(i+.5)*.1-(2+7*t),y=(j+.5)*.1-(2+6*t),rr=x*x+y*y;
      if(rr>4)continue;
      const h=kind==="flat"?0:kind==="v"?Math.max(0,Math.sqrt(rr)-.5):2-Math.sqrt(4-rr);
      d=Math.max(d,2.2*t-.4-h);
    }
    near(r.ceiling*r.pixels[j*110+i]/254,d,.009);
  }
}
const f=run([plunge,[3,1,1,1,-1,2,1,-1],[5,0,0,0,0,0,0,-5]]);
assert.equal(f(0).volume,0);
const first=f(2);
assert.equal(first.rapid,0);
assert.equal(f(3).volume,first.volume);
const last=f(10);
assert.equal(last.rapid,3);assert.equal(last.outside,5);assert.equal(last.through,5);
assert.equal(last.peak,3);
assert.deepEqual(f(2),first);
assert.equal(f(0).area,0);
assert.throws(()=>run([],{diameter:0}));
assert.throws(()=>run([],{angle:0}));
assert.throws(()=>run([],{tip:5}));
assert.throws(()=>run([[1,0,0,0,NaN,0,0,-1]]));
assert.equal(run([[1,0,0,0,2,4,0,1]])(10).area,0);
console.log("Material geometry OK");

// Mapped material, with a non-zero XY origin in UCS and a tilted plane.
const makeSurface=require("../apps/mill/static/material-surface.js");
const armPose=require("../apps/mill/static/material-arm.js");
const grid={kind:"grid",x:[10,15,20],y:[20,25,30],z:[[0,.5,1],[0,.5,1],[0,.5,1]]};
const setup={zero:[10,20,0],surface:grid};
const surf=makeSurface(setup);
near(surf.height(3,8),.3);
assert(surf.inside(10,10));assert(!surf.inside(10.01,10));
const cut={segments:[[4,0,1,5,-.4,9,5,-.4]],lines:6,setup};
const mill={...cfg,kind:"flat",diameter:1,pitch:.05};
const animate=makeModel(cut,mill), endFrame=animate(6);
near(endFrame.pose[7],.5);
near(endFrame.peak,.4475,.003);
const without=makeModel(cut,{...mill,compensate:false})(6);
near(without.pose[7],-.4);
near(without.peak,1.3475,.003);
assert(without.volume>2*endFrame.volume);
const shifted=makeModel({...cut,setup:{...setup,zero:[10,20,-.25]}},mill)(6);
near(shifted.peak,endFrame.peak+.25);
const blank=animate(0);
assert.equal(blank.volume,0);
const midway=animate(0,endFrame.length/2);
near(midway.pose[5],5);near(midway.pose[7],.1);
assert(midway.volume>0 && midway.volume<endFrame.volume);
assert.deepEqual(animate(6).pixels,endFrame.pixels);
assert.throws(()=>makeModel({...cut,segments:[[1,0,3,7,-1,11,7,-1]]},mill),/за пределами/);
const edgePass=makeModel({...cut,segments:[[1,0,10,5,0,10,5,-.5]]},mill)(6);
assert.equal(edgePass.uncovered,1);
assert(edgePass.volume<Math.PI*.5*.5*.5*.55);
// A midpoint on a corrected chord is not the bilinear surface midpoint.
const warp={kind:"twist",p2:[10,0,0],p3:[0,10,0],p4:[10,10,.06]};
const diag={lines:8,segments:[[4,0,0,0,-.3,10,10,-.3]],setup:{zero:[0,0,0],surface:warp}};
const movie=makeModel(diag,mill), finalPose=movie(8);
movie(0);
near(movie(0,finalPose.length/2).pose[7],-.27);
assert.deepEqual(movie(8).pixels,finalPose.pixels);
assert.equal(armPose({arm:[260,600,700,168],limits:[[-360,-135,-153],[360,135,153]],ucs:[3000,0,0],zero:[0,0,0],
   rotation:[[1,0,0],[0,1,0],[0,0,1]],flange:[[1,0,0],[0,1,0],[0,0,1]]},finalPose.pose),null);
console.log("Material Z and playback OK");
