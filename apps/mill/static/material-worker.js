/* Height field in mm, XY measured from the lower left. No controller or DOM.
   A sample stores the deepest point swept by the cutter, not the sum of passes. */
"use strict";

if(typeof module==="undefined" && typeof materialSurface==="undefined") importScripts("material-surface.js?v=2");
function makeModel(program, cfg) {
  const surface=(typeof module==="undefined"?materialSurface:require("./material-surface.js"))(program.setup);
  const {height:heightAt,inside,oz}=surface;
  const mapped=!!program.setup?.surface, follow=mapped && cfg.compensate!==false;
  const absolute=(x,y,z)=>z+oz+(follow?heightAt(x,y):0);
  const {width, height, thickness, originX, originY, diameter, tip, angle, kind, pitch} = cfg;
  if (![width,height,thickness,originX,originY,diameter,tip,angle,pitch].every(Number.isFinite) ||
      Math.min(width,height,thickness,diameter,pitch) <= 0 || !["v","flat","ball"].includes(kind) ||
      (kind === "v" && (tip < 0 || tip > diameter || angle < 1 || angle > 179)))
    throw Error("Проверьте размеры заготовки, диаметр, угол и кончик фрезы");
  const limit = Math.min(cfg.maxTexture || 4096, 6144);
  const step = Math.max(pitch, width/limit, height/limit, Math.sqrt(width*height/22000000));
  const nx = Math.min(limit, Math.ceil(width/step)), ny = Math.min(limit, Math.ceil(height/step));
  if (!(nx > 0 && ny > 0) || nx*ny > 22500000) throw Error("Неверный размер сетки");
  const dx = width/nx, dy = height/ny, R = diameter/2;
  const k = kind === "v" ? 1/Math.tan(angle*Math.PI/360) : 0, flat = tip/2;
  const depth = new Float32Array(nx*ny);
  const segments = program.segments;
  // Absolute Z is in UCS. Preserve the program segments for seeking and UI labels.
  const path = new Float64Array(segments.length+1);
  let max = 0, index=0;
  for (const seg of segments) {
    if (!seg.every(Number.isFinite) || seg.slice(2).some(x => Math.abs(x) > 1e6))
      throw Error("Координаты вне диапазона просмотра");
    const [,,ax,ay,az,bx,by,bz]=seg;
    if(mapped && program.setup.surface.kind==="grid" && (!inside(ax,ay)||!inside(bx,by)))
      throw Error("Строка "+seg[0]+" за пределами карты Z");
    if (!seg[1]) max = Math.max(max, -az-oz, -bz-oz);
    path[index+1]=path[index]+Math.hypot(bx-ax,by-ay,absolute(bx,by,bz)-absolute(ax,ay,az));
    index++;
  }
  // The maximum slope bounds the stock height change across the cutter radius.
  const allowance=follow?Math.min(surface.hi-surface.lo,surface.slope*R+.020001):surface.hi;
  const ceiling = Math.min(thickness, Math.max(.001,max+allowance));
  function radius(d) {
    if (kind === "v") return Math.min(R, flat+d/k);
    if (kind === "ball" && d < R) return Math.sqrt(d*(2*R-d));
    return R;
  }
  let cursor, total, area, peak, outside, through, rapid, narrow, work, uncovered, distance, current;
  function reset() {
    cursor = total = area = peak = outside = through = rapid = narrow = work = uncovered = distance = 0;
    current=null;
    depth.fill(0);
  }
  reset();

  function carve([line, isRapid, ax, ay, az, bx, by, bz]) {
    const za=absolute(ax,ay,az),zb=absolute(bx,by,bz);
    current=[line,isRapid,ax,ay,za,bx,by,zb];
    const da=heightAt(ax,ay)-za,db=heightAt(bx,by)-zb;
    if (isRapid) {
      if ((db > 1e-8 && db > da) || ((ax !== bx || ay !== by) && Math.max(da,db) > 1e-8)) rapid ||= line;
      return;
    }
    if(mapped && (!inside(ax,ay)||!inside(bx,by))) uncovered ||= line;
    // The part surface is sampled at the stock cell, not at the tool centre.
    // Maximize over the actual straight chord in UCS, including slopes and plunges.
    const maxD = Math.min(surface.hi-Math.min(za,zb),allowance-oz-Math.min(az,bz));
    if (maxD <= 0) return;
    az=za;bz=zb;
    if (bz > az) { [ax,bx] = [bx,ax]; [ay,by] = [by,ay]; [az,bz] = [bz,az]; }
    if (az > surface.hi) {
      const t = (az-surface.hi)/(az-bz);
      ax += t*(bx-ax); ay += t*(by-ay); az = surface.hi;
    }
    ax += originX; ay += originY; bx += originX; by += originY;
    const L = Math.hypot(bx-ax, by-ay), vertical = L < 1e-10;
    const ux = vertical ? 0 : (bx-ax)/L, uy = vertical ? 0 : (by-ay)/L;
    const g = vertical ? 0 : (az-bz)/L, rad = radius(maxD);
    const ballSlope = g/Math.hypot(1,g);
    const vSlope = g < k ? g/Math.sqrt(k*k-g*g) : 0;
    const edge = (x,y) => Math.min(x,y,width-x,height-y);
    const atA=heightAt(ax-originX,ay-originY)-az,atB=heightAt(bx-originX,by-originY)-bz;
    if ((atA>0 && edge(ax,ay)<radius(atA)-1e-8) || (atB>0 && edge(bx,by)<radius(atB)-1e-8)) outside ||= line;
    if (2*rad < Math.max(dx,dy)) narrow ||= line;
    if ((atB>=thickness && edge(bx,by)>=0) || (atA>=thickness && edge(ax,ay)>=0)) through ||= line;
    // Scan only the strip within the projected radius, even for long diagonals.
    const bottom = Math.max(0, Math.ceil((Math.min(ay,by)-rad)/dy-.5));
    const top = Math.min(ny-1, Math.floor((Math.max(ay,by)+rad)/dy-.5));
    const minX = Math.min(ax,bx)-rad, maxX = Math.max(ax,bx)+rad;
    for (let j = bottom; j <= top; j++) {
      const y = (j+.5)*dy-ay;
      let left = minX, right = maxX;
      if (Math.abs(uy) > 1e-8) {
        const center = ax+y*ux/uy, pad = rad/Math.abs(uy);
        left = Math.max(left, center-pad); right = Math.min(right, center+pad);
      }
      const first = Math.max(0,Math.ceil(left/dx-.5)), last = Math.min(nx-1,Math.floor(right/dx-.5));
      if (last < first) continue;
      work += last-first+1;
      if (work > 220000000) throw Error("Слишком много расчётов. Выберите быстрый режим или увеличьте шаг сетки");
      for (let i=first; i<=last; i++) {
        const x = (i+.5)*dx-ax;
        const h = vertical ? Math.hypot(x,y) : Math.abs(x*uy-y*ux);
        if (h > rad) continue;
        const u = x*ux+y*uy, w = Math.sqrt(Math.max(0, rad*rad-h*h));
        const hi = Math.min(L, u+w), lo = Math.max(0,u-w);
        if (hi < lo) continue;
        // On this chord the tip depth increases with s. Maximize depth minus
        // the radial profile, clamping the stationary point to the finite sweep.
        let s = hi;
        if (kind === "ball") s = Math.min(hi,Math.max(lo,u+ballSlope*Math.sqrt(Math.max(0,R*R-h*h))));
        if (kind === "v" && g < k) {
          const shoulder = Math.sqrt(Math.max(0,flat*flat-h*h));
          s = Math.min(hi,Math.max(lo,u+Math.max(shoulder,h*vSlope)));
        }
        let d = vertical ? -bz : -az+g*s;
        const r2 = h*h+(s-u)*(s-u);
        if (kind === "ball") d -= R-Math.sqrt(Math.max(0,R*R-r2));
        if (kind === "v") d -= k*Math.max(0,Math.sqrt(r2)-flat);
        if (mapped) {
          const px=(i+.5)*dx-originX,py=(j+.5)*dy-originY;
          d+=heightAt(px,py);
          if(d>0 && !inside(px,py)){ uncovered ||= line; continue; }
        }
        if (d >= thickness) through ||= line;
        const idx = j*nx+i, was = depth[idx];
        d = Math.fround(Math.min(thickness,d));
        if (d <= was) continue;
        if (!was) area++;
        total += d-was; depth[idx] = d;
        peak = Math.max(peak,d);
      }
    }
  }

  // Split a move on its corrected chord, just as on a line in the controller.
  // Re-evaluating the correction at an interpolated XY would curve that chord.
  function portion(i,from,to) {
    const s=segments[i],start=path[i],end=path[i+1];
    if(from<=start && to>=end) return carve(s);
    function at(t) {
      const x=s[2]+t*(s[5]-s[2]),y=s[3]+t*(s[6]-s[3]);
      const dz=follow?(1-t)*heightAt(s[2],s[3])+t*heightAt(s[5],s[6])-heightAt(x,y):0;
      return [x,y,s[4]+t*(s[7]-s[4])+dz];
    }
    const a=from<=start?s.slice(2,5):at((from-start)/(end-start));
    const b=to>=end?s.slice(5):at((to-start)/(end-start));
    carve([s[0],s[1],...a,...b]);
  }
  // Seek by source line or advance in mm, stopping even mid-segment. Rewind
  // clears the stock and deterministically replays the prefix.
  return function frame(line,advance=0) {
    if (!Number.isInteger(line) || line < 0 || line > program.lines) throw Error("Неверный номер строки");
    if (advance>0) {
      const goal=distance+advance;
      while(cursor<segments.length && path[cursor+1]<=goal) {
        portion(cursor,distance,goal);cursor++;
      }
      if(cursor<segments.length){
        if(goal>path[cursor]) portion(cursor,distance,goal);
        line=current?current[0]:0;
      } else line=program.lines;
      distance=Math.min(goal,path[segments.length]);
    } else {
      if(current && current[0]>line) reset();
      while (cursor < segments.length && segments[cursor][0] <= line) {
        portion(cursor,distance,path[cursor+1]);cursor++;
      }
      distance=path[cursor];
    }
    const pixels = new Uint8Array(depth.length);
    for (let i=0; i<pixels.length; i++) {
      // Reserve 255 exclusively for a hole. Texture uploads do not change the measured volume.
      if (depth[i]) pixels[i] = depth[i] >= Math.fround(thickness) ? 255 :
        Math.max(1,Math.min(254,Math.round(depth[i]*254/ceiling)));
    }
    const position = line < program.lines || cursor<segments.length ? current : null;
    const pose=current || (segments.length?[0,1,0,0,0,segments[0][2],segments[0][3],absolute(...segments[0].slice(2,5))]:null);
    return {nx,ny,dx,dy,pixels,ceiling,line,position,area:area*dx*dy,volume:total*dx*dy,peak,
            outside,through,rapid,narrow,uncovered,pose,distance,length:path[segments.length],toolWidth:peak ? 2*radius(peak) : 0};
  };
}

if (typeof module !== "undefined") module.exports = makeModel;
else {
  let model;
  self.onmessage = ({data}) => {
    try {
      if (data.program) model = makeModel(data.program, data.cfg);
      const result = model(data.line,data.advance);
      result.advanced=!!data.advance; result.from=data.line;
      self.postMessage(result,[result.pixels.buffer]);
    } catch (e) { self.postMessage({error:e.message}); }
  };
}
