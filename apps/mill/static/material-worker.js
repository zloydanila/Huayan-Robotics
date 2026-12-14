/* Height field in mm, XY measured from the lower left. No controller or DOM.
   A sample stores the deepest point swept by the cutter, not the sum of passes. */
"use strict";

function makeModel(program, cfg) {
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
  let max = 0;
  for (const seg of segments) {
    if (!seg.every(Number.isFinite) || seg.slice(2).some(x => Math.abs(x) > 1e6))
      throw Error("Координаты вне диапазона просмотра");
    if (!seg[1]) max = Math.max(max, -seg[4], -seg[7]);
  }
  const ceiling = Math.min(thickness, max) || 1;
  function radius(d) {
    if (kind === "v") return Math.min(R, flat+d/k);
    if (kind === "ball" && d < R) return Math.sqrt(d*(2*R-d));
    return R;
  }
  let cursor, total, area, peak, outside, through, rapid, narrow, work;
  function reset() {
    cursor = total = area = peak = outside = through = rapid = narrow = work = 0;
    depth.fill(0);
  }
  reset();

  function carve([line, isRapid, ax, ay, az, bx, by, bz]) {
    if (isRapid) {
      // Vertical withdrawal from an existing cut doesn't remove new material.
      if ((bz < 0 && bz < az) || ((ax !== bx || ay !== by) && Math.min(az,bz) < 0)) rapid ||= line;
      return;
    }
    if (Math.min(az,bz) >= 0) return;
    if (bz > az) { [ax,bx] = [bx,ax]; [ay,by] = [by,ay]; [az,bz] = [bz,az]; }
    if (az > 0) {
      const t = az/(az-bz);
      ax += t*(bx-ax); ay += t*(by-ay); az = 0;
    }
    ax += originX; ay += originY; bx += originX; by += originY;
    const L = Math.hypot(bx-ax, by-ay), vertical = L < 1e-10;
    const ux = vertical ? 0 : (bx-ax)/L, uy = vertical ? 0 : (by-ay)/L;
    const g = vertical ? 0 : (az-bz)/L, rad = radius(-bz), ra = radius(-az);
    const ballSlope = g/Math.hypot(1,g);
    const vSlope = g < k ? g/Math.sqrt(k*k-g*g) : 0;
    const edge = (x,y) => Math.min(x,y,width-x,height-y);
    if (edge(ax,ay) < ra-1e-8 || edge(bx,by) < rad-1e-8) outside ||= line;
    if (2*rad < Math.max(dx,dy)) narrow ||= line;
    if (-bz >= thickness && edge(bx,by) >= 0) through ||= line;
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

  return function frame(line) {
    if (!Number.isInteger(line) || line < 0 || line > program.lines) throw Error("Неверный номер строки");
    if (cursor && segments[cursor-1][0] > line) reset();
    while (cursor < segments.length && segments[cursor][0] <= line) carve(segments[cursor++]);
    const pixels = new Uint8Array(depth.length);
    for (let i=0; i<pixels.length; i++) {
      // Reserve 255 exclusively for a hole. Texture uploads do not change the measured volume.
      if (depth[i]) pixels[i] = depth[i] >= Math.fround(thickness) ? 255 :
        Math.max(1,Math.min(254,Math.round(depth[i]*254/ceiling)));
    }
    const position = cursor && line < program.lines ? segments[cursor-1] : null;
    return {nx,ny,dx,dy,pixels,ceiling,line,position,area:area*dx*dy,volume:total*dx*dy,peak,
            outside,through,rapid,narrow,toolWidth:peak ? 2*radius(peak) : 0};
  };
}

if (typeof module !== "undefined") module.exports = makeModel;
else {
  let model;
  self.onmessage = ({data}) => {
    try {
      if (data.program) model = makeModel(data.program, data.cfg);
      const result = model(data.line);
      self.postMessage(result,[result.pixels.buffer]);
    } catch (e) { self.postMessage({error:e.message}); }
  };
}
