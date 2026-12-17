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
  const plan=cfg.compensate===false ? null : program.playback;
  // Base-frame and UCS coordinates are both rounded to 0.0001 mm. A purely
  // vertical retract can therefore move laterally by a few last-place units.
  const retracts=new Set();
  if(plan) for(const [line,air,x,y,z,u,v,w] of program.segments) {
    if(air && x===u && y===v && w>z) retracts.add(line);
  }
  let packed;
  if(plan) {
    const bytes=atob(plan.data);
    if(bytes.length!==plan.count*16 || ![10,20,40].includes(plan.period)) throw Error("Повреждён план ServoEsJ");
    const buffer=new Uint8Array(bytes.length);
    for(let i=0;i<bytes.length;i++) buffer[i]=bytes.charCodeAt(i);
    packed=new Int32Array(buffer.buffer);
  }
  const count=plan?plan.count-1:program.segments.length;
  // The planner already applied the working Z map. Convert to nominal Z once
  // so that the same cutter kernel can evaluate both sources without double correction.
  function segment(i) {
    if(!plan) return program.segments[i];
    const a=4*i,b=a+4,tag=packed[b];
    const x=packed[a+1]/1e4,y=packed[a+2]/1e4,u=packed[b+1]/1e4,v=packed[b+2]/1e4;
    return [tag>>>1,tag&1,x,y,packed[a+3]/1e4-absolute(x,y,0),u,v,packed[b+3]/1e4-absolute(u,v,0)];
  }
  const path=new Float64Array(count+1), times=new Float64Array(count+1);
  let max=0;
  const entries=[];
  const profile=new Float32Array(900), engagement=new Float32Array(900);
  let cutting=false, highlight=null, since=0;
  function candidate(until) {
    // A sustained pass near the middle of the job is the best close-up.
    if(!cutting || until<=since) return;
    const span=until-since, position=(since+until)/2/Math.max(1e-8,times[count]);
    const score=Math.min(12,span)/(1+6*Math.abs(position-.55));
    if(!highlight || score>highlight.score)highlight={from:since,to:until,score};
  }
  for(let i=0;i<count;i++) {
    const seg=segment(i);
    if(!seg.every(Number.isFinite) || seg.slice(2).some(x=>Math.abs(x)>1e6))
      throw Error("Координаты вне диапазона просмотра");
    const [line,air,ax,ay,az,bx,by,bz]=seg;
    if(!plan && mapped && program.setup.surface.kind==="grid" && (!inside(ax,ay)||!inside(bx,by)))
      throw Error("Строка "+line+" за пределами карты Z");
    const za=absolute(ax,ay,az),zb=absolute(bx,by,bz);
    const length=Math.hypot(bx-ax,by-ay,zb-za);
    const depthB=heightAt(bx,by)-zb;
    if(!air) max=Math.max(max,-az-oz,-bz-oz);
    const engaged=!air && depthB>1e-6;
    if(engaged && !cutting) entries.push(times[i]);
    cutting=engaged;
    path[i+1]=path[i]+length;
    const rate=program.rates?.[line] || (air?50:5);
    times[i+1]=plan?(i+1)*plan.period/1000:times[i]+length/rate;
  }
  const duration=times[count];
  cutting=false;
  for(let i=0;i<count && duration;i++) {
    const seg=segment(i);
    if(seg[1]){candidate(times[i]);cutting=false;continue;}
    const j=Math.min(899,Math.floor(times[i]/duration*900)),end=Math.min(899,Math.floor(times[i+1]/duration*900));
    const d=Math.max(0,heightAt(seg[5],seg[6])-absolute(...seg.slice(5,8)));
    if(d>.001 && !cutting)since=times[i];
    if(d<=.001)candidate(times[i]);
    cutting=d>.001;
    for(let n=j;n<=end;n++){
      profile[n]=Math.max(profile[n],d);
      const interval=Math.min(times[i+1],duration*(n+1)/900)-Math.max(times[i],duration*n/900);
      engagement[n]+=Math.max(0,interval)*d*900/duration;
    }
  }
  candidate(duration);
  for(let n=0;n<profile.length;n++) profile[n]=.22*profile[n]+.78*engagement[n];
  // The maximum slope bounds the stock height change across the cutter radius.
  const allowance=follow?Math.min(surface.hi-surface.lo,surface.slope*R+.020001):surface.hi;
  const ceiling = Math.min(thickness, Math.max(.001,max+allowance));
  function radius(d) {
    if (kind === "v") return Math.min(R, flat+d/k);
    if (kind === "ball" && d < R) return Math.sqrt(d*(2*R-d));
    return R;
  }
  let cursor, total, area, peak, outside, through, rapid, narrow, work, uncovered, distance, current;
  const image=new Uint8Array(depth.length);
  let x0=0,y0=0,x1=nx-1,y1=ny-1,elapsed=0;
  function reset() {
    x0=0;y0=0;x1=nx-1;y1=ny-1;elapsed=0;
    image.fill(0);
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
      const sideways=retracts.has(line)?Math.hypot(ax-bx,ay-by)>.0004:(ax!==bx || ay!==by);
      if ((db > 1e-8 && db > da) || (sideways && Math.max(da,db) > 1e-8)) rapid ||= line;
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
        image[idx]=d>=Math.fround(thickness)?255:Math.max(1,Math.min(254,Math.round(d*254/ceiling)));
        x0=Math.min(x0,i);x1=Math.max(x1,i);y0=Math.min(y0,j);y1=Math.max(y1,j);
      }
    }
  }

  // Split a move on its corrected chord, just as on a line in the controller.
  // Re-evaluating the correction at an interpolated XY would curve that chord.
  function portion(i,from,to) {
    const s=segment(i),start=path[i],end=path[i+1];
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
  // Wide tools cover the same cells hundreds of times at 100 Hz. For a full
  // interval, sweep a single chord only if all intermediate XYZ points lie on it
  // within two packing units (0.0002 mm), in forward order. Keep every time sample
  // for positioning and never merge across a line, G0, reversal or a dwell.
  function straight(i,end){
    const a=4*i,b=4*end,dx=packed[b+1]-packed[a+1],dy=packed[b+2]-packed[a+2],dz=packed[b+3]-packed[a+3];
    const len=dx*dx+dy*dy+dz*dz;
    if(!len)return false;
    let prev=0;
    for(let k=a+4;k<b;k+=4){
      const x=packed[k+1]-packed[a+1],y=packed[k+2]-packed[a+2],z=packed[k+3]-packed[a+3];
      const u=(x*dx+y*dy+z*dz)/len;
      if(u<=prev || u>=1 || (x-u*dx)**2+(y-u*dy)**2+(z-u*dz)**2>4)return false;
      prev=u;
    }
    return true;
  }
  function advanceTo(last){
    while(cursor<last){
      let end=cursor+1;
      if(plan && kind!=="v" && distance===path[cursor] && !(packed[4*end]&1)){
        const tag=packed[4*end];
        while(end<last && end-cursor<100 && packed[4*(end+1)]===tag)end++;
        while(end>cursor+1 && !straight(cursor,end))end=cursor+Math.floor((end-cursor)/2);
      }
      if(end===cursor+1)portion(cursor,distance,path[end]);
      else carve([...segment(cursor).slice(0,5),...segment(end-1).slice(5)]);
      distance=path[end];cursor=end;
    }
  }
  // Cursor indexes the next unfinished command. Rewinding replays the prefix.
  return function frame(line,advance=0,clock=null,patches=false) {
    work=0; // Bound work per request, independent of pausing and replay speed.
    if(!Number.isInteger(line) || line<0 || line>program.lines) throw Error("Неверный номер строки");
    if(clock!==null && !Number.isFinite(clock)) throw Error("Неверное время");
    if(clock!==null || advance>0) {
      const byTime=clock!==null;
      const axis=byTime?times:path;
      const goal=byTime?Math.min(duration,Math.max(0,clock)):Math.min(path[count],distance+advance);
      if(byTime && goal<elapsed) reset();
      let last=cursor;
      while(last<count && axis[last+1]<=goal)last++;
      advanceTo(last);
      if(cursor<count){
        const t=(goal-axis[cursor])/(axis[cursor+1]-axis[cursor]);
        const end=path[cursor]+(path[cursor+1]-path[cursor])*t;
        if(end>distance) portion(cursor,distance,end);
        distance=end;
        elapsed=times[cursor]+t*(times[cursor+1]-times[cursor]);
        line=current?current[0]:0;
      } else {
        line=program.lines;
        elapsed=duration;
      }
    } else {
      if((current && current[0]>line) || line===0) reset();
      let last=cursor;
      while(line>0 && last<count && segment(last)[0]<=line)last++;
      advanceTo(last);
      elapsed=times[cursor];
    }
    const w=Math.max(0,x1-x0+1),h=Math.max(0,y1-y0+1);
    let pixels,patch;
    if(patches && w*h<nx*ny) {
      pixels=new Uint8Array(w*h);
      for(let j=0;j<h;j++) {
        const first=(y0+j)*nx+x0;
        pixels.set(image.subarray(first,first+w),j*w);
      }
      patch=[x0,y0,w,h];
    } else pixels=image.slice();
    x0=nx;y0=ny;x1=y1=-1;
    const position=line<program.lines || cursor<count ? current : null;
    const initial=!current && count?segment(0):null;
    const pose=current || (initial?[0,1,0,0,0,initial[2],initial[3],absolute(...initial.slice(2,5))]:null);
    const i=Math.max(1, Math.min(count, cursor+(elapsed>times[cursor]?1:0)));
    const speed=!count || !elapsed || elapsed>=duration ? 0 : (path[i]-path[i-1])/Math.max(1e-9,times[i]-times[i-1]);
    // Extract the actual prefix in millimetres, including the fractional tip.
    const trail=[];
    if(pose && elapsed>0) {
      trail.push(...pose.slice(5));
      let last=pose.slice(5),length=0;
      for(let k=cursor-1;k>=0 && k>=cursor-2500 && length<55 && trail.length<360;k--){
        const q=segment(k), x=q[5],y=q[6],z=absolute(x,y,q[7]);
        const d=Math.hypot(x-last[0],y-last[1],z-last[2]);
        if(d<.4) continue;
        last=[x,y,z];trail.push(...last);length+=d;
      }
    }
    const cutting=!!(pose && !pose[1] && pose[7]<heightAt(pose[5],pose[6]));
    return {nx,ny,dx,dy,pixels,patch,cutting,elapsed,duration,profile,entries,highlight,speed,trail,ceiling,line,position,area:area*dx*dy,volume:total*dx*dy,peak,
            outside,through,rapid,narrow,uncovered,pose,distance,length:path[count],toolWidth:peak ? 2*radius(peak) : 0};
  };
}

if (typeof module !== "undefined") module.exports = makeModel;
else {
  let model;
  self.onmessage = ({data}) => {
    try {
      if (data.program) model = makeModel(data.program, data.cfg);
      const result = model(data.line,data.advance,data.clock??null,!data.program);
      if(!data.program){delete result.profile;delete result.entries;delete result.highlight;}
      result.advanced=!!data.advance; result.from=data.line;
      self.postMessage(result,[result.pixels.buffer]);
    } catch (e) { self.postMessage({error:e.message}); }
  };
}
