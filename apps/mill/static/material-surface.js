/* Coordinates supplied to height() and inside() are program XY in mm. */
"use strict";
function materialSurface(setup={}) {
  const {zero:[ox,oy,oz]=[0,0,0],surface:m}=setup;
  const clamp=(v,n)=>Math.max(0,Math.min(v,n));
  if(!m) return {height:()=>0,inside:()=>true,lo:0,hi:0,slope:0,oz};
  if(m.kind==="grid") {
    const {x,y,z}=m, nx=x.length-1,ny=y.length-1,dx=x[1]-x[0],dy=y[1]-y[0];
    const inside=(a,b)=>a+ox>=x[0]-1e-6 && a+ox<=x[nx]+1e-6 && b+oy>=y[0]-1e-6 && b+oy<=y[ny]+1e-6;
    // Clamping is for the display mesh only. The worker excludes unmeasured cells.
    function height(a,b) {
      const u=clamp((a+ox-x[0])/dx,nx),v=clamp((b+oy-y[0])/dy,ny);
      const i=Math.min(Math.floor(u),nx-1),j=Math.min(Math.floor(v),ny-1);
      const p=u-i,q=v-j;
      return (1-q)*((1-p)*z[j][i]+p*z[j][i+1])+q*((1-p)*z[j+1][i]+p*z[j+1][i+1]);
    }
    let sx=0,sy=0;
    for(let j=0;j<=ny;j++) for(let i=0;i<=nx;i++) {
      if(i) sx=Math.max(sx,Math.abs(z[j][i]-z[j][i-1])/dx);
      if(j) sy=Math.max(sy,Math.abs(z[j][i]-z[j-1][i])/dy);
    }
    return {height,inside,lo:Math.min(...z.flat()),hi:Math.max(...z.flat()),slope:Math.hypot(sx,sy),oz};
  }
  // Same skew basis and clamping as Twist.dz, with the taught quadrilateral as coverage.
  const {p2:[a,c],p3:[b,d],p4:[x,y,z]}=m, det=a*d-b*c;
  const u4=(d*x-b*y)/det, v4=(a*y-c*x)/det, umax=Math.max(1,u4),vmax=Math.max(1,v4);
  const k=z/(u4*v4),peak=k*umax*vmax;
  function height(px,py) {
    px+=ox;py+=oy;
    return k*clamp((d*px-b*py)/det,umax)*clamp((a*py-c*px)/det,vmax);
  }
  const corners=[[0,0],m.p2,m.p4,m.p3];
  const edges=corners.map(([xx,yy],i)=>{
    const [ex,ey]=corners[(i+1)%4],len=Math.hypot(ex-xx,ey-yy);
    return [xx-ox,yy-oy,(yy-ey)/len,(ex-xx)/len];
  });
  function inside(px,py) {
    for(let i=0;i<4;i++){
      const e=edges[i];
      if((px-e[0])*e[2]+(py-e[1])*e[3]<-1e-6)return false;
    }
    return true;
  }
  const slope=Math.abs(k/det)*(vmax*Math.hypot(d,b)+umax*Math.hypot(a,c));
  return {height,inside,lo:Math.min(0,peak),hi:Math.max(0,peak),slope,oz};
}
if(typeof module!=="undefined") module.exports=materialSurface;
