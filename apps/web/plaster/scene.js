"use strict";
// PaintViewer.pose interpolates the same 12-value E10-L frames for both processes.
function locate(rows,t){
  let a=0,b=rows.length-1;
  while(a<b){
    const i=(a+b)>>1;
    if(rows[i][0]<t)a=i+1;else b=i;
  }
  return a;
}
class WallScene extends PaintViewer {
  buildCell(){
    const T=THREE;
    const floor=new T.GridHelper(5200,52,0x405e74,0x344656);
    floor.rotation.x=Math.PI/2;
    floor.position.z=-280;
    this.table.add(floor);
    const box=(x,y,z,w,d,h,color)=>{
      const m=new T.Mesh(new T.BoxGeometry(w,d,h),new T.MeshStandardMaterial({color}));
      m.position.set(x,y,z);
      this.table.add(m);
    };
    box(0,0,-140,320,320,280,0x334559);
    box(0,0,-12,364,364,24,0x597188);
    for(const y of [-520,520])box(1025,y,205,72,40,970,0x50687a);
    for(const z of [-194,674])box(1025,0,z,72,1080,28,0x435969);
  }

  init(canvas){
    const T=THREE;
    this.texture=new T.CanvasTexture(canvas);
    this.texture.minFilter=T.LinearFilter;
    this.texture.generateMipmaps=false;
    const geo=new T.PlaneGeometry(this.width||1000,this.height||840,this.width?210:100,this.height?126:84);
    this.wall=new T.Mesh(geo,new T.MeshBasicMaterial({map:this.texture,side:T.DoubleSide,alphaTest:.5}));
    this.wall.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(
      new T.Vector3(0,1,0),new T.Vector3(0,0,1),new T.Vector3(1,0,0)));
    this.scene.add(this.wall);
    const corners=[[-160,-135],[160,-135],[160,135],[-160,135]];
    const lines=[];
    for(const [j,[x,y]] of corners.entries()){
      lines.push(0,0,0,x,y,255,x,y,255,...corners[(j+1)%4],255);
    }
    const beam=new T.BufferGeometry();
    beam.setAttribute("position",new T.Float32BufferAttribute(lines,3));
    this.beam=new T.LineSegments(beam,new T.LineBasicMaterial({color:0x70edff,transparent:true,opacity:.8}));
    this.beam.position.set(-16,-71,47);
    this.tool.add(this.beam);
    this.home();
    const update=()=>{if(!this.host.hidden)this.render();};
    this.controls.addEventListener("change",update);
    new ResizeObserver(update).observe(this.host);
  }
  home(){
    this.controls.target.set(490,0,315);
    this.camera.position.set(-980,2040,1420);
    this.camera.zoom=1.09;
    this.fit();this.controls.update();this.dirty=true;this.render();
  }
  show(data,t,wet,scan,pitch,truth,laid){
    this.frames=data.frames;
    this.pose(t);
    this.beam.visible=scan;
    this.nozzle.visible=wet;
    this.nozzle.scale.set(6,pitch/2,98);
    const w=data.cell*data.nx/2,h=data.cell*data.ny/2;
    this.wall.position.set(1000,0,data.wallZ+h);
    const p=this.wall.geometry.attributes.position;
    for(let i=0;i<p.count;i++){
      const x=Math.min(data.nx-1,Math.round((p.getX(i)+w)/data.cell));
      const y=Math.min(data.ny-1,Math.round((p.getY(i)+h)/data.cell));
      const j=y*data.nx+x;
      p.setZ(i,truth[j]===-32768?0:-truth[j]/100-laid[j]);
    }
    p.needsUpdate=true;
    this.texture.needsUpdate=true;
    this.dirty=true;
    this.render();
  }
}

class WholeScene extends WallScene {
  buildCell(){
    const T=THREE;
    this.width=4200;this.height=2520;
    this.lift=new T.Group();
    this.table.add(this.lift);
    const box=(parent,x,y,z,w,d,h,color)=>{
      const m=new T.Mesh(new T.BoxGeometry(w,d,h),new T.MeshStandardMaterial({color}));
      m.position.set(x,y,z);
      parent.add(m);return m;
    };
    const grid=new T.GridHelper(7600,38,0x597c93,0x344656);
    grid.rotation.x=Math.PI/2;grid.position.z=-6;
    this.table.add(grid);
    for(const y of [-2120,2120])box(this.table,1040,y,1260,100,40,2520,0x647991);
    box(this.table,1040,0,2540,100,4280,40,0x647991);
    for(const x of [-200,200])box(this.table,x,0,8,52,4600,16,0x556b82);
    box(this.lift,0,0,34,518,560,42,0x25394a);
    this.deck=box(this.lift,0,0,0,430,440,36,0x249c98);
    this.mast=box(this.lift,0,0,0,225,230,1,0x607a93);
  }
  home(){
    this.controls.target.set(600,0,1180);
    this.camera.position.set(-4500,2250,2650);
    this.camera.zoom=1;
    this.fit();this.controls.update();this.dirty=true;this.render();
  }
  fit(){
    const w=this.host.clientWidth,h=this.host.clientHeight;
    if(!w||!h)return;
    const size=Math.max(3580,5280*h/w);
    this.renderer.setSize(w,h,false);
    Object.assign(this.camera,{left:-size*w/h/2,right:size*w/h/2,top:size/2,bottom:-size/2});
    this.camera.updateProjectionMatrix();this.dirty=true;
  }
  place(x,y){
    this.wall.scale.x=-1;this.arm.position.set(0,-x,y);
    this.lift.position.y=-x;
    this.deck.position.z=y-18;
    this.mast.scale.z=y-36;
    this.mast.position.z=(y-36)/2;
  }
}
