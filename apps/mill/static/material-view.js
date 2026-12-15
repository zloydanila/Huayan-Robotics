/* Rotating solid stock. The fragment shader intersects an orthographic ray with the
   milled height field. Coordinates on the top face share the worker's XY convention. */
"use strict";
function materialView(host, readout, scale, setup) {
  const surface=materialSurface(setup);
  const arm=materialArm(document.getElementById("robotScene"),setup);
  const reach=document.getElementById("armNote");
  const renderer = new THREE.WebGLRenderer({antialias:true, alpha:true});
  host.appendChild(renderer.domElement);
  const scene = new THREE.Scene(), cam = new THREE.OrthographicCamera(-1,1,1,-1,.01,100000);
  cam.up.set(0,0,1);
  const controls = new THREE.OrbitControls(cam,renderer.domElement);
  controls.screenSpacePanning = true;
  controls.minPolarAngle = .00001;
  controls.maxPolarAngle = 1.33;
  controls.minZoom = .42;
  controls.maxZoom = 120;
  const uniforms = {
    contact:{value:new THREE.Vector3(0,0,-1)},relief:{value:false},lowZ:{value:surface.lo},highZ:{value:surface.hi},
    field:{value:null}, extent:{value:new THREE.Vector3()}, pitch:{value:new THREE.Vector2()},
    slope:{value:new THREE.Vector2()}, ceiling:{value:1}, heat:{value:false}, pixel:{value:1}
  };
  const shader = new THREE.ShaderMaterial({
    uniforms,
    vertexShader:`
      attribute vec2 survey;
      varying vec2 heightInfo;
      varying vec3 pos;
      varying vec3 face;
      void main() {
        heightInfo=survey; pos=position; pos.z-=survey.x; face=normal;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
      }`,
    fragmentShader:`
      uniform sampler2D field;
      uniform vec3 extent, contact;
      uniform vec2 pitch, slope;
      uniform float ceiling, pixel;
      uniform bool heat, relief;
      uniform float lowZ,highZ;
      varying vec2 heightInfo;
      varying vec3 face, pos;
      float hash(vec2 p) {
        vec3 p3=fract(vec3(p.xyx)*vec3(.1031,.1030,.0973));
        p3+=dot(p3,p3.yzx+33.33);
        return fract((p3.x+p3.y)*p3.z);
      }
      float noise(vec2 p){
        vec2 i=floor(p),f=fract(p); f=f*f*(3.-2.*f);
        return mix(mix(hash(i),hash(i+vec2(1,0)),f.x),mix(hash(i+vec2(0,1)),hash(i+1.),f.x),f.y);
      }
      vec3 wood(vec3 p) {
        float a=p.x+2.7*noise(p.xy*vec2(.042,.013))+1.1*sin(p.y*.03)+.23*p.z;
        float g=a+.75*noise(vec2(a*.17,p.y*.04));
        float vein=.5+.5*sin(g*2.7+4.*noise(vec2(.4*g,p.y*.009)));
        float fine=noise(vec2(g*7.,p.y*.14));
        float tint=.55+.22*(noise(vec2(a*.32,p.y*.012))-.5)+.17*(fine-.5)
          -.13*pow(vein,7.)+.09*(noise(p.xy*5.)-.5)+.09*(noise(p.xy*.055)-.5);
        return mix(vec3(.65,.402,.20),vec3(1.,.89,.667),tint);
      }
      vec3 ramp(float d) {
        vec3 a=vec3(.13,.20,.27), b=vec3(.15,.58,.81), c=vec3(.26,.82,.73);
        vec3 e=vec3(.995,.82,.47), f=vec3(.98,.36,.27);
        return d<.25?mix(a,b,d*4.):d<.5?mix(b,c,4.*d-1.):d<.75?mix(c,e,4.*d-2.):mix(e,f,4.*d-3.);
      }
      float depthAt(vec2 uv) { return texture2D(field,uv,-14.).r; }
      void main(){
        vec2 uv=pos.xy/extent.xy+.5;
        float low=texture2D(field,uv).r;
        vec2 delta=pitch/extent.xy;
        if(face.z<.5){
          float z=extent.z*.5-pos.z;
          if(z < depthAt(uv)*ceiling) discard;
          vec3 tone=heat?vec3(.20,.29,.39):wood(pos)*(.96-.09*noise(vec2(pos.z*2.,pos.y*.1)));
          gl_FragColor=vec4(tone*(.65+.12*face.x-.08*face.y),1.);
          return;
        }
        if(relief){
          float z=(heightInfo.x-lowZ)/max(highZ-lowZ,.00001);
          vec3 tone=highZ-lowZ>.00001?ramp(z):ramp(.5);
          float lines=fract(z*10.);
          tone*=1.-.15*(1.-smoothstep(.0,.04,min(lines,1.-lines)));
          tone*=1.-.56*(1.-exp(-low*6.));
          if(heightInfo.y<.5) tone=vec3(.31,.36,.41)+.04*step(.5,fract((pos.x+pos.y)/4.));
          gl_FragColor=vec4(tone,1.);return;
        }
        // Trace the depression in the top, then refine the first crossing.
        float d=depthAt(uv);
        float nearView=1.-smoothstep(1.,3.2,pixel/min(pitch.x,pitch.y));
        if(nearView>0. && d>0. && length(slope)>.001) {
          vec2 offset=ceiling*slope/extent.xy;
          float hi=1., lo=0.;
          for(int i=1;i<=40;i++) {
            float t=float(i)/40.;
            if(t>=depthAt(uv-offset*t)){ hi=t; break; }
            lo=t;
          }
          for(int i=0;i<5;i++) {
            float t=.5*(lo+hi);
            if(t>=depthAt(uv-offset*t)) hi=t; else lo=t;
          }
          uv-=offset*hi;
          d=depthAt(uv);
          if(any(lessThan(uv,vec2(0.)))||any(greaterThan(uv,vec2(1.)))) discard;
        }
        float depth=mix(low,d,nearView);
        if(ceiling>=extent.z && depth>.9987) discard;
        vec2 grad=vec2(depthAt(uv+vec2(delta.x,0.))-depthAt(uv-vec2(delta.x,0.)),
                       depthAt(uv+vec2(0.,delta.y))-depthAt(uv-vec2(0.,delta.y)))*ceiling/(2.*pitch);
        vec3 n=normalize(vec3(grad*nearView,1.));
        vec3 light=normalize(vec3(-.6,.65,.78));
        float shade=dot(n,light);
        vec3 base=wood(vec3((uv-.5)*extent.xy,extent.z*.5-depth*ceiling));
        float edge=min(min(uv.x,1.-uv.x)*extent.x,min(uv.y,1.-uv.y)*extent.y);
        float rim=1.-smoothstep(0.,max(.14,pixel),edge);
        float occlusion=1.-exp(-depth*mix(7.,3.1,nearView));
        vec3 color=mix(base,vec3(.18,.078,.028)+base*.10,occlusion);
        color*=.72+.44*shade;
        color+=vec3(.19,.13,.074)*max(0.,shade-.7)*nearView;
        if(heat) {
          // Keep the deepest narrow channels visible when zoomed out.
          float high=d;
          if(nearView<1.){
            vec2 span=pixel*.33/extent.xy;
            for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++)
              high=max(high,depthAt(uv+vec2(float(i),float(j))*span));
          }
          color=ramp(mix(high,depth,nearView))*(.87+.22*shade);
        }
        if(heightInfo.y<.5)color=mix(color,vec3(.32,.38,.45),.60);
        if(!heat && contact.z>=0.){
          // Approximate penumbra cast by the collet and bit in the robot view.
          vec2 offset=pos.xy-contact.xy;
          float d2=dot(offset,offset);
          float broad=dot(offset-vec2(12.,-7.),offset-vec2(12.,-7.));
          color*=1.-.24*exp(-broad/380.)*contact.z-.36*exp(-d2/6.)*contact.z;
        }
        gl_FragColor=vec4(color+rim*.075,1.);
      }`
  });
  const board=new THREE.Mesh(new THREE.BoxGeometry(),shader);
  scene.add(board);
  let hotspots;
  function motionMap(data){
    if(hotspots){
      scene.remove(hotspots);hotspots.geometry.dispose();hotspots.material.dispose();hotspots=null;
    }
    if(data){
      const geo=new THREE.BufferGeometry();
      geo.setAttribute("position",new THREE.Float32BufferAttribute(data.xyz,3));
      geo.setAttribute("level",new THREE.Float32BufferAttribute(data.levels,1));
      const mat=new THREE.ShaderMaterial({
        transparent:true,depthTest:false,depthWrite:false,
        vertexShader:`attribute float level;varying float strength;void main(){
          strength=level;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
          gl_PointSize=strength>1.?13.:2.+strength*3.;
        }`,
        fragmentShader:`varying float strength;void main(){
          float d=length(gl_PointCoord-.5);
          float alpha=1.-smoothstep(.26,.5,d);
          if(strength>1.){
            gl_FragColor=vec4(mix(vec3(1.,.26,.14),vec3(1.,.98,.85),step(.29,d)),
              (1.-smoothstep(.38,.47,d))*smoothstep(.12,.21,d));return;
          }
          vec3 a=mix(vec3(.09,.65,.82),vec3(1.,.72,.16),smoothstep(.49,.81,strength));
          gl_FragColor=vec4(mix(a,vec3(1.,.13,.14),smoothstep(.81,.985,strength)),alpha*.89);
        }`
      });
      hotspots=new THREE.Points(geo,mat);hotspots.renderOrder=5;scene.add(hotspots);
    }
    requestDraw();
  }
  let frame, cfg, dist, size, pending, viewMode="oblique", following=false;
  const follow=document.getElementById("macro");
  function tracking(on){
    following=on;
    follow.setAttribute("aria-pressed",String(on));
  }
  function focus(){
    if(!frame?.pose || !following)return;
    const [,,,,,x,y,z]=frame.pose;
    const target=new THREE.Vector3(x+cfg.originX-cfg.width/2,y+cfg.originY-cfg.height/2,surface.height(x,y));
    cam.position.add(target.clone().sub(controls.target));
    controls.target.copy(target);controls.update();requestDraw();
  }
  follow.onclick=()=>{
    if(!cfg)return;
    if(following){setView(viewMode);return;}
    tracking(true);focus();
    cam.zoom=Math.min(controls.maxZoom,Math.max(2,2*cam.top/36));
    cam.updateProjectionMatrix();requestDraw();
  };
  const marker=document.getElementById("tipMark");
  function resize() {
    const w=host.clientWidth,h=host.clientHeight;
    if(!w||!h||!cfg) return;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1,2));
    renderer.setSize(w,h);
    const top=viewMode==="top";
    const sw=top?cfg.width:cfg.width*.89+cfg.height*.465;
    const sh=top?cfg.height:cfg.width*.385+cfg.height*.735+cfg.thickness*.57;
    const fit=Math.max(sh,sw*h/w);
    cam.top=fit*.61; cam.bottom=-cam.top; cam.right=cam.top*w/h;cam.left=-cam.right;
    cam.updateProjectionMatrix(); requestDraw();
  }
  function draw() {
    if(!frame||!host.clientWidth||!host.clientHeight) return;
    const eye=cam.position.clone().sub(controls.target);
    uniforms.slope.value.set(eye.x/eye.z,eye.y/eye.z);
    const px=2*cam.top/(cam.zoom*host.clientHeight);
    uniforms.pixel.value=px/renderer.getPixelRatio();
    const length=[.01,.02,.05,.1,.2,.5,1,2,5,10,20,50,100,200,500,1000,2000,5000].filter(x=>x<=px*92).pop() || .01;
    scale.textContent=length.toLocaleString("ru-RU")+" мм";
    scale.style.width=(length/px)+"px";
    renderer.render(scene,cam);
    inspect();
    marker.hidden=!frame.position;
    if(frame.position){
      const [,rapid,,,,x,y,z]=frame.position;
      const tip=new THREE.Vector3(x+cfg.originX-cfg.width/2,y+cfg.originY-cfg.height/2,Math.max(z,surface.height(x,y))).project(cam);
      marker.style.left=(tip.x+1)*50+"%";marker.style.top=(1-tip.y)*50+"%";
      marker.classList.toggle("rapid",!!rapid);
    }
  }
  function requestDraw() {
    if (!pending) pending=requestAnimationFrame(()=>{pending=0;draw();});
  }
  function setView(mode) {
    if (!cfg) return;
    tracking(false);viewMode=mode;
    const top=mode==="top";
    controls.target.set(0,0,-cfg.thickness*.5);
    cam.position.set(top?0:dist*.32, top?-dist*.00002:-dist*.61,dist);
    cam.zoom=1;
    resize(); controls.update();requestDraw();
  }
  function setData(result,config,playing=false) {
    const reset=!cfg || ["width","height","thickness","originX","originY"].some(k=>cfg[k]!==config[k]);
    frame=result; cfg=config;
    if(reset) {
      size=Math.max(cfg.width,cfg.height,cfg.thickness);dist=2*size;
      board.geometry.dispose();
      const count=d=>setup.surface?Math.min(240,Math.max(64,Math.ceil(d/1.5))):1;
      board.geometry=new THREE.BoxGeometry(cfg.width,cfg.height,cfg.thickness,count(cfg.width),count(cfg.height),1);
      const positions=board.geometry.attributes.position;
      const survey=new THREE.BufferAttribute(new Float32Array(2*positions.count),2);
      for(let i=0;i<positions.count;i++){
        const x=positions.getX(i)+cfg.width/2-cfg.originX,y=positions.getY(i)+cfg.height/2-cfg.originY;
        const dz=surface.height(x,y);
        survey.setXY(i,dz,surface.inside(x,y)?1:0);
        positions.setZ(i,positions.getZ(i)+dz);
      }
      board.geometry.setAttribute("survey",survey);
      board.position.z=-cfg.thickness*.5;
      uniforms.extent.value.set(cfg.width,cfg.height,cfg.thickness);
      setView(viewMode);
    }
    const {nx,ny,pixels,dx,dy,ceiling}=result;
    let tex=uniforms.field.value;
    if(!tex || tex.image.width!==nx || tex.image.height!==ny) {
      if(tex) tex.dispose();
      tex=new THREE.DataTexture(pixels,nx,ny,renderer.capabilities.isWebGL2?THREE.RedFormat:THREE.LuminanceFormat);
      tex.generateMipmaps=renderer.capabilities.isWebGL2;
      tex.minFilter=tex.generateMipmaps?THREE.LinearMipmapLinearFilter:THREE.LinearFilter;
      tex.magFilter=THREE.LinearFilter;
      uniforms.field.value=tex;
    } else tex.image.data=pixels;
    tex.needsUpdate=true;
    uniforms.pitch.value.set(dx,dy);uniforms.ceiling.value=ceiling;
    focus();
    reach.hidden=arm.setData(frame,cfg,board,playing);
    reach.textContent="Поза за пределами модели руки. Проверьте установку и UCS.";
    requestDraw();
  }
  function zoom(factor) {
    cam.zoom=THREE.MathUtils.clamp(cam.zoom*factor,controls.minZoom,controls.maxZoom);
    cam.updateProjectionMatrix();requestDraw();
  }
  const pointer = new THREE.Vector2(), ray = new THREE.Raycaster();
  function point(e) {
    if(!frame||!host.clientWidth||!host.clientHeight) return;
    const box=host.getBoundingClientRect();
    pointer.set((e.clientX-box.left)*2/box.width-1,1-(e.clientY-box.top)*2/box.height);
    ray.setFromCamera(pointer,cam);
    const q=ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,0,1),0),new THREE.Vector3());
    if(q && setup.surface){
      // Invert the projected top mesh for the cursor and zoom anchor.
      for(let i=0;i<6;i++) {
        const height=surface.height(q.x+cfg.width*.5-cfg.originX,q.y+cfg.height*.5-cfg.originY);
        ray.ray.at((height-ray.ray.origin.z)/ray.ray.direction.z,q);
      }
    }
    if(q && Math.abs(q.x)<=cfg.width*.5 && Math.abs(q.y)<=cfg.height*.5) return q;
  }
  let hover;
  function inspect(){
    const q=hover && point(hover);
    if(!q) {readout.textContent="X —   Y —   Z —";return;}
    const x=q.x+cfg.width*.5,y=q.y+cfg.height*.5;
    const i=Math.min(frame.nx-1,Math.floor(x/frame.dx)),j=Math.min(frame.ny-1,Math.floor(y/frame.dy));
    const d=Math.min(254,frame.pixels[j*frame.nx+i])*frame.ceiling/254;
    const f=n=>n.toFixed(2).replace(".",",");
    const px=x-cfg.originX,py=y-cfg.originY;
    readout.textContent="X "+f(px)+"   Y "+f(py)+(surface.inside(px,py)?
      "   Z ≈ "+f(surface.height(px,py)-(uniforms.relief.value?0:d))+" мм":"   Вне замеров");
  }
  host.addEventListener("pointermove",e=>{hover=e;inspect();});
  host.addEventListener("pointerleave",()=>{hover=null;inspect();});
  host.addEventListener("dblclick",e=>{
    const q=point(e);
    if(q){tracking(false);cam.position.add(q.clone().sub(controls.target));controls.target.copy(q);zoom(2.6);controls.update();}
  });
  controls.addEventListener("change",requestDraw);
  new ResizeObserver(resize).observe(host);
  return {setData,setView,zoom,motionMap,bounds:arm.bounds,freeze:arm.freeze,maxTexture:renderer.capabilities.maxTextureSize,
    heat:(on,relief)=>{
      uniforms.heat.value=on;uniforms.relief.value=relief;
      if(frame)arm.setData(frame,cfg,board);
      requestDraw();
    },
    save:name=>{
      draw();
      const stock=renderer.domElement, robot=arm.canvas;
      let output=stock;
      if(!stock.clientWidth){arm.draw();output=robot;}
      else if(robot.clientWidth){
        output=document.createElement("canvas");
        const vertical=robot.getBoundingClientRect().bottom<=stock.getBoundingClientRect().top+1;
        output.width=vertical?Math.max(robot.width,stock.width):robot.width+stock.width;
        output.height=vertical?robot.height+stock.height:Math.max(robot.height,stock.height);
        const ctx=output.getContext("2d");
        ctx.fillStyle="#233140";ctx.fillRect(0,0,output.width,output.height);
        arm.draw();ctx.drawImage(robot,0,0);ctx.drawImage(stock,vertical?0:robot.width,vertical?robot.height:0);
      }
      output.toBlob(blob=>{
        if(!blob) return;
        const a=document.createElement("a");a.href=URL.createObjectURL(blob);a.download=name;
        a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
      });
    }};
}
