/* Rawshan: 3D preview of a G-code toolpath (milling).
   Needs three.js r147 as globals (vendor/three/three.min.js + OrbitControls.js).
   Data: rawshan/processes/milling/gcode.py preview_data() --
     {paths: [{kind: "cut"|"rapid", line, pts: [[x,y,z],...]}], bounds, cut_bounds: [[x,y,z],[x,y,z]], ...}
   Program coordinates, mm, Z up; (0,0,0) = the program zero.
   Use: var v = RawshanGcode3D.mount(div, data, {height: 420});
        v.showRapids(false); v.highlightLine(12); v.setMarks([[x,y,z,"bad"|"warn",line],...]); v.resetView(); v.dispose();
        v.setProgress(line) -- во время работы: строки раньше -- «пройдено», эта -- текущая, null -- обычный вид;
        v.setTool([x,y,z], running) -- фреза (конус остриём вниз) в точке программы, null -- убрать. */
(function () {
  "use strict";
  var CUT = 0x1f6fd6, CUT_HI = 0xff7a00, CUT_DONE = 0xb4bcc6, RAPID = 0xd23c3c, BOX = 0x9aa3ad;
  var TOOL_RUN = 0xff7a00, TOOL_IDLE = 0x5a6470;

  function mount(host, data, opts) {
    opts = opts || {};
    var W = host.clientWidth || 640, H = opts.height || 420;
    var scene = new THREE.Scene();
    scene.background = new THREE.Color(opts.background || 0xffffff);
    var renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(window.devicePixelRatio || 1);
    renderer.setSize(W, H);
    host.innerHTML = "";
    host.appendChild(renderer.domElement);

    var lo = data.bounds ? data.bounds[0] : [0, 0, 0], hi = data.bounds ? data.bounds[1] : [10, 10, 10];
    var size = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], 10);
    var centre = new THREE.Vector3((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2);

    var camera = new THREE.PerspectiveCamera(40, W / H, size / 1000, size * 50);
    camera.up.set(0, 0, 1);
    var controls = new THREE.OrbitControls(camera, renderer.domElement);

    function resetView() {
      camera.position.set(centre.x + size * 0.6, centre.y - size * 1.4, centre.z + size * 1.0);
      controls.target.copy(centre);
      controls.update();
    }

    // toolpath: cuts as one LineSegments, rapids as dashed LineSegments; per-source-line ranges for highlighting
    function segs(kind) {
      var v = [], ranges = {};
      data.paths.forEach(function (p) {
        if (p.kind !== kind) return;
        var from = v.length / 3;
        for (var i = 1; i < p.pts.length; i++) v.push.apply(v, p.pts[i - 1].concat(p.pts[i]));
        (ranges[p.line] = ranges[p.line] || []).push([from, v.length / 3]);
      });
      var g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.Float32BufferAttribute(v, 3));
      return { geom: g, ranges: ranges, n: v.length / 3 };
    }
    var cut = segs("cut"), rapid = segs("rapid");
    var cutColors = new Float32Array(cut.n * 3), colorAttr = new THREE.BufferAttribute(cutColors, 3);
    cut.geom.setAttribute("color", colorAttr);
    function fill(from, to, col) {
      for (var i = from; i < to; i++) { cutColors[3 * i] = col.r; cutColors[3 * i + 1] = col.g; cutColors[3 * i + 2] = col.b; }
    }
    // line -- подсветить строку; done -- строки раньше неё серые (пройдено)
    function paintCuts(line, done) {
      var c = new THREE.Color(CUT), h = new THREE.Color(CUT_HI), d = new THREE.Color(CUT_DONE);
      fill(0, cut.n, c);
      if (done && line) Object.keys(cut.ranges).forEach(function (ln) {
        if (+ln < line) cut.ranges[ln].forEach(function (r) { fill(r[0], r[1], d); });
      });
      (cut.ranges[line] || []).forEach(function (r) { fill(r[0], r[1], h); });
      colorAttr.needsUpdate = true;
    }
    paintCuts(null);
    var cutLines = new THREE.LineSegments(cut.geom, new THREE.LineBasicMaterial({ vertexColors: true }));
    var rapidLines = new THREE.LineSegments(rapid.geom, new THREE.LineDashedMaterial({
      color: RAPID, dashSize: size / 120, gapSize: size / 120 }));
    rapidLines.computeLineDistances();
    scene.add(cutLines, rapidLines);

    // program zero: X red, Y green, Z blue; grid on Z = 0; box around the cuts
    var axes = new THREE.AxesHelper(size * 0.15);
    scene.add(axes);
    var gsz = Math.ceil(size * 1.4 / 10) * 10;
    var grid = new THREE.GridHelper(gsz, Math.min(60, gsz / 10), 0xc8cdd3, 0xe6e9ec);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(centre.x, centre.y, 0);
    scene.add(grid);
    var cb = data.cut_bounds || data.bounds;           // grey box: around the cuts only
    if (cb) {
      var bg = new THREE.BoxGeometry(Math.max(cb[1][0] - cb[0][0], 0.01), Math.max(cb[1][1] - cb[0][1], 0.01),
                                     Math.max(cb[1][2] - cb[0][2], 0.01));
      var box = new THREE.LineSegments(new THREE.EdgesGeometry(bg), new THREE.LineBasicMaterial({ color: BOX }));
      box.position.set((cb[0][0] + cb[1][0]) / 2, (cb[0][1] + cb[1][1]) / 2, (cb[0][2] + cb[1][2]) / 2);
      scene.add(box);
    }

    resetView();
    var alive = true;
    (function loop() { if (!alive) return; requestAnimationFrame(loop); renderer.render(scene, camera); })();
    function onResize() {
      var w = host.clientWidth || W;
      renderer.setSize(w, H); camera.aspect = w / H; camera.updateProjectionMatrix();
    }
    window.addEventListener("resize", onResize);

    // check result: flagged points (red = cannot, yellow = close to a limit) on top of the path
    var marks = null;
    function setMarks(list) {
      if (marks) { scene.remove(marks); marks.geometry.dispose(); marks.material.dispose(); marks = null; }
      if (!list || !list.length) return;
      var pos = [], col = [], red = new THREE.Color(0xe0182d), yel = new THREE.Color(0xf0a000);
      list.forEach(function (m) {
        pos.push(m[0], m[1], m[2]);
        var c = m[3] === "bad" ? red : yel;
        col.push(c.r, c.g, c.b);
      });
      var g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
      g.setAttribute("color", new THREE.Float32BufferAttribute(col, 3));
      marks = new THREE.Points(g, new THREE.PointsMaterial({ size: 7, sizeAttenuation: false, vertexColors: true,
                                                              depthTest: false }));
      marks.renderOrder = 10;
      scene.add(marks);
    }

    // фреза: конус остриём в точке (размер -- от габарита программы, чтобы было видно)
    var tool = null, toolMat = null;
    function setTool(p, running) {
      if (!p) { if (tool) tool.visible = false; return; }
      if (!tool) {
        var r = Math.max(size * 0.012, 0.5), len = Math.max(size * 0.06, 3);
        toolMat = new THREE.MeshBasicMaterial({ color: TOOL_IDLE, transparent: true, opacity: 0.85, depthTest: false });
        var cone = new THREE.Mesh(new THREE.ConeGeometry(r, len, 20), toolMat);
        cone.rotation.x = -Math.PI / 2;                  // остриём вниз по Z
        cone.position.z = len / 2;
        var shank = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.55, r * 0.55, len * 1.6, 16), toolMat);
        shank.rotation.x = Math.PI / 2;
        shank.position.z = len + len * 0.8;
        tool = new THREE.Group();
        tool.add(cone, shank);
        tool.renderOrder = 11; cone.renderOrder = 11; shank.renderOrder = 11;
        scene.add(tool);
      }
      toolMat.color.setHex(running ? TOOL_RUN : TOOL_IDLE);
      tool.position.set(p[0], p[1], p[2]);
      tool.visible = true;
    }

    return {
      setMarks: setMarks,
      setTool: setTool,
      setProgress: function (line) { paintCuts(line, true); },
      showRapids: function (on) { rapidLines.visible = !!on; },
      highlightLine: function (line) { paintCuts(line); },
      resetView: resetView,
      dispose: function () {
        alive = false;
        window.removeEventListener("resize", onResize);
        controls.dispose(); renderer.dispose();
        scene.traverse(function (o) { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); });
        host.innerHTML = "";
      }
    };
  }

  window.RawshanGcode3D = { mount: mount };
})();
