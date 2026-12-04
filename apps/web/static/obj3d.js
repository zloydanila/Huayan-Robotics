/* Rawshan: 3D view of a scanned part (object scan, rawshan/scan/object/mesh.py -> mesh.bin).
   Needs three.js r147 as globals (vendor/three/three.min.js + OrbitControls.js).
   mesh.bin: "RSM1", uint32 nVertices, uint32 nTriangles, float32 xyz (mm, robot base, Z up) x nVertices,
             uint32 i j k x nTriangles; little-endian.
   Use: RawshanObject3D.mount(div, url, {height: 380}).then(function (v) { ... v.resetView(); v.dispose(); }) */
(function () {
  "use strict";

  function parse(buf) {
    var dv = new DataView(buf);
    var magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
    if (magic !== "RSM1") throw new Error("не mesh.bin");
    var nv = dv.getUint32(4, true), nt = dv.getUint32(8, true);
    var pos = new Float32Array(buf, 12, nv * 3);
    var idx = new Uint32Array(buf, 12 + nv * 12, nt * 3);
    return { pos: pos, idx: idx, nv: nv, nt: nt };
  }

  // height above the lowest point -> blue .. green .. yellow (like the preview's viridis)
  var STOPS = [[0.27, 0.0, 0.33], [0.23, 0.32, 0.55], [0.13, 0.57, 0.55], [0.37, 0.79, 0.38], [0.99, 0.91, 0.14]];
  function ramp(t) {
    t = Math.max(0, Math.min(1, t)) * (STOPS.length - 1);
    var i = Math.min(STOPS.length - 2, Math.floor(t)), f = t - i, a = STOPS[i], b = STOPS[i + 1];
    return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
  }

  function mount(host, url, opts) {
    opts = opts || {};
    return fetch(url).then(function (r) {
      if (!r.ok) throw new Error("нет файла модели (" + r.status + ")");
      return r.arrayBuffer();
    }).then(function (buf) {
      var m = parse(buf);
      var W = host.clientWidth || 640, H = opts.height || 380;
      var scene = new THREE.Scene();
      scene.background = new THREE.Color(opts.background || 0xffffff);
      var renderer = new THREE.WebGLRenderer({ antialias: true });
      renderer.setPixelRatio(window.devicePixelRatio || 1);
      renderer.setSize(W, H);
      host.innerHTML = "";
      host.appendChild(renderer.domElement);

      var g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(m.pos, 3));
      g.setIndex(new THREE.BufferAttribute(m.idx, 1));
      g.computeVertexNormals();
      g.computeBoundingBox();
      var bb = g.boundingBox, zlo = bb.min.z, zh = Math.max(1, bb.max.z - zlo);
      var col = new Float32Array(m.nv * 3);
      for (var i = 0; i < m.nv; i++) {
        var c = ramp((m.pos[3 * i + 2] - zlo) / zh);
        col[3 * i] = c[0]; col[3 * i + 1] = c[1]; col[3 * i + 2] = c[2];
      }
      g.setAttribute("color", new THREE.BufferAttribute(col, 3));
      var mesh = new THREE.Mesh(g, new THREE.MeshStandardMaterial({
        vertexColors: true, roughness: 0.75, metalness: 0.0, side: THREE.DoubleSide }));
      scene.add(mesh);

      var size = Math.max(bb.max.x - bb.min.x, bb.max.y - bb.min.y, zh, 10);
      var centre = new THREE.Vector3((bb.min.x + bb.max.x) / 2, (bb.min.y + bb.max.y) / 2, (bb.min.z + bb.max.z) / 2);
      // the table under the part: a light square at the lowest point
      var floor = new THREE.Mesh(new THREE.PlaneGeometry(size * 1.6, size * 1.6),
        new THREE.MeshBasicMaterial({ color: 0xe9ecef, side: THREE.DoubleSide }));
      floor.position.set(centre.x, centre.y, zlo - 1);
      scene.add(floor);

      scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 0.75));
      var sun = new THREE.DirectionalLight(0xffffff, 0.7);
      scene.add(sun);

      var camera = new THREE.PerspectiveCamera(40, W / H, size / 1000, size * 50);
      camera.up.set(0, 0, 1);
      var controls = new THREE.OrbitControls(camera, renderer.domElement);
      function resetView() {
        camera.position.set(centre.x + size * 0.7, centre.y - size * 1.2, centre.z + size * 0.9);
        controls.target.copy(centre);
        controls.update();
      }
      resetView();

      var alive = true;
      (function loop() {
        if (!alive) return;
        sun.position.copy(camera.position);            // light from the viewer: every side readable
        renderer.render(scene, camera);
        requestAnimationFrame(loop);
      })();
      function onResize() {
        var w = host.clientWidth || W;
        renderer.setSize(w, H);
        camera.aspect = w / H;
        camera.updateProjectionMatrix();
      }
      window.addEventListener("resize", onResize);
      return {
        triangles: m.nt,
        size_mm: [bb.max.x - bb.min.x, bb.max.y - bb.min.y, zh],
        resetView: resetView,
        dispose: function () {
          alive = false;
          window.removeEventListener("resize", onResize);
          controls.dispose(); g.dispose(); renderer.dispose();
          host.innerHTML = "";
        }
      };
    });
  }

  window.RawshanObject3D = { mount: mount, parse: parse };
})();
