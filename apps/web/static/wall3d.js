/* Rawshan: 3D view of a wall surface -- heightmap / fill plan / small detail.
   Needs three.js r147 as globals (vendor/three/three.min.js + OrbitControls.js).
   Data: GET /rawshan/api/surface?run=... or ?wall=... (rawshan/processes/plaster/surface3d.py).
   Use: var v = RawshanWall3D.mount(div, data, {layer: "height", exaggeration: 10});
        v.setLayer("thickness"); v.setExaggeration(20); v.dispose(); */
(function () {
  "use strict";

  var DIV = [[33, 102, 172], [146, 197, 222], [247, 247, 247], [244, 165, 130], [178, 24, 43]];  // blue-white-red
  var SEQ = [[255, 247, 188], [254, 196, 79], [236, 112, 20], [153, 52, 4]];                    // yellow-brown
  var NO_DATA = [190, 190, 190];
  var LAYERS = {
    height:    { title: "Отклонение от средней плоскости", note: "красное — бугры, синее — ямы", stops: DIV },
    thickness: { title: "Толщина штукатурки",              note: "темнее — толще",               stops: SEQ },
    relief:    { title: "Мелкие неровности",               note: "крупная форма убрана",         stops: DIV }
  };

  function colorAt(stops, t) {
    t = Math.max(0, Math.min(1, t));
    var n = stops.length - 1, k = Math.min(n - 1, Math.floor(t * n)), f = t * n - k, a = stops[k], b = stops[k + 1];
    return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
  }

  function sortedValues(grid) {
    var out = [];
    for (var r = 0; r < grid.length; r++)
      for (var c = 0; c < grid[r].length; c++)
        if (grid[r][c] !== null) out.push(grid[r][c]);
    return out.sort(function (a, b) { return a - b; });
  }

  function pct(sorted, p) {
    return sorted.length ? sorted[Math.min(sorted.length - 1, Math.floor(p / 100 * sorted.length))] : 0;
  }

  // Colour range of a layer: robust to a few wild cells at the scan edges (percentiles, not min/max).
  function rangeFor(name, grid) {
    var v = sortedValues(grid);
    if (name === "thickness") {
      var lo = pct(v, 2);
      return { lo: lo, hi: Math.max(pct(v, 98), lo + 1) };
    }
    var m = Math.max(Math.abs(pct(v, 2)), Math.abs(pct(v, 98)), name === "relief" ? 0.3 : 0.5);
    return { lo: -m, hi: m };
  }

  function fmt(x, signed) { return (signed && x > 0 ? "+" : "") + x.toFixed(1) + " мм"; }

  function mount(container, data, opts) {
    opts = opts || {};
    var layer = data[opts.layer] ? opts.layer : "height";
    var exag = opts.exaggeration || 10;
    var nx = data.nx, ny = data.ny, cell = data.cell_mm, H = data.height;
    var cx = (nx - 1) * cell / 2, cy = (ny - 1) * cell / 2, size = Math.max(nx, ny) * cell;

    container.innerHTML = "";
    container.style.position = "relative";
    var w = container.clientWidth || 640, h = opts.height || 420;

    var renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(window.devicePixelRatio || 1);
    renderer.setSize(w, h);
    renderer.setClearColor(0xf2f2ef);
    container.appendChild(renderer.domElement);

    var scene = new THREE.Scene();
    scene.add(new THREE.AmbientLight(0xffffff, 0.55));
    var sun = new THREE.DirectionalLight(0xffffff, 0.6);
    sun.position.set(-size, size, size * 1.5);   // light from the upper left: bumps cast readable shading
    scene.add(sun);

    // Grid -> vertices. Row 0 of the heightmap is the BOTTOM of the wall, so y grows with the row.
    var pos = new Float32Array(nx * ny * 3), col = new Float32Array(nx * ny * 3), has = new Uint8Array(nx * ny);
    function idx(r, c) { return r * nx + c; }
    for (var r = 0; r < ny; r++)
      for (var c = 0; c < nx; c++) {
        var i = idx(r, c);
        has[i] = H[r][c] !== null ? 1 : 0;
        pos[3 * i] = c * cell - cx;
        pos[3 * i + 1] = r * cell - cy;
      }

    // Two triangles per grid square, only where all three corners have data (holes stay holes).
    var tri = [];
    for (r = 0; r < ny - 1; r++)
      for (c = 0; c < nx - 1; c++) {
        var a = idx(r, c), b = idx(r, c + 1), d = idx(r + 1, c), e = idx(r + 1, c + 1);
        if (has[a] && has[b] && has[e]) tri.push(a, b, e);
        if (has[a] && has[e] && has[d]) tri.push(a, e, d);
      }

    var geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    geo.setAttribute("color", new THREE.BufferAttribute(col, 3));
    geo.setIndex(new THREE.BufferAttribute(new Uint32Array(tri), 1));
    var mesh = new THREE.Mesh(geo, new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide }));
    scene.add(mesh);

    var camera = new THREE.PerspectiveCamera(35, w / h, 1, size * 20);
    camera.position.set(0, -size * 0.35, size * 1.5);   // in front of the wall, a little from below
    var controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 0, 0);
    controls.update();

    var legend = document.createElement("div");
    legend.style.cssText = "position:absolute;left:10px;bottom:10px;padding:6px 10px;border-radius:6px;" +
      "background:rgba(255,255,255,.9);color:#222;font:12px sans-serif;min-width:220px;pointer-events:none";
    container.appendChild(legend);

    function render() { renderer.render(scene, camera); }

    function applyHeights() {
      var Z = layer === "relief" ? data.relief : H;   // small detail: shape from the detail itself, not the big form
      for (var r = 0; r < ny; r++)
        for (var c = 0; c < nx; c++) {
          var v = Z[r][c];
          pos[3 * idx(r, c) + 2] = v === null ? 0 : v * exag;
        }
      geo.attributes.position.needsUpdate = true;
      geo.computeVertexNormals();
    }

    function applyColors() {
      var L = LAYERS[layer], grid = data[layer], rg = rangeFor(layer, grid);
      for (var r = 0; r < ny; r++)
        for (var c = 0; c < nx; c++) {
          var v = grid[r][c], rgb = v === null ? NO_DATA : colorAt(L.stops, (v - rg.lo) / (rg.hi - rg.lo)), i = idx(r, c);
          col[3 * i] = rgb[0] / 255; col[3 * i + 1] = rgb[1] / 255; col[3 * i + 2] = rgb[2] / 255;
        }
      geo.attributes.color.needsUpdate = true;
      var bar = L.stops.map(function (s) { return "rgb(" + s.join(",") + ")"; }).join(",");
      legend.innerHTML = "<b>" + L.title + "</b> — " + L.note +
        '<div style="display:flex;align-items:center;gap:6px;margin-top:4px"><span>' + fmt(rg.lo, layer !== "thickness") + "</span>" +
        '<span style="flex:1;height:8px;border-radius:3px;background:linear-gradient(90deg,' + bar + ')"></span>' +
        "<span>" + fmt(rg.hi, layer !== "thickness") + "</span></div>" +
        '<div style="opacity:.7;margin-top:2px">' + (layer === "thickness" && data.layer_mm ? "мин. слой " + data.layer_mm + " мм · " : "") +
        "рельеф усилен ×" + exag + "</div>";
    }

    applyHeights();
    applyColors();
    controls.addEventListener("change", render);   // draw only when something moves: no busy loop
    render();

    var ro = window.ResizeObserver ? new ResizeObserver(function () {
      var cw = container.clientWidth;
      if (!cw) return;
      renderer.setSize(cw, h);
      camera.aspect = cw / h;
      camera.updateProjectionMatrix();
      render();
    }) : null;
    if (ro) ro.observe(container);

    return {
      setLayer: function (name) {
        if (!data[name]) return false;
        layer = name; applyHeights(); applyColors(); render(); return true;
      },
      setExaggeration: function (k) {
        exag = Math.max(1, Math.min(50, +k || 1)); applyHeights(); applyColors(); render();
      },
      layers: function () { return Object.keys(LAYERS).filter(function (k) { return !!data[k]; }); },
      dispose: function () {
        if (ro) ro.disconnect();
        controls.dispose(); geo.dispose(); mesh.material.dispose(); renderer.dispose();
        container.innerHTML = "";
      }
    };
  }

  window.RawshanWall3D = { mount: mount };
})();