/* Exploded view of the V2 stage.
   Loads the positioned STLs in cad/assembly/ (same files the simulator uses) and moves each part
   along its assembly direction. three.js r128 is loaded from cdnjs only when the viewer scrolls into view.
   CAD frame: x along the track, y across, z up (mm). Scene frame: x = X-17, y = Z, z = -(Y+12). */
(function () {
  const box = document.getElementById('explode');
  if (!box) return;
  const view = box.querySelector('.xv-view'), msg = box.querySelector('.xv-msg'), slider = box.querySelector('#xvT'),
        out = box.querySelector('#xvOut'), playBtn = box.querySelector('#xvPlay'), labelsBox = box.querySelector('.xv-labels'),
        labChk = box.querySelector('#xvLab');

  // name, colour, explode offset [dx, dy, dz] in CAD mm, assembly step (lower = moves first when exploding), label
  const PARTS = [
    ['A01_track',            0xf2c230, [0, 0, 0],      0, 'Track, rail and rack'],
    ['A03_gear',             0xecece6, [0, 70, 25],    1, 'Gear, 64 teeth'],
    ['R04_drive_horn',       0xb9bec6, [0, 70, 45],    1, ''],
    ['A02_cart',             0xecece6, [0, 0, 70],     2, 'Cart'],
    ['R01_drive_servo',      0x2b2f36, [0, 60, 130],    3, 'Drive servo (270°)'],
    ['R02_steering_servo',   0x2b2f36, [0, -40, 125],  3, 'Steering servo (270°)'],
    ['R05_steering_horn',    0xb9bec6, [0, -40, 175],  4, ''],
    ['A04_head_bracket',     0xecece6, [0, -40, 235],  5, 'Head bracket'],
    ['R03_continuous_servo', 0x2b2f36, [0, -120, 235], 6, 'Spin servo (continuous)'],
    ['R06_continuous_horn',  0xb9bec6, [0, -80, 235],  6, ''],
    ['A05_magnet_holder',    0xecece6, [0, -10, 235],  7, 'Magnet holder'],
    ['R07_magnet',           0xe6261f, [0, 30, 300],   8, 'N52 magnet, 19 mm'],
    ['A06_leg_40mm_1',       0xf2c230, [-60, -60, 0],  9, 'Legs (×4), 40 mm (designed; testing used adjustable legs)'],
    ['A06_leg_40mm_2',       0xf2c230, [60, -60, 0],   9, ''],
    ['A06_leg_40mm_3',       0xf2c230, [60, 60, 0],    9, ''],
    ['A06_leg_40mm_4',       0xf2c230, [-60, 60, 0],   9, ''],
    ['A07_platform_sheet',   0x6fc3bd, [0, 0, 360],   10, 'Platform sheet (robot sits here)']
  ];
  const STEPS = 10, LAG = 0.06;               // each step starts 6% of the slider later than the one before
  const toScene = (x, y, z) => [x - 17, z, -(y + 12)];

  let THREE, renderer, scene, cam, meshes = [], t = 0, target = 0, playing = false, dir = 1, visible = false, started = false;
  const orbit = { th: 0.9, ph: 1.12, r: 560 };

  function ease(p) { p = Math.min(1, Math.max(0, p)); return p * p * (3 - 2 * p); }
  function partProgress(step) { return ease((t - step * LAG) / (1 - STEPS * LAG)); }

  function loadScript(src) {
    return new Promise((ok, fail) => { const s = document.createElement('script'); s.src = src; s.onload = ok; s.onerror = fail; document.head.appendChild(s); });
  }
  function parseSTL(buf) {
    const dv = new DataView(buf), n = dv.getUint32(80, true), pos = new Float32Array(n * 9);
    for (let i = 0; i < n; i++) {
      const o = 84 + i * 50 + 12;
      for (let v = 0; v < 3; v++) {
        const p = toScene(dv.getFloat32(o + v * 12, true), dv.getFloat32(o + v * 12 + 4, true), dv.getFloat32(o + v * 12 + 8, true));
        pos.set(p, i * 9 + v * 3);
      }
    }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.computeVertexNormals(); g.computeBoundingBox(); return g;
  }

  function start() {
    if (started) return; started = true;
    msg.textContent = 'Loading three.js…';
    const okGL = (() => { try { const c = document.createElement('canvas'); return !!(c.getContext('webgl') || c.getContext('experimental-webgl')); } catch (e) { return false; } })();
    if (!okGL) { msg.textContent = 'This browser has WebGL turned off, so the 3D exploded view cannot run. The renders above show the same assembly.'; return; }
    loadScript('https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js').then(() => {
      THREE = window.THREE; setup();
      let done = 0;
      msg.textContent = 'Loading the CAD parts (about 7 MB)…';
      return Promise.all(PARTS.map(([name, col, off, step, label]) =>
        fetch('cad/assembly/' + name + '.stl').then(r => { if (!r.ok) throw new Error(name); return r.arrayBuffer(); }).then(buf => {
          const sheet = name === 'A07_platform_sheet';
          const mat = new THREE.MeshStandardMaterial({ color: col, roughness: 0.7, metalness: name === 'R07_magnet' ? 0.3 : 0.05,
            side: THREE.DoubleSide, transparent: sheet, opacity: sheet ? 0.55 : 1 });
          const geo = parseSTL(buf), mesh = new THREE.Mesh(geo, mat);
          const c = new THREE.Vector3(); geo.boundingBox.getCenter(c);
          mesh.userData = { off: toScene(off[0] + 17, off[1] - 12, off[2]), step, label, center: c };
          scene.add(mesh); meshes.push(mesh);
          if (label) { const d = document.createElement('div'); d.className = 'xv-label'; d.textContent = label; labelsBox.appendChild(d); mesh.userData.el = d; }
          msg.textContent = 'Loading the CAD parts… ' + (++done) + ' / ' + PARTS.length;
        })));
    }).then(() => {
      msg.hidden = true; box.classList.add('ready');
      const reduce = window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches;
      t = reduce ? 1 : 0; dir = 1; playing = !reduce; slider.value = t; place(); draw();
      if (playing) { playBtn.textContent = 'Pause'; loop(); }
    }).catch(() => {
      msg.hidden = false;
      msg.textContent = 'The CAD files could not load. The exploded view works on the project website (it reads the STLs in cad/assembly/), not from a copy opened as a local file.';
    });
  }

  function setup() {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    view.appendChild(renderer.domElement);
    scene = new THREE.Scene();
    cam = new THREE.PerspectiveCamera(35, 1, 5, 5000);
    scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f99, 0.85));
    const key = new THREE.DirectionalLight(0xffffff, 0.75); key.position.set(300, 500, 400); scene.add(key);
    const fill = new THREE.DirectionalLight(0xffffff, 0.3); fill.position.set(-400, 200, -300); scene.add(fill);
    const grid = new THREE.GridHelper(600, 30, 0x9aa1ab, 0xc9ced6); grid.material.transparent = true; grid.material.opacity = 0.35; scene.add(grid);
    new ResizeObserver(() => { resize(); draw(); }).observe(view); resize();

    // drag to orbit (horizontal drags on touch screens; vertical swipes still scroll the page)
    let drag = null;
    const cv = renderer.domElement;
    cv.addEventListener('pointerdown', e => { drag = { x: e.clientX, y: e.clientY, th: orbit.th, ph: orbit.ph }; cv.setPointerCapture(e.pointerId); });
    cv.addEventListener('pointermove', e => {
      if (!drag) return;
      orbit.th = drag.th - (e.clientX - drag.x) * 0.008;
      if (e.pointerType === 'mouse') orbit.ph = Math.min(1.5, Math.max(0.25, drag.ph - (e.clientY - drag.y) * 0.006));
      draw();
    });
    const end = () => { drag = null; }; cv.addEventListener('pointerup', end); cv.addEventListener('pointercancel', end);
    box.querySelector('#xvIn').addEventListener('click', () => { orbit.r = Math.max(200, orbit.r * 0.8); draw(); });
    box.querySelector('#xvOutZ').addEventListener('click', () => { orbit.r = Math.min(1600, orbit.r / 0.8); draw(); });
    box.querySelector('#xvView').addEventListener('click', () => { orbit.th = 0.9; orbit.ph = 1.12; orbit.r = 560; draw(); });
  }

  function resize() { const w = view.clientWidth, h = view.clientHeight; renderer.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); }

  function place() {
    for (const m of meshes) { const p = partProgress(m.userData.step), o = m.userData.off; m.position.set(o[0] * p, o[1] * p, o[2] * p); }
    out.textContent = Math.round(t * 100) + '%';
  }

  function draw() {
    if (!renderer) return;
    const tgtY = 70 + 175 * t, r = orbit.r * (1 + 1.05 * t);
    cam.position.set(r * Math.sin(orbit.ph) * Math.sin(orbit.th), tgtY + r * Math.cos(orbit.ph), r * Math.sin(orbit.ph) * Math.cos(orbit.th));
    cam.lookAt(0, tgtY, 0);
    renderer.render(scene, cam);
    // part labels: shown once the parts have separated
    const show = labChk.checked && t > 0.55, w = view.clientWidth, h = view.clientHeight;
    for (const m of meshes) {
      const el = m.userData.el; if (!el) continue;
      if (!show) { el.style.opacity = 0; continue; }
      const v = m.userData.center.clone().add(m.position).project(cam);
      el.style.opacity = Math.min(1, (t - 0.55) / 0.2);
      el.style.transform = `translate(${(v.x * 0.5 + 0.5) * w}px, ${(-v.y * 0.5 + 0.5) * h}px) translate(-5px, -50%)`;
    }
  }

  let last = 0;
  function loop(now) {
    if (!playing) return;
    const dt = last && now ? Math.min(0.05, (now - last) / 1000) : 0; last = now || 0;
    t += dir * dt / 2.6;                                  // about 2.6 s from assembled to fully exploded
    if (dir > 0 && t >= 1) { t = 1; playing = false; }
    if (dir < 0 && t <= 0) { t = 0; playing = false; }
    slider.value = t; place(); draw();
    if (!playing) { playBtn.textContent = t >= 1 ? 'Assemble' : 'Explode'; last = 0; return; }
    if (visible) requestAnimationFrame(loop); else { last = 0; }
  }

  slider.addEventListener('input', () => { playing = false; last = 0; t = +slider.value; playBtn.textContent = t > 0.5 ? 'Assemble' : 'Explode'; place(); draw(); });
  playBtn.addEventListener('click', () => {
    if (!renderer || !meshes.length) return;
    if (playing) { playing = false; last = 0; playBtn.textContent = dir > 0 ? 'Explode' : 'Assemble'; return; }
    dir = t >= 0.5 ? -1 : 1; playing = true; playBtn.textContent = 'Pause'; requestAnimationFrame(loop);
  });
  labChk.addEventListener('change', draw);

  new IntersectionObserver(es => {
    for (const e of es) {
      visible = e.isIntersecting;
      if (visible) { start(); if (playing) requestAnimationFrame(loop); }
    }
  }, { rootMargin: '200px' }).observe(box);
})();
