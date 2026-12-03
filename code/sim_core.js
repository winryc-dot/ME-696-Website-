/* ME 696 magnetic soft robot simulator — physics core
 * Units inside the solver: length mm, force µN, torque/energy µN·mm (= nJ), field T, angles rad.
 * Robot: inextensible chain of N rigid segments (Kirchhoff rod, reduced order) in the vertical x–z plane.
 *   generalized coordinates q = [x0, z0, θ0 .. θ(N-1)]  (base node + segment angles)
 * Energy:  U = Σ ½ k (Δθ − κ0 l)²            bending (k = E w h³ / 12 l)
 *            − Σ M w h l (m̂_j · B(c_j))      magnetic (m̂_j at angle θ_j + φ_j, body-fixed profile)
 *            + Σ ρ g w h l z_cj               gravity
 *            + contact penalties (ground, obstacles, self-contact) + friction anchors (Coulomb)
 * Field models:
 *   'baseline' : spatially uniform B = B(robot centre), torque only (assumption of Hu et al. 2018)
 *   'refined'  : full point-dipole field of the cube magnet at every segment  → spatially varying torque
 *                + magnetic gradient force  F = ∇(m·B), gravity and friction
 * Quasi-static: inertia neglected (mm-scale, field rotation ≤ a few Hz); each actuation step is an
 * energy minimisation (L-BFGS) followed by a Coulomb friction-anchor update.
 */
(function (root) {
  'use strict';
  const MU0_4PI = 1e-7;

  function defaults() {
    return {
      // robot (Hu et al., Nature 2018, Fig. 1a; material values from their SI — verify)
      L: 3.7, w: 1.5, h: 0.185, N: 30,
      E: 84.5e3,           // Pa
      M: 62e3,             // A/m, remanent magnetisation magnitude
      rho: 1827,           // kg/m³ (Ecoflex 00-10 : NdFeB = 1:1 by mass)
      profile: 'harmonic', // 'harmonic' | 'uniform' | 'halfwave'
      beta: 45,            // deg, phase of the harmonic profile
      waves: 1,            // wavelengths along L (harmonic)
      dir: -1,             // +1/-1 sense of rotation of m along s
      kappa0: 0,           // 1/mm residual (pre-stress) curvature
      mu: 0.6,             // friction coefficient
      // magnet (N52 19.05 mm cube, Br = 1.48 T → m = Br V / μ0)
      mMag: 8.1,           // A·m²
      d: 40,               // mm, magnet centre below the robot surface
      magX: 0,             // mm, magnet x (cart position)
      magAngle: 90,        // deg, direction of the magnet moment in the x–z plane (CCW from +x)
      model: 'refined',    // 'baseline' | 'refined'
      gravity: true, ground: true,
      uniform: null,       // {B: T, ang: deg} → override with a uniform field (validation)
      obstacles: [],       // [{x0, x1, hgt}]  rectangles standing on the ground (mm)
      Kc: 4000,            // contact stiffness µN/mm
    };
  }

  // ---------------- magnetic field of the point dipole (in the plane y = 0) ----------------
  function dipoleB(P, x, z) {
    const a = P.magAngle * Math.PI / 180;
    const mx = P.mMag * Math.cos(a), mz = P.mMag * Math.sin(a);
    const rx = (x - P.magX) * 1e-3, rz = (z + P.d) * 1e-3;        // m
    const r2 = rx * rx + rz * rz, r = Math.sqrt(r2), r5 = r2 * r2 * r;
    const mr = mx * rx + mz * rz;
    return [MU0_4PI * (3 * mr * rx / r5 - mx / (r2 * r)), MU0_4PI * (3 * mr * rz / r5 - mz / (r2 * r))];
  }

  function profileAngle(P, s) {               // body-frame angle of m at arc length s
    if (P.profile === 'uniform') return 0;
    if (P.profile === 'halfwave') return P.dir * Math.PI * s / P.L + P.beta * Math.PI / 180;
    return P.dir * 2 * Math.PI * P.waves * s / P.L + P.beta * Math.PI / 180;
  }

  // ---------------- robot ----------------
  function makeRobot(P, x0) {
    const N = P.N, l = P.L / N, th = new Float64Array(N);
    const r = { N, l, x0: (x0 === undefined ? -P.L / 2 : x0), z0: P.h / 2, th, phi: new Float64Array(N), anchors: new Map() };
    for (let j = 0; j < N; j++) r.phi[j] = profileAngle(P, (j + 0.5) * l);
    return r;
  }
  function nodes(r, q) {
    const N = r.N, l = r.l, X = new Float64Array(N + 1), Z = new Float64Array(N + 1);
    X[0] = q[0]; Z[0] = q[1];
    for (let j = 0; j < N; j++) { X[j + 1] = X[j] + l * Math.cos(q[2 + j]); Z[j + 1] = Z[j] + l * Math.sin(q[2 + j]); }
    return [X, Z];
  }
  function getQ(r) { const q = new Float64Array(r.N + 2); q[0] = r.x0; q[1] = r.z0; q.set(r.th, 2); return q; }
  function setQ(r, q) { r.x0 = q[0]; r.z0 = q[1]; r.th.set(q.subarray(2)); }

  // contact geometry: returns list of {n:[nx,nz], pen, t:[tx,tz], s (tangential coord), key}
  function contacts(P, x, z) {
    const out = [], g = P.h / 2;                       // centre line sits h/2 above surfaces
    if (P.ground && z < g) out.push({ n: [0, 1], pen: g - z, t: [1, 0], s: x, key: 'g' });
    for (let k = 0; k < P.obstacles.length; k++) {
      const o = P.obstacles[k];
      const xa = o.x0 - g, xb = o.x1 + g, top = o.hgt + g;
      if (x > xa && x < xb && z < top) {
        const dl = x - xa, dr = xb - x, dt = top - z;
        const m = Math.min(dl, dr, dt);
        if (m === dt) out.push({ n: [0, 1], pen: dt, t: [1, 0], s: x, key: 'o' + k + 't' });
        else if (m === dl) out.push({ n: [-1, 0], pen: dl, t: [0, 1], s: z, key: 'o' + k + 'l' });
        else out.push({ n: [1, 0], pen: dr, t: [0, 1], s: z, key: 'o' + k + 'r' });
      }
    }
    return out;
  }

  // ---------------- energy + gradient ----------------
  function energyGrad(P, r, q, Bfun, grad, extra) {
    const N = r.N, l = r.l, kb = P.E * P.w * P.h ** 3 / (12 * l);
    const muSeg = P.M * P.w * P.h * l;               // µN·mm per tesla
    const wSeg = P.gravity ? P.rho * P.w * P.h * l * 1e-9 * 9.81 * 1e6 : 0;  // µN
    const [X, Z] = nodes(r, q);
    const FX = new Float64Array(N + 1), FZ = new Float64Array(N + 1);
    const G = new Float64Array(N);
    let U = 0;
    // bending
    for (let j = 1; j < N; j++) {
      const e = q[2 + j] - q[1 + j] - P.kappa0 * l;
      U += 0.5 * kb * e * e; G[j] += kb * e; G[j - 1] -= kb * e;
    }
    if (extra && extra.clampMid) { const jm = N >> 1, e = q[2 + jm] - extra.clampMid.ang; U += 0.5 * 1e6 * e * e; G[jm] += 1e6 * e; }
    // magnetic + gravity (segment centres)
    const dlt = 1e-3;
    for (let j = 0; j < N; j++) {
      const a = q[2 + j] + r.phi[j], mx = Math.cos(a), mz = Math.sin(a);
      const cx = 0.5 * (X[j] + X[j + 1]), cz = 0.5 * (Z[j] + Z[j + 1]);
      const B = Bfun(cx, cz);
      U -= muSeg * (mx * B[0] + mz * B[1]);
      G[j] -= muSeg * (mx * B[1] - mz * B[0]);
      let fx = 0, fz = -wSeg;
      U += wSeg * cz;
      if (Bfun.varies) {                               // gradient force (refined model)
        const bxp = Bfun(cx + dlt, cz), bxm = Bfun(cx - dlt, cz), bzp = Bfun(cx, cz + dlt), bzm = Bfun(cx, cz - dlt);
        fx += muSeg * (mx * (bxp[0] - bxm[0]) + mz * (bxp[1] - bxm[1])) / (2 * dlt);
        fz += muSeg * (mx * (bzp[0] - bzm[0]) + mz * (bzp[1] - bzm[1])) / (2 * dlt);
      }
      FX[j] += 0.5 * fx; FZ[j] += 0.5 * fz; FX[j + 1] += 0.5 * fx; FZ[j + 1] += 0.5 * fz;
    }
    // contacts + friction anchors
    const K = P.Kc;
    for (let i = 0; i <= N; i++) {
      for (const c of contacts(P, X[i], Z[i])) {
        U += 0.5 * K * c.pen * c.pen;
        FX[i] += K * c.pen * c.n[0]; FZ[i] += K * c.pen * c.n[1];
        const an = r.anchors.get(i);
        if (an) {                                       // tangential spring to the node's start-of-step point
          const ds = (X[i] - an.x) * c.t[0] + (Z[i] - an.z) * c.t[1];
          U += 0.5 * K * ds * ds;
          FX[i] -= K * ds * c.t[0]; FZ[i] -= K * ds * c.t[1];
        }
      }
    }
    // self-contact (non-neighbour nodes closer than the thickness)
    const hs = P.h, Ks = K;
    for (let i = 0; i <= N; i++) for (let k = i + 3; k <= N; k++) {
      const dx = X[k] - X[i], dz = Z[k] - Z[i], d2 = dx * dx + dz * dz;
      if (d2 < hs * hs) {
        const d = Math.sqrt(d2) + 1e-12, pen = hs - d; U += 0.5 * Ks * pen * pen;
        const f = Ks * pen / d; FX[k] += f * dx; FZ[k] += f * dz; FX[i] -= f * dx; FZ[i] -= f * dz;
      }
    }
    if (grad) {
      let sx = 0, sz = 0;
      for (let j = N - 1; j >= 0; j--) {               // suffix sums of node forces
        sx += FX[j + 1]; sz += FZ[j + 1];
        const tx = l * Math.cos(q[2 + j]), tz = l * Math.sin(q[2 + j]);
        grad[2 + j] = G[j] - (tx * sz - tz * sx);
      }
      sx += FX[0]; sz += FZ[0];
      grad[0] = -sx; grad[1] = -sz;
      if (extra && extra.fixBase) { grad[0] = 0; grad[1] = 0; }
    }
    return U;
  }

  // ---------------- L-BFGS ----------------
  function lbfgs(f, q, maxIt, tol) {
    const n = q.length, m = 8, S = [], Y = [], g = new Float64Array(n);
    let fx = f(q, g);
    for (let it = 0; it < maxIt; it++) {
      let gn = 0; for (let i = 0; i < n; i++) gn = Math.max(gn, Math.abs(g[i]));
      if (gn < tol) break;
      const d = Float64Array.from(g, v => -v), al = [];
      for (let k = S.length - 1; k >= 0; k--) {
        let rho = 0, sd = 0; for (let i = 0; i < n; i++) { rho += Y[k][i] * S[k][i]; sd += S[k][i] * d[i]; }
        const a = sd / rho; al[k] = a; for (let i = 0; i < n; i++) d[i] -= a * Y[k][i];
      }
      if (S.length) {
        const k = S.length - 1; let sy = 0, yy = 0;
        for (let i = 0; i < n; i++) { sy += S[k][i] * Y[k][i]; yy += Y[k][i] * Y[k][i]; }
        const gam = sy / yy; for (let i = 0; i < n; i++) d[i] *= gam;
      } else { const sc = 1e-4 / Math.max(gn, 1e-9); for (let i = 0; i < n; i++) d[i] *= sc * gn > 1e-3 ? 1 : 1; let mx = 0; for (let i = 0; i < n; i++) mx = Math.max(mx, Math.abs(d[i])); const c = 0.01 / mx; for (let i = 0; i < n; i++) d[i] *= c; }
      for (let k = 0; k < S.length; k++) {
        let rho = 0, yd = 0; for (let i = 0; i < n; i++) { rho += Y[k][i] * S[k][i]; yd += Y[k][i] * d[i]; }
        const b = yd / rho; for (let i = 0; i < n; i++) d[i] += S[k][i] * (al[k] - b);
      }
      let gd = 0; for (let i = 0; i < n; i++) gd += g[i] * d[i];
      if (gd >= 0) { for (let i = 0; i < n; i++) d[i] = -g[i] * 1e-5; gd = 0; for (let i = 0; i < n; i++) gd += g[i] * d[i]; S.length = 0; Y.length = 0; }
      let mx = 0; for (let i = 0; i < n; i++) mx = Math.max(mx, Math.abs(d[i]));
      let t = mx > 0.3 ? 0.3 / mx : 1;
      const qn = new Float64Array(n), gnw = new Float64Array(n); let fn;
      for (let ls = 0; ls < 30; ls++) {
        for (let i = 0; i < n; i++) qn[i] = q[i] + t * d[i];
        fn = f(qn, gnw);
        if (fn <= fx + 1e-4 * t * gd) break;
        t *= 0.5;
      }
      const s = new Float64Array(n), y = new Float64Array(n); let sy = 0;
      for (let i = 0; i < n; i++) { s[i] = qn[i] - q[i]; y[i] = gnw[i] - g[i]; sy += s[i] * y[i]; }
      q.set(qn); g.set(gnw); fx = fn;
      if (sy > 1e-12) { S.push(s); Y.push(y); if (S.length > m) { S.shift(); Y.shift(); } }
    }
    return fx;
  }

  // ---------------- field function for the chosen model ----------------
  function makeB(P, r) {
    if (P.uniform) {
      const a = P.uniform.ang * Math.PI / 180, B = [P.uniform.B * Math.cos(a), P.uniform.B * Math.sin(a)];
      const f = () => B; f.varies = false; return f;
    }
    if (P.model === 'baseline') {
      const [X, Z] = nodes(r, getQ(r));
      let cx = 0, cz = 0; for (let i = 0; i <= r.N; i++) { cx += X[i]; cz += Z[i]; }
      const B = dipoleB(P, cx / (r.N + 1), cz / (r.N + 1));
      const f = () => B; f.varies = false; return f;
    }
    const f = (x, z) => dipoleB(P, x, z); f.varies = true; return f;
  }

  function setAnchors(r, q) { const [X, Z] = nodes(r, q); r.anchors = new Map(); for (let i = 0; i <= r.N; i++) r.anchors.set(i, { x: X[i], z: Z[i] }); }
  // one quasi-static step: minimise, update friction anchors, repeat
  function relax(P, r, extra, iters) {
    const Bf = makeB(P, r);
    const q = getQ(r);
    const f = (qq, g) => energyGrad(P, r, qq, Bf, g, extra);
    if (!r.anchors.size) setAnchors(r, q);              // every node starts with an anchor where it is
    for (let pass = 0; pass < (iters || 3); pass++) {
      lbfgs(f, q, 400, 1e-3);
      // Coulomb friction: an anchor follows a node that slips (force capped at mu*N) or is off the surface
      const [X, Z] = nodes(r, q);
      for (let i = 0; i <= r.N; i++) {
        const an = r.anchors.get(i), cs = contacts(P, X[i], Z[i]);
        if (!cs.length) { an.x = X[i]; an.z = Z[i]; continue; }
        const c = cs[0], N = P.Kc * c.pen;
        const ds = (X[i] - an.x) * c.t[0] + (Z[i] - an.z) * c.t[1], lim = P.mu * N / P.Kc;
        if (Math.abs(ds) > lim) { const mv = ds - Math.sign(ds) * lim; an.x += mv * c.t[0]; an.z += mv * c.t[1]; }
      }
    }
    setQ(r, q);
    return r;
  }

  // ---------------- outputs ----------------
  function shape(r) { const [X, Z] = nodes(r, getQ(r)); return { X: Array.from(X), Z: Array.from(Z) }; }
  function netMoment(P, r) {                       // µA·m²
    let mx = 0, mz = 0; const mu = P.M * P.w * P.h * r.l * 1e-9 * 1e6;
    for (let j = 0; j < r.N; j++) { const a = r.th[j] + r.phi[j]; mx += mu * Math.cos(a); mz += mu * Math.sin(a); }
    return { mx, mz, mag: Math.hypot(mx, mz) };
  }
  function centroid(r) { const s = shape(r); let x = 0, z = 0; for (let i = 0; i < s.X.length; i++) { x += s.X[i]; z += s.Z[i]; } return [x / s.X.length, z / s.Z.length]; }

  const api = { setAnchors, defaults, dipoleB, makeRobot, relax, shape, netMoment, centroid, profileAngle, nodes, getQ };
  if (typeof module !== 'undefined') module.exports = api; else root.SimCore = api;
})(this);
