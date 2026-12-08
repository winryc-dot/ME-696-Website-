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
 * Quasi-static (Deform, Roll, Tumble): inertia neglected (mm-scale, field rotation ≤ a few Hz); each actuation
 * step is an energy minimisation (L-BFGS) followed by a Coulomb friction-anchor update.
 * Steering: the magnet's spin plane yaws about the vertical axis; the robot keeps its 2D shape model in its own
 * plane and turns about the vertical axis (heading) to lower its magnetic energy, if that torque beats friction.
 * Dynamic (Jump): BDF2 time stepping written as an incremental potential (inertia + the same energy), solved by
 * damped Newton, with a contact dashpot (ζ = 0.5 of critical) so impacts lose energy like a soft body.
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
      magAngle: 90,        // deg, direction of the magnet moment in its spin plane (CCW from +x)
      magY: 0, yawRel: 0,  // mm, deg: magnet offset from the robot plane and spin-plane angle relative to it (steering)
      model: 'refined',    // 'baseline' | 'refined'
      gravity: true, ground: true,
      uniform: null,       // {B: T, ang: deg} → override with a uniform field (validation)
      obstacles: [],       // [{x0, x1, hgt}]  rectangles standing on the ground (mm)
      Kc: 4000,            // contact stiffness µN/mm
    };
  }

  // ---------------- magnetic field of the point dipole (in the plane y = 0) ----------------
  // Point dipole in the robot's own frame (x along the robot, y sideways, z up; robot plane y = 0).
  // magX: magnet x, magY: sideways offset of the magnet from the robot plane, d: depth below the surface,
  // yawRel: steering angle of the magnet's spin plane relative to the robot plane (deg). Full 3D formula;
  // the robot only feels the in-plane components (Bx, Bz). With magY = yawRel = 0 this is the planar case.
  function dipoleB(P, x, z) {
    const a = P.magAngle * Math.PI / 180, dl = (P.yawRel || 0) * Math.PI / 180;
    const mx = P.mMag * Math.cos(a) * Math.cos(dl), my = -P.mMag * Math.cos(a) * Math.sin(dl), mz = P.mMag * Math.sin(a);
    const rx = (x - P.magX) * 1e-3, ry = -(P.magY || 0) * 1e-3, rz = (z + P.d) * 1e-3;        // m
    const r2 = rx * rx + ry * ry + rz * rz, r = Math.sqrt(r2), r5 = r2 * r2 * r;
    const mr = mx * rx + my * ry + mz * rz;
    let k = 1;
    if (P.calib) {                                    // V2: dipole shape, strength scaled to the sensor measurements
      const hz = Math.min(70, Math.max(35, z + P.d)); k = P.calib.k50 * Math.pow(hz / 50, P.calib.n);
    }
    return [k * MU0_4PI * (3 * mr * rx / r5 - mx / (r2 * r)), k * MU0_4PI * (3 * mr * rz / r5 - mz / (r2 * r))];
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
    // inertia (dynamic mode): backward-Euler incremental potential  ½ c_i |x_i − x̃_i|²,  c_i = m_i/Δt²
    if (extra && extra.inertia) {
      const I = extra.inertia;
      for (let i = 0; i <= N; i++) {
        const dx = X[i] - I.tx[i], dz = Z[i] - I.tz[i];
        U += 0.5 * I.c[i] * (dx * dx + dz * dz); FX[i] -= I.c[i] * dx; FZ[i] -= I.c[i] * dz;
        if (I.dk[i]) {                                  // contact damping along the normal (implicit dashpot)
          const dn = (X[i] - I.X0[i]) * I.nx[i] + (Z[i] - I.Z0[i]) * I.nz[i];
          U += 0.5 * I.dk[i] * dn * dn; FX[i] -= I.dk[i] * dn * I.nx[i]; FZ[i] -= I.dk[i] * dn * I.nz[i];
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

  // magnetic energy of the current shape (for the robot's heading about the vertical axis)
  function magEnergy(P, r) {
    const q = getQ(r), [X, Z] = nodes(r, q), muSeg = P.M * P.w * P.h * r.l; let U = 0;
    for (let j = 0; j < r.N; j++) { const a = q[2 + j] + r.phi[j], B = dipoleB(P, 0.5 * (X[j] + X[j + 1]), 0.5 * (Z[j] + Z[j + 1]));
      U -= muSeg * (Math.cos(a) * B[0] + Math.sin(a) * B[1]); }
    return U;                                         // µN·mm
  }
  // V2: vertical magnetic force on the whole robot (µN, negative = pulled down toward the magnet)
  function magPull(P, r) {
    const q = getQ(r), [X, Z] = nodes(r, q), muSeg = P.M * P.w * P.h * r.l, dl = 1e-3; let F = 0;
    for (let j = 0; j < r.N; j++) { const a = q[2 + j] + r.phi[j], mx = Math.cos(a), mz = Math.sin(a), cx = 0.5 * (X[j] + X[j + 1]), cz = 0.5 * (Z[j] + Z[j + 1]);
      const bp = dipoleB(P, cx, cz + dl), bm = dipoleB(P, cx, cz - dl); F += muSeg * (mx * (bp[0] - bm[0]) + mz * (bp[1] - bm[1])) / (2 * dl); }
    return F;
  }
  function shiftRobot(r, dx) { r.x0 += dx; for (const an of r.anchors.values()) an.x += dx; }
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

  // ---------------- dynamic step (for jumping) ----------------
  // BDF2 time step written as an energy minimisation (incremental potential, as in Li et al. 2020, IPC):
  //   x(n+1) = argmin  U(x) + Σ m_i / (2 h'²) |x_i − x̃_i|²,   h' = 2Δt/3,
  //   x̃ = (4 x(n) − x(n−1))/3 + (2Δt/9)(4 v(n) − v(n−1)),   v(n+1) = (3 x(n+1) − 4 x(n) + x(n−1)) / (2Δt)
  // (first step: backward Euler). Lumped node masses; same bending, magnetic, gravity, contact and friction terms.
  function stepDyn(P, r, dt) {
    const N = r.N, q = getQ(r), [X, Z] = nodes(r, q);
    if (!r.vx) { r.vx = new Float64Array(N + 1); r.vz = new Float64Array(N + 1); r.prev = null; r.qPrev = null; }
    const mSeg = P.rho * P.w * P.h * r.l * 1e-9;                 // kg
    const c = new Float64Array(N + 1), tx = new Float64Array(N + 1), tz = new Float64Array(N + 1);
    const bdf = !!r.prev, hh = bdf ? 2 * dt / 3 : dt;
    for (let i = 0; i <= N; i++) {
      const m = mSeg * ((i === 0 || i === N) ? 0.5 : 1);
      c[i] = m / (hh * hh) * 1e3;                                  // kg/s² → µN/mm
      if (bdf) {
        const p = r.prev;
        tx[i] = (4 * X[i] - p.X[i]) / 3 + (2 * dt / 9) * (4 * r.vx[i] - p.vx[i]);
        tz[i] = (4 * Z[i] - p.Z[i]) / 3 + (2 * dt / 9) * (4 * r.vz[i] - p.vz[i]);
      } else { tx[i] = X[i] + dt * r.vx[i]; tz[i] = Z[i] + dt * r.vz[i]; }
    }
    // contact damping: dashpot  ζ · 2√(K m)  on nodes touching a surface at the start of the step
    const dk = new Float64Array(N + 1), nx = new Float64Array(N + 1), nz = new Float64Array(N + 1);
    const zeta = P.contactDamping === undefined ? 0.5 : P.contactDamping;
    for (let i = 0; i <= N; i++) {
      const cs = contacts(P, X[i], Z[i] - 0.02);       // small look-ahead band so impacts are caught
      if (!cs.length) continue;
      const m = mSeg * ((i === 0 || i === N) ? 0.5 : 1);
      const Dc = zeta * 2 * Math.sqrt(P.Kc * 1e-3 * m) * 1e3;   // N·s/m → µN·s/mm
      dk[i] = Dc / (bdf ? hh : dt); nx[i] = cs[0].n[0]; nz[i] = cs[0].n[1];
    }
    const Bf = makeB(P, r), extra = { inertia: { c, tx, tz, dk, nx, nz, X0: X, Z0: Z } };
    if (!r.anchors.size) setAnchors(r, q);
    const f = (qq, g) => energyGrad(P, r, qq, Bf, g, extra);
    const q0 = Float64Array.from(q);
    if (r.qPrev) for (let k = 0; k < q.length; k++) q[k] = 2 * q0[k] - r.qPrev[k];   // extrapolated first guess
    newtonDyn(P, r, f, q, c, P.dynTol || 0.3, dk);
    const [X1, Z1] = nodes(r, q);
    const vxN = new Float64Array(N + 1), vzN = new Float64Array(N + 1);
    for (let i = 0; i <= N; i++) {
      if (bdf) { vxN[i] = (3 * X1[i] - 4 * X[i] + r.prev.X[i]) / (2 * dt); vzN[i] = (3 * Z1[i] - 4 * Z[i] + r.prev.Z[i]) / (2 * dt); }
      else { vxN[i] = (X1[i] - X[i]) / dt; vzN[i] = (Z1[i] - Z[i]) / dt; }
      const an = r.anchors.get(i), cs = contacts(P, X1[i], Z1[i]);
      if (!cs.length) { an.x = X1[i]; an.z = Z1[i]; continue; }
      const cc = cs[0], Nn = P.Kc * cc.pen;
      const ds = (X1[i] - an.x) * cc.t[0] + (Z1[i] - an.z) * cc.t[1], lim = P.mu * Nn / P.Kc;
      if (Math.abs(ds) > lim) { const mv = ds - Math.sign(ds) * lim; an.x += mv * cc.t[0]; an.z += mv * cc.t[1]; }
    }
    r.prev = { X, Z, vx: r.vx, vz: r.vz }; r.vx = vxN; r.vz = vzN; r.qPrev = q0;
    setQ(r, q);
    return r;
  }

  // Damped Newton for the dynamic step. Hessian approximated by Jᵀ C J (inertia) + bending + Jᵀ K J (contacts),
  // which dominates at small Δt, so it converges in a few iterations; line search uses the true energy.
  function newtonDyn(P, r, f, q, c, tol, dk) {
    const n = q.length, N = r.N, l = r.l, kb = P.E * P.w * P.h ** 3 / (12 * l);
    const g = new Float64Array(n), gN = new Float64Array(n), qN = new Float64Array(n), H = new Float64Array(n * n), d = new Float64Array(n);
    let fx = f(q, g);
    for (let it = 0; it < 30; it++) {
      let gm = 0; for (let i = 0; i < n; i++) gm = Math.max(gm, Math.abs(g[i]));
      if (gm < tol) break;
      const [X, Z] = nodes(r, q), sn = new Float64Array(N), cs = new Float64Array(N);
      for (let j = 0; j < N; j++) { sn[j] = Math.sin(q[2 + j]); cs[j] = Math.cos(q[2 + j]); }
      H.fill(0);
      for (let i = 0; i <= N; i++) {
        let w = c[i] + (dk ? dk[i] : 0); const kc = contacts(P, X[i], Z[i]).length ? P.Kc : 0;
        const wx = w + kc, wz = w + kc;
        // node i depends on q0 (x), q1 (z), θ_j for j < i
        const jx = new Float64Array(n), jz = new Float64Array(n);
        jx[0] = 1; jz[1] = 1;
        for (let j = 0; j < i; j++) { jx[2 + j] = -l * sn[j]; jz[2 + j] = l * cs[j]; }
        const m = 2 + i;
        for (let a = 0; a < m; a++) { const ax = jx[a] * wx, az = jz[a] * wz; if (!ax && !az) continue;
          for (let b = 0; b < m; b++) H[a * n + b] += ax * jx[b] + az * jz[b]; }
      }
      for (let j = 1; j < N; j++) { const A = 2 + j, B = 1 + j; H[A * n + A] += kb; H[B * n + B] += kb; H[A * n + B] -= kb; H[B * n + A] -= kb; }
      for (let i = 0; i < n; i++) { H[i * n + i] += 1e-9 + 1e-6 * H[i * n + i]; d[i] = -g[i]; }
      // Cholesky solve H d = -g
      for (let k = 0; k < n; k++) {
        let s = H[k * n + k]; for (let p = 0; p < k; p++) s -= H[k * n + p] * H[k * n + p];
        const dk = Math.sqrt(Math.max(s, 1e-12)); H[k * n + k] = dk;
        for (let i = k + 1; i < n; i++) { let t = H[i * n + k]; for (let p = 0; p < k; p++) t -= H[i * n + p] * H[k * n + p]; H[i * n + k] = t / dk; }
      }
      for (let i = 0; i < n; i++) { let t = d[i]; for (let p = 0; p < i; p++) t -= H[i * n + p] * d[p]; d[i] = t / H[i * n + i]; }
      for (let i = n - 1; i >= 0; i--) { let t = d[i]; for (let p = i + 1; p < n; p++) t -= H[p * n + i] * d[p]; d[i] = t / H[i * n + i]; }
      let gd = 0; for (let i = 0; i < n; i++) gd += g[i] * d[i];
      let t = 1, fn = 0;
      for (let ls = 0; ls < 20; ls++) {
        for (let i = 0; i < n; i++) qN[i] = q[i] + t * d[i];
        fn = f(qN, gN);
        if (fn <= fx + 1e-4 * t * gd) break;
        t *= 0.5;
      }
      q.set(qN); g.set(gN); fx = fn;
    }
    return fx;
  }
  function resetDyn(r) { r.vx = null; r.vz = null; r.prev = null; r.qPrev = null; }

  // ---------------- outputs ----------------
  function shape(r) { const [X, Z] = nodes(r, getQ(r)); return { X: Array.from(X), Z: Array.from(Z) }; }
  function netMoment(P, r) {                       // µA·m²
    let mx = 0, mz = 0; const mu = P.M * P.w * P.h * r.l * 1e-9 * 1e6;
    for (let j = 0; j < r.N; j++) { const a = r.th[j] + r.phi[j]; mx += mu * Math.cos(a); mz += mu * Math.sin(a); }
    return { mx, mz, mag: Math.hypot(mx, mz) };
  }
  function centroid(r) { const s = shape(r); let x = 0, z = 0; for (let i = 0; i < s.X.length; i++) { x += s.X[i]; z += s.Z[i]; } return [x / s.X.length, z / s.Z.length]; }

  const api = { setAnchors, defaults, dipoleB, makeRobot, relax, stepDyn, resetDyn, magEnergy, magPull, shiftRobot, shape, netMoment, centroid, profileAngle, nodes, getQ };
  if (typeof module !== 'undefined') module.exports = api; else root.SimCore = api;
})(this);
