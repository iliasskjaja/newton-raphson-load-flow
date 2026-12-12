// Transient stability: classical model (constant EMF behind the transient reactance, constant mechanical power),
// swing equation integrated with RK4. The network is reduced to the internal machine buses by Kron elimination,
// the loads are taken as constant impedances at the pre-fault voltage, and the fault is a short circuit at the
// chosen bus that is cleared at tclear (the network then returns to its pre-fault state).
import { flatten, buildYbus, solve } from './loadflow.js';
import { cInverse } from './shortcircuit.js';

const cadd = (a, b) => [a[0] + b[0], a[1] + b[1]];
const csub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const cmul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const cdiv = (a, b) => { const d = b[0] * b[0] + b[1] * b[1]; return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]; };
const cabs = a => Math.hypot(a[0], a[1]);
const cconj = a => [a[0], -a[1]];

export const WS = 2 * Math.PI * 50;

// complex bus admittance matrix of the model, loads as constant impedances at the given voltages
function ybusComplex(m, vm) {
  const n = m.buses.length, { G, B } = buildYbus(m);
  const Y = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => [G[i][j], B[i][j]]));
  m.buses.forEach((b, i) => {
    if (b.pd || b.qd) Y[i][i] = cadd(Y[i][i], cdiv([b.pd / m.baseMVA, -b.qd / m.baseMVA], [vm[i] * vm[i], 0]));
  });
  return Y;
}

// add the machine reactances: one internal bus per machine, coupled to its terminal bus through j x
function withMachines(Y, gens) {
  const n = Y.length, N = n + gens.length;
  const A = Array.from({ length: N }, () => Array.from({ length: N }, () => [0, 0]));
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) A[i][j] = Y[i][j];
  gens.forEach((g, k) => {
    const b = n + k, y = cdiv([1, 0], [0, g.x]);
    A[g.bus][g.bus] = cadd(A[g.bus][g.bus], y);
    A[b][b] = cadd(A[b][b], y);
    A[g.bus][b] = csub(A[g.bus][b], y);
    A[b][g.bus] = csub(A[b][g.bus], y);
  });
  return A;
}

// Kron reduction on the internal buses (the last gens.length buses)
function reduce(A, keep) {
  const N = A.length, el = [];
  for (let i = 0; i < N; i++) if (!keep.includes(i)) el.push(i);
  const Yll = el.map(i => el.map(j => A[i][j]));
  const inv = el.length ? cInverse(Yll) : [];
  const Ygg = keep.map(i => keep.map(j => A[i][j]));
  return keep.map((i, a) => keep.map((j, b) => {
    let s = Ygg[a][b];
    for (let p = 0; p < el.length; p++) for (let q = 0; q < el.length; q++) s = csub(s, cmul(A[i][el[p]], cmul(inv[p][q], A[el[q]][j])));
    return s;
  }));
}

// electrical power of every machine from the reduced admittance matrix and the rotor angles
function powers(Yred, E, d) {
  return E.map((ei, i) => {
    let p = ei * ei * Yred[i][i][0];
    for (let j = 0; j < E.length; j++) if (j !== i) p += ei * E[j] * (Yred[i][j][0] * Math.cos(d[i] - d[j]) + Yred[i][j][1] * Math.sin(d[i] - d[j]));
    return p;
  });
}

// one simulation: returns {t, delta[], stable, maxSlip}
export function swing(m0, { bus = 0, tclear = 0.15, tmax = 5, dt = 0.01 } = {}) {
  const m = flatten(m0);
  const r = solve(m);
  const gens = m.gens.filter(g => g.on).map(g => ({
    bus: g.bus, h: g.h > 0 ? g.h : 5, x: g.xdp > 0 ? g.xdp : (g.xdpp > 0 ? g.xdpp : 0.2), d: g.damp || 0,
  }));
  if (gens.length < 2) throw new Error('need_two_machines');
  const Y0 = ybusComplex(m, r.vm);
  // internal EMF of every machine from the solved load flow
  const E = gens.map(g => {
    const v = [r.vm[g.bus] * Math.cos(r.va[g.bus] * Math.PI / 180), r.vm[g.bus] * Math.sin(r.va[g.bus] * Math.PI / 180)];
    const s = [r.pGen[g.bus] / m.baseMVA, -r.qGen[g.bus] / m.baseMVA]; // P - jQ of the whole bus
    const i = cdiv(s, cconj(v));
    const e = cadd(v, cmul([0, g.x], i));
    return { mag: cabs(e), ang: Math.atan2(e[1], e[0]) };
  });
  const A0 = withMachines(Y0, gens), keep = gens.map((g, k) => Y0.length + k);
  const Ypre = reduce(A0, keep);
  const d0 = E.map(e => e.ang), Em = E.map(e => e.mag);
  const Pm = powers(Ypre, Em, d0);
  // fault: the faulted bus held near zero through a small impedance
  const Yf = Y0.map(row => row.map(x => x.slice()));
  Yf[bus][bus] = cadd(Yf[bus][bus], [1e6, 0]);
  const Yfault = reduce(withMachines(Yf, gens), keep);
  const step = (d, w, Yred) => {
    const Pe = powers(Yred, Em, d);
    return gens.map((g, i) => (Pm[i] - Pe[i] - g.d * w[i]) * WS / (2 * g.h));
  };
  const rk4 = (d, w, Yred, h) => {
    const k1d = w.slice(), k1w = step(d, w, Yred);
    const d2 = d.map((x, i) => x + 0.5 * h * k1d[i]), w2 = w.map((x, i) => x + 0.5 * h * k1w[i]);
    const k2d = w2, k2w = step(d2, w2, Yred);
    const d3 = d.map((x, i) => x + 0.5 * h * k2d[i]), w3 = w.map((x, i) => x + 0.5 * h * k2w[i]);
    const k3d = w3, k3w = step(d3, w3, Yred);
    const d4 = d.map((x, i) => x + h * k3d[i]), w4 = w.map((x, i) => x + h * k3w[i]);
    const k4d = w4, k4w = step(d4, w4, Yred);
    return {
      d: d.map((x, i) => x + h / 6 * (k1d[i] + 2 * k2d[i] + 2 * k3d[i] + k4d[i])),
      w: w.map((x, i) => x + h / 6 * (k1w[i] + 2 * k2w[i] + 2 * k3w[i] + k4w[i])),
    };
  };
  let d = d0.slice(), w = gens.map(() => 0);
  const rel0 = d0.map(x => (x - d0[0]) * 180 / Math.PI);
  const slipOf = dd => dd.map((x, i) => (x - dd[0]) * 180 / Math.PI - rel0[i]);
  const trace = [{ t: 0, d: slipOf(d) }];
  let stable = true, maxSlip = 0;
  for (let t = dt; t <= tmax + 1e-9; t += dt) {
    const Yred = t <= tclear + 1e-9 ? Yfault : Ypre;
    const s = rk4(d, w, Yred, dt);
    d = s.d; w = s.w;
    const rel = slipOf(d);
    maxSlip = Math.max(maxSlip, ...rel.map(Math.abs));
    trace.push({ t: +t.toFixed(4), d: rel });
    if (maxSlip > 360) { stable = false; break; }
  }
  return { trace, stable, maxSlip, Pm, Em: Em.slice(), gens, d0, rel0, tclear, bus };
}

// critical clearing time by bisection on the clearing time
export function criticalTime(m0, { bus = 0, tmax = 5, dt = 0.01, lo = 0.01, hi = 1 } = {}) {
  const ok = tc => { try { return swing(m0, { bus, tclear: tc, tmax, dt }).stable; } catch (e) { return false; } };
  if (!ok(lo)) return 0;
  if (ok(hi)) return hi;
  for (let k = 0; k < 12; k++) { const mid = (lo + hi) / 2; if (ok(mid)) lo = mid; else hi = mid; }
  return lo;
}
