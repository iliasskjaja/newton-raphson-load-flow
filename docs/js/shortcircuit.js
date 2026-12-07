// Short-circuit currents by symmetrical components, IEC 60909 style (initial symmetrical current Ik'').
// Positive and negative sequence networks are the same: series impedance of lines and transformers, sources behind their
// subtransient impedance; loads, shunts and line charging are neglected as in the standard. The zero-sequence network
// uses r0/x0 of the lines and the transformer group. Voltage factor c multiplies the nominal voltage at the fault.
// Per unit on baseMVA and baseKV; a single base voltage (transformers are taken on that base).
import { flatten } from './loadflow.js';

const cadd = (a, b) => [a[0] + b[0], a[1] + b[1]];
const csub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const cmul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const cdiv = (a, b) => { const d = b[0] * b[0] + b[1] * b[1]; return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]; };
const cabs = a => Math.hypot(a[0], a[1]);
const cinv = a => cdiv([1, 0], a);

export function cInverse(Y) {
  const n = Y.length, A = Y.map((r, i) => r.map(x => x.slice()).concat(Array.from({ length: n }, (_, j) => (i === j ? [1, 0] : [0, 0]))));
  for (let i = 0; i < n; i++) {
    let p = i; for (let k = i + 1; k < n; k++) if (cabs(A[k][i]) > cabs(A[p][i])) p = k;
    if (cabs(A[p][i]) < 1e-14) throw new Error('singular');
    [A[i], A[p]] = [A[p], A[i]];
    const d = A[i][i]; A[i] = A[i].map(x => cdiv(x, d));
    for (let k = 0; k < n; k++) if (k !== i) { const f = A[k][i]; if (f[0] !== 0 || f[1] !== 0) A[k] = A[k].map((x, j) => csub(x, cmul(f, A[i][j]))); }
  }
  return A.map(r => r.slice(n));
}

// source impedance in pu of a generator / grid feeder; null when it has no short-circuit data
export function sourceZ(g, baseMVA, c = 1) {
  let z = null, rx = g.rx === undefined ? 0.1 : g.rx;
  if (g.sk > 0) z = c * baseMVA / g.sk; // feeder given by its short-circuit power: Z = c Un^2 / Sk''
  else if (g.mva > 0 && g.xdpp > 0) { z = g.xdpp * baseMVA / g.mva; rx = g.rx === undefined ? 0.05 : g.rx; }
  if (z === null) return null;
  const x = z / Math.sqrt(1 + rx * rx);
  return [x * rx, x];
}

function build(m, seq, c) {
  const n = m.buses.length, Y = Array.from({ length: n }, () => Array.from({ length: n }, () => [0, 0]));
  const add = (i, j, y) => { Y[i][i] = cadd(Y[i][i], y); if (j !== null) { Y[j][j] = cadd(Y[j][j], y); Y[i][j] = csub(Y[i][j], y); Y[j][i] = csub(Y[j][i], y); } };
  let sources = 0;
  m.branches.forEach(br => {
    if (!br.on) return;
    const trafo = br.kind === 'trafo';
    if (seq !== 0) { add(br.from, br.to, cinv([br.r, br.x])); return; }
    if (!trafo) { const r0 = br.r0 !== undefined ? br.r0 : 3 * br.r, x0 = br.x0 !== undefined ? br.x0 : 3 * br.x; add(br.from, br.to, cinv([r0, x0])); return; }
    const z = [br.r, br.x], grp = br.group || 'YNyn';
    if (grp === 'YNyn') add(br.from, br.to, cinv(z)); else if (grp === 'YNd') add(br.from, null, cinv(z)); else if (grp === 'Dyn') add(br.to, null, cinv(z));
  });
  (m.gens || []).forEach(g => {
    if (!g.on) return;
    const z = sourceZ(g, m.baseMVA, c); if (!z) return;
    if (seq === 0) {
      if (g.grounded === false) return;
      const k = g.x0x === undefined ? 1 : g.x0x; add(g.bus, null, cinv([z[0] * k, z[1] * k]));
    } else { add(g.bus, null, cinv(z)); sources++; }
  });
  return { Y, sources };
}

// Fault currents at every bus. cmax: voltage factor (1.1 maximum, 1.0 minimum).
export function shortCircuit(m0, { c = 1.1 } = {}) {
  const m = flatten(m0), n = m.buses.length, baseKV = m.baseKV || 1, ib = m.baseMVA / (Math.sqrt(3) * baseKV);
  const p = build(m, 1, c); if (!p.sources) throw new Error('no_sc_source');
  const Z1 = cInverse(p.Y);
  const y0 = build(m, 0, c).Y;
  for (let i = 0; i < n; i++) y0[i][i] = cadd(y0[i][i], [1e-9, 0]); // keeps an isolated zero-sequence network invertible (Z0 becomes very large)
  const Z0 = cInverse(y0);
  const a = [-0.5, Math.sqrt(3) / 2], a2 = [-0.5, -Math.sqrt(3) / 2];
  return m.buses.map((b, k) => {
    const z1 = Z1[k][k], z0 = Z0[k][k], z2 = z1, V = [c, 0];
    const i3 = cdiv(V, z1);
    const i1a = cdiv(V, cadd(cadd(z1, z2), z0)); // sequence current, 1ph-ground: Ia = 3 I1
    // two-phase to ground: I1 = V/(Z1 + Z2||Z0), I2 = -I1 Z0/(Z2+Z0), I0 = -I1 Z2/(Z2+Z0)
    const par = cdiv(cmul(z2, z0), cadd(z2, z0)), j1 = cdiv(V, cadd(z1, par)), j2 = cmul([-1, 0], cmul(j1, cdiv(z0, cadd(z2, z0)))), j0 = cmul([-1, 0], cmul(j1, cdiv(z2, cadd(z2, z0))));
    const phase = (s0, s1, s2) => [cadd(cadd(s0, s1), s2), cadd(cadd(s0, cmul(a2, s1)), cmul(a, s2)), cadd(cadd(s0, cmul(a, s1)), cmul(a2, s2))].map(cabs);
    const rx = z1[1] !== 0 ? z1[0] / z1[1] : 0, kappa = 1.02 + 0.98 * Math.exp(-3 * rx);
    const k3 = cabs(i3) * ib;
    return {
      bus: b.name, z1: z1, z0: z0, rx, kappa,
      ik3: k3, ip3: Math.SQRT2 * kappa * k3, sk3: Math.sqrt(3) * baseKV * k3,
      ik1: 3 * cabs(i1a) * ib, ik2: cabs(cdiv([Math.sqrt(3) * c, 0], cadd(z1, z2))) * ib,
      ik2e: Math.max(...phase(j0, j1, j2).slice(1)) * ib, ik2eEarth: 3 * cabs(j0) * ib,
    };
  });
}
