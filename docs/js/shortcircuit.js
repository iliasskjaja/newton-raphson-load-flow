// Short-circuit currents by symmetrical components, IEC 60909 (initial symmetrical current Ik'').
// Positive and negative sequence networks are the same: series impedance of lines and transformers, sources behind their
// subtransient impedance; loads, shunts and line charging are neglected as in the standard. The zero-sequence network
// uses r0/x0 of the lines, the transformer winding group and the neutral impedance of the machines. The voltage factor c
// multiplies the nominal voltage at the fault.
// Per unit on baseMVA; a bus may carry its own base voltage (bus.kv) for a network with several voltage levels.
import { flatten } from './loadflow.js';

const cadd = (a, b) => [a[0] + b[0], a[1] + b[1]];
const csub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const cmul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const cdiv = (a, b) => { const d = b[0] * b[0] + b[1] * b[1]; return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]; };
const cabs = a => Math.hypot(a[0], a[1]);
const cinv = a => cdiv([1, 0], a);

// base voltage of a bus: its own kv when the case gives one, else the network base
export const kvOf = (m, i) => (m.buses[i] && m.buses[i].kv) || m.baseKV || 1;
// base current in kA at a bus
export const baseCurrent = (m, i) => m.baseMVA / (Math.sqrt(3) * kvOf(m, i));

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

// IEC 60909 voltage factor cmax, used by the impedance correction factors below
const CMAX = 1.1;
// K_G = cmax / (1 + x''d sin phi): generator / motor impedance correction (IEC 60909 6.6.1). cos phi defaults to 0.9.
export const kgFactor = g => CMAX / (1 + (g.xdpp || 0) * Math.sqrt(Math.max(0, 1 - (g.cosphi === undefined ? 0.9 : g.cosphi) ** 2)));
// K_T = 0.95 cmax / (1 + 0.6 x_T): two-winding transformer correction, x_T on the transformer rating (IEC 60909 6.3.3)
export function ktFactor(br, baseMVA) { const xT = Math.abs(br.x) * (br.mva || 0) / baseMVA; return br.kind === 'trafo' && br.mva ? 0.95 * CMAX / (1 + 0.6 * xT) : 1; }

// rated apparent power (MVA) and rated current (kA) of an induction motor given by its nameplate
export function motorRating(g, kv) {
  const eff = g.eff === undefined ? 0.95 : g.eff, cos = g.cosphi === undefined ? 0.9 : g.cosphi;
  const S = g.kw > 0 ? g.kw / (1000 * eff * cos) : (g.mva || 0);
  return { S, irated: S / (Math.sqrt(3) * kv) };
}

// source impedance in pu of a generator / grid feeder / induction motor; null when it has no short-circuit data
export function sourceZ(g, baseMVA, c = 1, std = 'iec') {
  if (g.im) { // induction motor: Z_M = (1 / I_LR/I_r) Un^2 / S_r, IEC 60909 6.8
    const { S } = motorRating(g, 1);
    if (!(S > 0) || !(g.lrc > 0)) return null;
    const zm = baseMVA / (g.lrc * S), xr = g.xr === undefined ? 10 : g.xr;
    const x = zm / Math.sqrt(1 + 1 / (xr * xr));
    return [x / xr, x];
  }
  let z = null, rx = g.rx === undefined ? 0.1 : g.rx;
  if (g.sk > 0) z = c * baseMVA / g.sk; // feeder given by its short-circuit power: Z = c Un^2 / Sk''
  else if (g.mva > 0 && g.xdpp > 0) { z = g.xdpp * baseMVA / g.mva; rx = g.rx === undefined ? 0.05 : g.rx; }
  if (z === null) return null;
  if (g.sk > 0) { const x = z / Math.sqrt(1 + rx * rx); return [x * rx, x]; } // a feeder is already given at c
  if (std !== 'ansi') z *= kgFactor(g);
  const x = z / Math.sqrt(1 + rx * rx);
  return [x * rx, x];
}

// zero-sequence impedance of a machine: X0/X1 of its own impedance plus 3 x the neutral reactance (g.xn, in ohm)
function sourceZ0(g, z1, m) {
  const k = g.x0x === undefined ? 1 : g.x0x;
  const xn = g.xn ? 3 * g.xn / ((kvOf(m, g.bus) ** 2) / m.baseMVA) : 0;
  return [z1[0] * k, z1[1] * k + xn];
}

function build(m, seq, c, std = 'iec') {
  const n = m.buses.length, Y = Array.from({ length: n }, () => Array.from({ length: n }, () => [0, 0]));
  const sources = [];
  const add = (i, j, y) => { Y[i][i] = cadd(Y[i][i], y); if (j !== null) { Y[j][j] = cadd(Y[j][j], y); Y[i][j] = csub(Y[i][j], y); Y[j][i] = csub(Y[j][i], y); } };
  m.branches.forEach(br => {
    if (!br.on) return;
    const trafo = br.kind === 'trafo', kt = std === 'ansi' ? 1 : ktFactor(br, m.baseMVA);
    if (seq !== 0) { add(br.from, br.to, cinv([br.r * kt, br.x * kt])); return; }
    if (!trafo) { const r0 = br.r0 !== undefined ? br.r0 : 3 * br.r, x0 = br.x0 !== undefined ? br.x0 : 3 * br.x; add(br.from, br.to, cinv([r0, x0])); return; }
    const z = [kt * (br.r0 !== undefined ? br.r0 : br.r), kt * (br.x0 !== undefined ? br.x0 : br.x)], grp = br.group || 'YNyn';
    if (grp === 'YNyn') add(br.from, br.to, cinv(z)); else if (grp === 'YNd') add(br.from, null, cinv(z)); else if (grp === 'Dyn') add(br.to, null, cinv(z));
  });
  (m.gens || []).forEach((g, k) => {
    if (!g.on) return;
    const z = sourceZ(g, m.baseMVA, c, std); if (!z) return;
    if (seq === 0) {
      if (g.grounded === false || g.im) return;
      const z0 = sourceZ0(g, z, m);
      add(g.bus, null, cinv(z0));
      sources.push({ index: k, bus: g.bus, z1: z, z0, name: g.name || ('G' + (k + 1)), motor: g.motor === true });
    } else { add(g.bus, null, cinv(z)); sources.push({ index: k, bus: g.bus, z1: z, z0: null, name: g.name || ('G' + (k + 1)), motor: g.motor === true }); }
  });
  return { Y, sources };
}

const seq0 = (m, c, std = 'iec') => {
  const y0 = build(m, 0, c, std).Y;
  for (let i = 0; i < m.buses.length; i++) y0[i][i] = cadd(y0[i][i], [1e-9, 0]); // keeps an isolated zero-sequence network invertible
  return y0;
};

// Fault currents at every bus. cmax: voltage factor (1.1 maximum, 1.0 minimum).
export function shortCircuit(m0, { c = 1.1, std = 'iec' } = {}) {
  const m = flatten(m0), n = m.buses.length, cv = std === 'ansi' ? 1 : c;
  const p = build(m, 1, cv, std); if (!p.sources.length) throw new Error('no_sc_source');
  const Z1 = cInverse(p.Y);
  const Z0 = cInverse(seq0(m, cv, std));
  const a = [-0.5, Math.sqrt(3) / 2], a2 = [-0.5, -Math.sqrt(3) / 2];
  return m.buses.map((b, k) => {
    const z1 = Z1[k][k], z0 = Z0[k][k], z2 = z1, V = [cv, 0], ib = baseCurrent(m, k), kv = kvOf(m, k);
    const i3 = cdiv(V, z1);
    const i1a = cdiv(V, cadd(cadd(z1, z2), z0)); // sequence current, 1ph-ground: Ia = 3 I1
    // two-phase to ground: I1 = V/(Z1 + Z2||Z0), I2 = -I1 Z0/(Z2+Z0), I0 = -I1 Z2/(Z2+Z0)
    const par = cdiv(cmul(z2, z0), cadd(z2, z0)), j1 = cdiv(V, cadd(z1, par)), j2 = cmul([-1, 0], cmul(j1, cdiv(z0, cadd(z2, z0)))), j0 = cmul([-1, 0], cmul(j1, cdiv(z2, cadd(z2, z0))));
    const phase = (s0, s1, s2) => [cadd(cadd(s0, s1), s2), cadd(cadd(s0, cmul(a2, s1)), cmul(a, s2)), cadd(cadd(s0, cmul(a, s1)), cmul(a2, s2))].map(cabs);
    const rx = z1[1] !== 0 ? z1[0] / z1[1] : 0, kappa = 1.02 + 0.98 * Math.exp(-3 * rx);
    const k3 = cabs(i3) * ib;
    return {
      bus: b.name, kv, z1: z1, z0: z0, rx, kappa,
      ik3: k3, ip3: std === 'ansi' ? 1.6 * k3 : Math.SQRT2 * kappa * k3, sk3: Math.sqrt(3) * kv * k3,
      ik1: 3 * cabs(i1a) * ib, ik2: cabs(cdiv([Math.sqrt(3) * cv, 0], cadd(z1, z2))) * ib,
      ik2e: Math.max(...phase(j0, j1, j2).slice(1)) * ib, ik2eEarth: 3 * cabs(j0) * ib,
    };
  });
}

export const FAULT_TYPES = ['3ph', '3phg', '2ph', '2phg', '1ph'];

// One fault at one bus: sequence impedances seen from the bus, phase currents and the contribution of every source.
export function faultAt(m0, { c = 1.1, bus = 0, type = '3ph', std = 'iec', rf = 0, xf = 0 } = {}) {
  const m = flatten(m0), n = m.buses.length, k = Math.max(0, Math.min(n - 1, bus));
  const cv = std === 'ansi' ? 1 : c;
  const p = build(m, 1, cv, std); if (!p.sources.length) throw new Error('no_sc_source');
  const Z1 = cInverse(p.Y);
  const p0 = build(m, 0, cv, std);
  const Z0 = cInverse(seq0(m, cv, std));
  const z1 = Z1[k][k], z2 = z1, z0 = Z0[k][k], V = [cv, 0];
  const a = [-0.5, Math.sqrt(3) / 2], a2 = [-0.5, -Math.sqrt(3) / 2];
  // fault impedance in pu at the faulted bus (ohm given by the user)
  const zb = (kvOf(m, k) ** 2) / m.baseMVA, zf = [(rf || 0) / zb, (xf || 0) / zb];
  const z3f = [3 * zf[0], 3 * zf[1]];
  const par = cdiv(cmul(z2, z0), cadd(z2, z0));
  let I0 = [0, 0], I1 = [0, 0], I2 = [0, 0];
  if (type === '3ph' || type === '3phg') I1 = cdiv(V, cadd(z1, zf)); // balanced: no current in the ground path
  else if (type === '2ph') { I1 = cdiv(V, cadd(cadd(z1, z2), zf)); I2 = cmul([-1, 0], I1); }
  else if (type === '2phg') { const z0f = cadd(z0, z3f), pp = cdiv(cmul(z2, z0f), cadd(z2, z0f)); I1 = cdiv(V, cadd(z1, pp)); I2 = cmul([-1, 0], cmul(I1, cdiv(z0f, cadd(z2, z0f)))); I0 = cmul([-1, 0], cmul(I1, cdiv(z2, cadd(z2, z0f)))); }
  else { I1 = cdiv(V, cadd(cadd(cadd(z1, z2), z0), z3f)); I2 = I1; I0 = I1; }
  const ph = (s0, s1, s2) => [cadd(cadd(s0, s1), s2), cadd(cadd(s0, cmul(a2, s1)), cmul(a, s2)), cadd(cadd(s0, cmul(a, s1)), cmul(a2, s2))];
  const pu = ph(I0, I1, I2), ib = baseCurrent(m, k), kv = kvOf(m, k);
  const kA = pu.map(x => cabs(x) * ib);
  const rx = z1[1] !== 0 ? z1[0] / z1[1] : 0, kappa = 1.02 + 0.98 * Math.exp(-3 * rx);
  const ik = Math.max(...kA);
  // contribution of each source: superposition on the sequence networks (prefault c in the positive sequence, 0 elsewhere)
  const contributions = p.sources.map(s => {
    const j = s.bus, z0s = s.z0 || p0.sources.find(o => o.index === s.index && o.z0)?.z0;
    const S1 = cdiv(cmul(Z1[j][k], I1), s.z1);
    const S2 = cdiv(cmul(Z1[j][k], I2), s.z1);
    const S0 = z0s ? cdiv(cmul(Z0[j][k], I0), z0s) : [0, 0];
    const cph = ph(S0, S1, S2), cib = baseCurrent(m, j);
    const mag = cph.map(x => cabs(x) * cib);
    return { name: s.name, bus: m.buses[j].name, kv: kvOf(m, j), motor: s.motor, phase: mag, max: Math.max(...mag), kac: cph.map(x => [x[0] * cib, x[1] * cib]), seq: [cabs(S0) * cib, cabs(S1) * cib, cabs(S2) * cib] };
  }).sort((x, y) => y.max - x.max);
  return {
    bus: m.buses[k].name, busIndex: k, kv, type, c: cv, std, ib, rf: rf || 0, xf: xf || 0,
    z1, z2, z0, rx, kappa,
    seq: { i0: cabs(I0) * ib, i1: cabs(I1) * ib, i2: cabs(I2) * ib },
    phase: kA, pu,
    ik, ip: std === 'ansi' ? 1.6 * ik : Math.SQRT2 * kappa * ik, sk: Math.sqrt(3) * kv * ik,
    contributions,
    total: contributions.reduce((a, c) => a.map((x, i) => cadd(x, c.kac[i])), [[0, 0], [0, 0], [0, 0]]).map(cabs),
  };
}
