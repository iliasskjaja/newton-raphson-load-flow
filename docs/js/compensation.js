// Power factor correction. The bank is a shunt named "PFC <bus>" on the chosen bus.
// Sized so that the net reactive power at the bus (loads minus all shunts, at the solved voltage)
// gives the target power factor. The voltage rises when the bank is added, so the size is iterated.
import { solve, cloneModel } from './loadflow.js';

export const PFC_NAME = bus => 'PFC ' + bus;

export function busPF(m, bus) {
  const r = solve(m);
  const v = r.vm[bus];
  const p = r.loadP[bus];
  const q = r.loadQ[bus] - (m.shunts || []).reduce((a, h) => (h.on && h.bus === bus ? a + h.b * v * v : a), 0);
  const s = Math.hypot(p, q);
  return { p, q, s, pf: s > 0 ? p / s : 1, v };
}

// Returns { b, before, after } where b is the bank size in Mvar at 1 pu (the shunt value to store).
export function sizeCapacitor(m0, bus, targetPF, name = PFC_NAME(m0.buses[bus].name)) {
  if (!(targetPF > 0 && targetPF <= 1)) throw new Error('target PF must be in (0, 1]');
  const m = cloneModel(m0);
  let sh = m.shunts.find(h => h.name === name);
  if (!sh) { sh = { bus, name, g: 0, b: 0, on: true }; m.shunts.push(sh); }
  sh.on = true; sh.b = 0;
  const before = busPF(m, bus);
  if (!before) return null;
  const tq = Math.tan(Math.acos(targetPF));
  for (let k = 0; k < 30; k++) {
    const st = busPF(m, bus);
    if (!st) return null;
    const dq = st.q - st.p * tq;
    if (Math.abs(dq) < 1e-9) break;
    sh.b += dq / (st.v * st.v);
  }
  return { b: sh.b, name, before, after: busPF(m, bus) };
}

// Voltage regulation by transformer tap. Tries every tap position of the transformer and keeps the one
// that brings the controlled bus closest to the target voltage (no assumption that voltage is monotonic in the tap).
// The tap is the off-nominal ratio on the from side, like the model's own tap field.
export function regulateTap(m0, branch, bus, targetV, { step = 0.0125, range = 0.10, qLimits = false } = {}) {
  const m = cloneModel(m0), br = m.branches[branch];
  if (!br) throw new Error('no such branch');
  const n = Math.round(range / step), cur = br.tap && br.tap !== 0 ? br.tap : 1, out = [];
  for (let k = -n; k <= n; k++) {
    const tap = Math.round((1 + k * step) * 1e6) / 1e6;
    br.tap = tap;
    try { const r = solve(m, { qLimits }); out.push({ tap, v: r.vm[bus], err: Math.abs(r.vm[bus] - targetV) }); } catch (e) { /* tap position does not solve */ }
  }
  if (!out.length) return null;
  const best = out.reduce((a, c) => (c.err < a.err ? c : a));
  br.tap = cur; const now = solve(m, { qLimits }).vm[bus];
  return { tap: best.tap, v: best.v, before: { tap: cur, v: now }, positions: out };
}

// Generator capability checks: active power against Pmin/Pmax and apparent power against the machine
// rating (only when the bus has a single generator, since Q is solved per bus).
export function genLimitChecks(R, m) {
  const out = [];
  m.gens.forEach((g, k) => {
    if (!g.on) return;
    const sameBus = m.gens.filter(o => o.on && o.bus === g.bus), others = sameBus.filter(o => o !== g && o.mode !== 'slack').reduce((s, o) => s + o.p, 0);
    const p = g.mode === 'slack' ? R.pGen[g.bus] - others : g.p;
    if (Number.isFinite(g.pmax) && p > g.pmax + 1e-6) out.push({ gen: k, kind: 'pmax', value: p, limit: g.pmax });
    if (Number.isFinite(g.pmin) && p < g.pmin - 1e-6) out.push({ gen: k, kind: 'pmin', value: p, limit: g.pmin });
    if (g.mva > 0 && sameBus.length === 1) { const s = Math.hypot(p, R.qGen[g.bus]); if (s > g.mva + 1e-6) out.push({ gen: k, kind: 'srate', value: s, limit: g.mva }); }
  });
  return out;
}
