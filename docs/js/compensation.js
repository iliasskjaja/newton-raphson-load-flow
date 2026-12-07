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
