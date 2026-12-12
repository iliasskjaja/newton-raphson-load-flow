// Protection: inverse-time overcurrent devices on branches, IEC 60255 curves, and a coordination check
// against the short-circuit currents of the network.
//   branch.prot = {in: rated current (A), curve: 'SI' | 'VI' | 'EI' | 'LTI', tms: time multiplier, inst: instantaneous setting (x In)}
// The curves are the standard IEC 60255-151 formulas t = TMS * K / ((I/In)^a - 1); the instantaneous element is taken
// at 20 ms. A fuse is not offered: its melting curve is a manufacturer table, and inventing one would be wrong.
import { shortCircuit, kvOf } from './shortcircuit.js';

export const CURVES = { SI: { k: 0.14, a: 0.02 }, VI: { k: 13.5, a: 1 }, EI: { k: 80, a: 2 }, LTI: { k: 120, a: 1 } };
export const T_INST = 0.02; // s, instantaneous element

// trip time in seconds at a current iA (A); null when the current is below the pick-up
export function tripTime(dev, iA) {
  const In = dev && dev.in;
  if (!(In > 0) || !(iA > 0)) return null;
  if (dev.inst > 0 && iA >= dev.inst * In) return T_INST;
  const c = CURVES[dev.curve || 'SI'] || CURVES.SI, M = iA / In;
  if (M <= 1.05) return null;
  const t = (dev.tms === undefined ? 0.1 : dev.tms) * c.k / (Math.pow(M, c.a) - 1);
  return Math.min(t, 1e5);
}

// parent branch of every bus, walking the network from the swing bus
function tree(m) {
  const sw = m.buses.findIndex(b => b.type === 'swing');
  const depth = new Array(m.buses.length).fill(-1), parent = new Array(m.buses.length).fill(null);
  if (sw < 0) return { depth, parent };
  depth[sw] = 0;
  const q = [sw];
  while (q.length) {
    const b = q.shift();
    m.branches.forEach((br, k) => {
      if (!br.on) return;
      const o = br.from === b ? br.to : br.to === b ? br.from : -1;
      if (o >= 0 && depth[o] < 0) { depth[o] = depth[b] + 1; parent[o] = k; q.push(o); }
    });
  }
  return { depth, parent };
}

// Coordination of every branch that carries a device. flows: branch loading in MVA from the load flow (optional).
export function coordination(m, { c = 1.1, std = 'iec', flows = null } = {}) {
  const sc = shortCircuit(m, { c, std });
  const { depth, parent } = tree(m);
  const devs = [];
  m.branches.forEach((br, k) => {
    if (!br.on || !br.prot || !(br.prot.in > 0)) return;
    // downstream end = the end farther from the source
    const down = depth[br.from] >= depth[br.to] ? br.from : br.to;
    const up = down === br.from ? br.to : br.from;
    const kv = kvOf(m, down);
    const ifault = sc[down].ik3 * 1000; // A
    const iload = flows && flows[k] !== undefined ? flows[k] * 1000 / (Math.sqrt(3) * kv) : null;
    devs.push({ k, br, down, up, kv, ifault, iload, t: tripTime(br.prot, ifault), name: br.prot.name || (m.buses[br.from].name + '-' + m.buses[br.to].name) });
  });
  // upstream device of each device: the first branch with a device met going back to the source
  devs.forEach(d => {
    let b = d.up, hops = 0;
    while (b !== undefined && b !== null && hops < 200) {
      const pb = parent[b];
      if (pb === null || pb === undefined) break;
      const cand = devs.find(x => x.k === pb);
      if (cand) { d.upDev = cand; break; }
      b = m.branches[pb].from === b ? m.branches[pb].to : m.branches[pb].from;
      hops++;
    }
  });
  devs.forEach(d => {
    d.upT = d.upDev ? tripTime(d.upDev.br.prot, d.ifault) : null;
    d.margin = d.upT !== null && d.t !== null ? d.upT - d.t : null;
    d.status = d.t === null ? 'no_trip' : (d.iload !== null && d.iload > d.br.prot.in ? 'overload' : (d.upT !== null && d.upT < d.t + 0.2 ? 'not_selective' : 'ok'));
  });
  return { rows: devs.sort((a, b) => depth[b.down] - depth[a.down]), sc };
}

// points of a device curve for a log-log plot, from the pick-up to imax (A)
export function curvePoints(dev, imax) {
  const pts = [], In = dev.in;
  if (!(In > 0)) return pts;
  for (let e = Math.log10(In * 1.1); e <= Math.log10(Math.max(imax, In * 1.2)); e += 0.02) {
    const i = Math.pow(10, e), t = tripTime(dev, i);
    if (t !== null) pts.push([i, t]);
  }
  return pts;
}
