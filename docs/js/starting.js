// Motor starting: locked-rotor impedance of an induction motor seen as a constant impedance at its bus, the network
// solved again with that impedance in place. The starting current, the terminal voltage and the voltage dip of every
// bus come from that load flow, so they are consistent with the rest of the tool.
//   Z_LR = (1 / (I_LR/I_r)) * Un^2 / S_r, with S_r = P / (efficiency * cos phi)
// The starting torque ratio at standstill is T_start/T_rated = (I_LR/I_r)^2 * s_r (single-cage model), where s_r is
// the rated slip; it is only given when the slip is known.
import { cloneModel, solve, flatten } from './loadflow.js';
import { motorRating } from './shortcircuit.js';

export function motorStart(m0, { gen = 0 } = {}) {
  const m = flatten(cloneModel(m0));
  const g = m.gens[gen];
  if (!g || !g.im) throw new Error('not_a_motor');
  const kv = m.buses[g.bus].kv || m.baseKV, zb = kv * kv / m.baseMVA;
  const { S } = motorRating(g, kv);
  if (!(S > 0) || !(g.lrc > 0)) throw new Error('motor_data');
  const zmag = (1 / g.lrc) * (kv * kv) / S;                 // ohm
  const xr = g.xr === undefined ? 10 : g.xr;
  const x = zmag / Math.sqrt(1 + 1 / (xr * xr)), rr = x / xr;
  const base = solve(cloneModel(m0));                       // before the start
  // the locked-rotor impedance as a shunt on the motor bus, in pu
  const zpu = [rr / zb, x / zb], d = zpu[0] * zpu[0] + zpu[1] * zpu[1];
  const y = [zpu[0] / d, -zpu[1] / d];                      // 1/z, complex
  const m2 = cloneModel(m0);
  m2.shunts = (m2.shunts || []).concat([{ bus: g.bus, name: 'Démarrage ' + g.name, g: y[0] * m2.baseMVA, b: y[1] * m2.baseMVA, on: true }]);
  const during = solve(m2);
  const v = during.vm[g.bus];
  const istart = Math.hypot(y[0], y[1]) * v * m.baseMVA / (Math.sqrt(3) * kv) * 1000; // A
  const dips = during.vm.map((x2, i) => ({ bus: m.buses[i].name, kv: m.buses[i].kv || m.baseKV, v: x2, dip: 1 - x2 }));
  const worst = dips.reduce((a, b) => (b.dip > a.dip ? b : a), dips[0]);
  const slip = g.slip > 0 ? g.slip / 100 : null;
  return {
    motor: g.name, bus: m.buses[g.bus].name, kv, S, irated: S / (Math.sqrt(3) * kv) * 1000,
    zlr: zmag, lrc: g.lrc, istart, ratio: istart / (S / (Math.sqrt(3) * kv) * 1000),
    v, dip: 1 - v, vBefore: base.vm[g.bus], dips, worst,
    torque: slip ? g.lrc * g.lrc * slip : null, slip: slip ? slip * 100 : null,
  };
}
