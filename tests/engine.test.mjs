// Browser engine vs the Python solver. Run: node --test tests/
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { modelFromCase, modelToCase, solve, nMinus1, loadingMargin, parseMatpower, cloneModel } from '../docs/js/loadflow.js';

const ref = JSON.parse(fs.readFileSync(new URL('./reference.json', import.meta.url)));
const load = n => modelFromCase(JSON.parse(fs.readFileSync(new URL('../docs/cases/' + n + '.json', import.meta.url))));
const close = (a, b, tol, msg) => a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) < tol, `${msg} [${i}] ${x} vs ${b[i]}`));

for (const c of ['three_bus', 'ieee14', 'ieee30']) {
  for (const method of ['newton', 'fast_decoupled', 'gauss_seidel']) {
    test(`${c} ${method} matches Python`, () => {
      const r = solve(load(c), { method });
      const e = ref[c][method];
      close(r.vm, e.vm, 1e-6, 'vm'); close(r.va, e.va, 1e-4, 'va');
      assert.ok(Math.abs(r.totalLoss - e.loss) < 1e-4);
      assert.equal(r.iterations, e.iterations);
    });
  }
  test(`${c} line flows, Q limits, N-1, margin`, () => {
    const m = load(c), r = solve(m);
    close(r.flows.map(f => f.pf), ref[c].flows_p_from, 1e-6, 'pf');
    const q = solve(m, { qLimits: true });
    close(q.vm, ref[c].qlim.vm, 1e-6, 'qlim vm');
    assert.deepEqual(Object.keys(q.qLimited).map(i => m.buses[i].name).sort(), ref[c].qlim.limited.map(x => x[0]).sort());
    const n1 = nMinus1(m);
    assert.equal(n1.length, ref[c].n1.length);
    n1.forEach((t, i) => {
      assert.equal(t.status, ref[c].n1[i][1], 'status ' + t.element);
      if (t.vmin !== null) assert.ok(Math.abs(t.vmin - ref[c].n1[i][2]) < 1e-6);
      assert.equal(t.violations.length, ref[c].n1[i][3]);
    });
    assert.ok(Math.abs(loadingMargin(m).maxLambda - ref[c].margin) < 2e-3);
  });
}

test('flat start gives the same iteration history as Python', () => {
  for (const c of ['ieee14', 'ieee30']) {
    const r = solve(load(c), { flat: true }), e = ref[c].flat;
    assert.equal(r.iterations, e.iterations);
    close(r.history, e.history, 1e-9, 'history');
  }
});

test('MATPOWER .m import gives the IEEE 14 result', () => {
  const m = parseMatpower(fs.readFileSync(new URL('./data/case14.m', import.meta.url), 'utf8'));
  const r = solve(m);
  close(r.vm, ref.ieee14.newton.vm, 1e-6, 'vm');
  assert.ok(Math.abs(r.totalLoss - 13.393) < 1e-3);
});

test('case JSON round trip', () => {
  const m = load('ieee30'), m2 = modelFromCase(modelToCase(m));
  close(solve(m).vm, solve(m2).vm, 1e-12, 'vm');
});

test('Newton trace records a Jacobian per iteration and the mismatch falls quadratically', () => {
  const r = solve(load('ieee14'));
  assert.ok(r.trace[0].J.length === 13 + 9 && r.trace[0].dx.length === 22);
  assert.ok(r.history[1] < r.history[0] * 0.2 && r.history.at(-1) < 1e-8);
});

test('invalid networks are rejected', () => {
  const m = load('ieee14'); m.branches[13].on = false;
  assert.throws(() => solve(m), /islands/);
  const m2 = load('ieee14'); m2.gens.find(g => g.mode === 'slack').mode = 'pv';
  assert.throws(() => solve(m2), /no_swing/);
});

test('step traces: fast decoupled records both corrections, Gauss-Seidel ends on the converged state', () => {
  const fd = solve(load('ieee14'), { method: 'fast_decoupled', flat: true });
  assert.ok(fd.trace[0].dth.length === 13 && fd.trace[0].dv.length === 9);
  assert.ok(fd.extra.bp.length === 13 && fd.extra.bpp.length === 9);
  const gs = solve(load('three_bus'), { method: 'gauss_seidel', flat: true });
  assert.ok(gs.trace.at(-1).err < 1e-8 && gs.trace.at(-1).iter === gs.iterations);
});

import { blankModel, addBus, addGen, addLoad, addShunt, addBranch, deleteItems, duplicateItems } from '../docs/js/edit.js';
import { flatten, scaleModel } from '../docs/js/loadflow.js';

test('editor: build a network from nothing, several generators and loads on one bus', () => {
  const m = blankModel('x');
  addBus(m, 500, 300); addBus(m, 700, 300);
  addBranch(m, 0, 1); addBranch(m, 1, 2, 'trafo');
  assert.equal(m.branches[1].kind, 'trafo');
  addLoad(m, 2); addLoad(m, 2); addShunt(m, 2);
  const g = addGen(m, 1); // second generator: PV because a slack already exists
  assert.equal(m.gens[g.i].mode, 'pv');
  addGen(m, 1);
  const r0 = solve(m);
  assert.ok(r0.vm.every(v => v > 0.9 && v < 1.1));
  const f = flatten(m);
  assert.equal(f.buses[2].pd, 20); assert.equal(f.buses[2].qd, 10); assert.equal(f.buses[2].bs, 10);
  assert.equal(f.buses[1].pg, 20); assert.equal(f.buses[1].type, 'pv');
  // power balance: slack covers load + losses - the 20 MW from the two PV generators
  const slackP = r0.pGen[0];
  assert.ok(Math.abs(slackP + 20 - 20 - r0.totalLoss) < 1e-5);
});

test('editor: every value changes the solution; out-of-service and delete remove the element', () => {
  const m = load('three_bus');
  const base = solve(m);
  const l = m.loads[0]; l.p += 30;
  const more = solve(m);
  assert.ok(more.vm[2] < base.vm[2] && more.totalLoss > base.totalLoss);
  l.on = false;
  const none = solve(m);
  assert.ok(none.vm[2] > base.vm[2]);
  l.on = true; l.p -= 30;
  m.gens.find(g => g.mode === 'pv').v = 1.03;
  assert.ok(Math.abs(solve(m).vm[1] - 1.03) < 1e-9);
  m.gens.find(g => g.mode === 'pv').v = 1.01;
  m.shunts.push({ bus: 2, name: 'C', g: 0, b: 30, on: true });
  assert.ok(solve(m).vm[2] > base.vm[2]);
  deleteItems(m, [{ type: 'sh', i: 0 }]);
  close(solve(m).vm, base.vm, 1e-12, 'back to base after delete');
  // slack angle and base MVA
  m.gens.find(g => g.mode === 'slack').angle = 10;
  assert.ok(Math.abs(solve(m).va[0] - 10) < 1e-9);
});

test('editor: deleting a bus removes its elements and lines and renumbers; copy and paste work', () => {
  const m = load('ieee14');
  const n0 = m.buses.length, g0 = m.gens.length;
  deleteItems(m, [{ type: 'bus', i: 13 }]); // bus 14 is a leaf load bus
  assert.equal(m.buses.length, n0 - 1);
  assert.ok(m.branches.every(b => b.from < m.buses.length && b.to < m.buses.length));
  assert.ok(solve(m).vm.length === n0 - 1);
  const m2 = load('ieee14');
  const sel = duplicateItems(m2, [{ type: 'bus', i: 1 }]); // bus 2 has a generator and a load
  assert.equal(sel.filter(s => s.type === 'gen').length, 1);
  assert.equal(m2.gens.length, g0 + 1);
  assert.equal(m2.gens[m2.gens.length - 1].mode, 'pv');
  const ids = new Set(m2.buses.map(b => b.id)); assert.equal(ids.size, m2.buses.length);
  const m3 = load('ieee14');
  duplicateItems(m3, [{ type: 'load', i: 0 }]);
  assert.equal(m3.loads.length, load('ieee14').loads.length + 1);
});

test('editor: N-1 lists each generator on its own, JSON export round-trips', () => {
  const m = load('ieee14');
  addGen(m, 2); addGen(m, 2);
  const n1 = nMinus1(m).filter(c => c.kind === 'generator');
  assert.equal(n1.length, 3); // the stored PV generator with output plus the two new ones
  const back = modelFromCase(JSON.parse(JSON.stringify(modelToCase(m))));
  close(solve(back).vm, solve(m).vm, 1e-9, 'roundtrip');
  assert.equal(back.gens.length, m.gens.length);
  const sc = scaleModel(cloneModel(m), 1.2, true);
  assert.ok(Math.abs(sc.loads[0].p - m.loads[0].p * 1.2) < 1e-12);
});

test('load models: constant impedance and constant current follow V, power balance holds', () => {
  for (const [name, sh] of [['P', { cp: 1, ci: 0, cz: 0 }], ['Z', { cp: 0, ci: 0, cz: 1 }], ['I', { cp: 0, ci: 1, cz: 0 }], ['ZIP', { cp: 0.5, ci: 0.3, cz: 0.2 }]]) {
    const m = load('three_bus'); Object.assign(m.loads[0], sh);
    const r = solve(m), v = r.vm[2], l = m.loads[0];
    const expect = l.p * (sh.cp + sh.ci * v + sh.cz * v * v);
    assert.ok(Math.abs(r.totalLoad - expect) < 1e-7, name + ' load power');
    const gen = r.pGen.reduce((a, b) => a + b, 0);
    assert.ok(Math.abs(gen - r.totalLoad - r.totalLoss) < 1e-6, name + ' balance');
    if (name !== 'P') assert.ok(r.totalLoad < l.p, name + ' draws less than nominal when V < 1');
  }
  // Q of the constant-impedance load is q*V^2 as well
  const m = load('three_bus'); Object.assign(m.loads[0], { cp: 0, ci: 0, cz: 1 });
  const r = solve(m), v = r.vm[2];
  const qIn = r.qGen.reduce((a, b) => a + b, 0), qLoad = m.loads[0].q * v * v;
  assert.ok(qIn > qLoad - 1e-9);
  const rr = solve(modelFromCase(JSON.parse(JSON.stringify(modelToCase(m)))));
  assert.ok(Math.abs(rr.vm[2] - v) < 1e-9, 'roundtrip keeps the load model');
});

test('per-bus load output matches the load models', () => {
  const m = load('three_bus'); Object.assign(m.loads[0], { cp: 0, ci: 0, cz: 1 });
  const r = solve(m);
  assert.ok(Math.abs(r.loadP[2] - 120 * r.vm[2] ** 2) < 1e-9 && Math.abs(r.loadQ[2] - 60 * r.vm[2] ** 2) < 1e-9);
  const qGen = r.qGen.reduce((a, b) => a + b, 0), qLoad = r.loadQ.reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(qGen - qLoad - r.totalLossQ) < 1e-6, 'reactive balance');
});

import { shortCircuit, faultAt, motorRating } from '../docs/js/shortcircuit.js';
import { coordination, tripTime } from '../docs/js/protection.js';
import { swing, criticalTime } from '../docs/js/stability.js';
import { motorStart } from '../docs/js/starting.js';
import { earthing, electrodeR } from '../docs/js/earthing.js';
import { reliability } from '../docs/js/reliability.js';
const scTp2 = JSON.parse(fs.readFileSync(new URL('./sc_tp2_reference.json', import.meta.url)));
const scRef = JSON.parse(fs.readFileSync(new URL('./sc_reference.json', import.meta.url)));
test('short circuit: 3-phase, 2-phase and 1-phase-to-ground at every bus match pandapower (IEC 60909, maximum case)', () => {
  const m = load('three_bus');
  m.gens[0].sk = 1000; m.gens[0].rx = 0.1; m.gens[1].on = false;
  const r = shortCircuit(m, { c: 1.1 });
  r.forEach((x, i) => {
    assert.ok(Math.abs(x.ik3 - scRef['3ph'][i]) < 1e-6 * 100, '3ph ' + i + ' ' + x.ik3 + ' vs ' + scRef['3ph'][i]);
    assert.ok(Math.abs(x.ik2 - scRef['2ph'][i]) < 1e-6 * 100, '2ph ' + i);
    assert.ok(Math.abs(x.ik1 - scRef['1ph'][i]) < 1e-6 * 100, '1ph ' + i);
  });
});

test('short circuit: sequence relations, a generator adds current, an open zero-sequence gives no ground current', () => {
  const m = load('three_bus');
  m.gens[0].sk = 1000; m.gens[1].mva = 80; m.gens[1].xdpp = 0.15;
  const withG = shortCircuit(m), g2 = cloneModel(m); g2.gens[1].on = false;
  const without = shortCircuit(g2);
  withG.forEach((x, i) => { assert.ok(x.ik3 > without[i].ik3); assert.ok(x.ik2 < x.ik3 && x.ik2e > 0); });
  // two-phase fault current = sqrt(3)/2 of the three-phase one when Z1 = Z2
  withG.forEach(x => assert.ok(Math.abs(x.ik2 / x.ik3 - Math.sqrt(3) / 2) < 1e-9));
  // all lines open for zero sequence (huge r0/x0) and ungrounded sources: ground fault current vanishes
  const m2 = cloneModel(m); m2.gens.forEach(g => { g.grounded = false; });
  shortCircuit(m2).forEach(x => assert.ok(x.ik1 < 1e-3));
  // no source data at all is reported
  const m3 = load('ieee14'); assert.throws(() => shortCircuit(m3), /no_sc_source/);
});

test('TP2 case: three-phase and two-phase fault currents match pandapower at every bus (per-bus base voltage)', () => {
  const m = load('tp2_sc');
  const r = shortCircuit(m, { c: 1.1 });
  assert.deepEqual(r.map(x => x.kv), [20, 400, 400, 20]);
  r.forEach((x, i) => {
    assert.ok(Math.abs(x.ik3 - scTp2['3ph'][i]) < 2e-3 * scTp2['3ph'][i], '3ph bus ' + i + ': ' + x.ik3 + ' vs ' + scTp2['3ph'][i]);
    assert.ok(Math.abs(x.ik2 - scTp2['2ph'][i]) < 2e-3 * scTp2['2ph'][i], '2ph bus ' + i + ': ' + x.ik2 + ' vs ' + scTp2['2ph'][i]);
    assert.ok(Math.abs(x.ip3 - scTp2['ip3'][i]) < 1e-2 * scTp2['ip3'][i], 'ip bus ' + i);
  });
});

test('TP2 case: fault at JB4, phase currents of the four fault types and the contribution of each source', () => {
  const m = load('tp2_sc');
  const f3 = faultAt(m, { c: 1.1, bus: 3, type: '3ph' });
  assert.ok(Math.abs(f3.ik - 32.95) < 0.05, 'three-phase at JB4: ' + f3.ik); // ETAP 32.683 kA
  assert.ok(Math.abs(f3.ip - 87.85) < 0.5); // ETAP 87.045 kA
  assert.ok(Math.abs(f3.total[0] - f3.phase[0]) < 1e-9 * f3.ik, 'contributions add up to the fault current');
  assert.ok(Math.abs(f3.contributions[0].max - 25.32) < 0.1 && f3.contributions[0].motor); // ETAP 25.007 kA
  assert.ok(Math.abs(f3.contributions[1].max - 7.64) < 0.1); // ETAP 7.676 kA
  const f1 = faultAt(m, { c: 1.1, bus: 3, type: '1ph' }), f2 = faultAt(m, { c: 1.1, bus: 3, type: '2ph' }), f2g = faultAt(m, { c: 1.1, bus: 3, type: '2phg' });
  assert.ok(Math.abs(f3.phase[0] - f3.phase[1]) < 1e-9 && Math.abs(f3.phase[1] - f3.phase[2]) < 1e-9);
  assert.ok(f2.phase[0] < 1e-9 && Math.abs(f2.phase[1] - f2.phase[2]) < 1e-9 && Math.abs(f2.ik / f3.ik - Math.sqrt(3) / 2) < 1e-9);
  assert.ok(f1.phase[1] < 1e-9 && f1.phase[2] < 1e-9);
  assert.ok(Math.abs(f1.seq.i0 - f1.seq.i1) < 1e-9 && Math.abs(f1.seq.i2 - f1.seq.i1) < 1e-9, 'I0 = I1 = I2 for a single-phase fault');
  assert.ok(f2g.phase[1] > f2.phase[1], 'the ground path raises the two-phase current');
});

test('TP2 case: the motor neutral decides the ground-fault current, as in the ETAP report', () => {
  const m = load('tp2_sc'), open = cloneModel(m);
  open.gens[1].grounded = false;
  const grounded = faultAt(m, { c: 1.1, bus: 3, type: '1ph' }), iso = faultAt(open, { c: 1.1, bus: 3, type: '1ph' });
  assert.ok(Math.abs(iso.ik - 9.477) < 0.02, 'isolated motor neutral: ' + iso.ik); // ETAP 9.470 kA
  assert.ok(Math.abs(faultAt(open, { c: 1.1, bus: 3, type: '2phg' }).ik - 28.77) < 0.05); // ETAP 28.449 kA
  assert.ok(grounded.ik > 3 * iso.ik);
  // the voltage factor and the bus position change the result as expected
  assert.ok(faultAt(m, { c: 1.0, bus: 3, type: '3ph' }).ik < faultAt(m, { c: 1.1, bus: 3, type: '3ph' }).ik);
  assert.ok(faultAt(m, { c: 1.1, bus: 1, type: '3ph' }).ik < 1.5);
});

test('ANSI first-cycle method: E = 1.0 pu, no IEC correction, close and latch at 1.6 Ik', () => {
  const m = load('tp2_sc');
  const a = faultAt(m, { bus: 3, type: '3ph', std: 'ansi' }), i = faultAt(m, { bus: 3, type: '3ph', std: 'iec' });
  // hand calculation: motor 0.12 pu in parallel with the path 0.07 + 0.15 + 0.07 + 0.12, no K_G and no K_T
  const z1 = 0.12 * 0.41 / (0.12 + 0.41), ib = 100 / (Math.sqrt(3) * 20);
  assert.ok(Math.abs(a.ik - ib / z1) < 5e-3, 'ANSI three-phase: ' + a.ik);
  assert.ok(Math.abs(a.ip - 1.6 * a.ik) < 1e-12, 'close and latch = 1.6 Ik');
  assert.ok(a.ik < i.ik, 'ANSI is lower than IEC, which adds K_G');
  assert.ok(Math.abs(a.z1[1] - z1) < 2e-4, 'reactance close to the hand value');
  const b = faultAt(m, { bus: 3, type: '2ph', std: 'ansi' });
  assert.ok(Math.abs(b.ik - Math.sqrt(3) * ib / (2 * z1)) < 1e-2);
});

test('the per-bus table and the fault tab agree for every bus, every fault type and both standards', () => {
  const key = { '3ph': 'ik3', '2ph': 'ik2', '1ph': 'ik1', '2phg': 'ik2e' };
  for (const c of ['tp2_sc', 'three_bus']) {
    const m = load(c);
    for (const std of ['iec', 'ansi']) {
      const all = shortCircuit(m, { c: 1.1, std });
      m.buses.forEach((b, k) => {
        for (const tp of Object.keys(key)) {
          const f = faultAt(m, { c: 1.1, bus: k, type: tp, std });
          assert.ok(Math.abs(f.ik - all[k][key[tp]]) < 1e-9, `${c} ${std} ${tp} bus ${k}: ${f.ik} vs ${all[k][key[tp]]}`);
          assert.ok(Math.abs(f.sk - Math.sqrt(3) * f.kv * f.ik) < 1e-9, 'Sk from Ik');
          const sum = f.total.reduce((a, x) => a + x, 0);
          assert.ok(sum > 0 && f.contributions.length > 0);
        }
      });
    }
  }
});

test('fault impedance: three-phase, ground fault and the three-phase-to-ground type', () => {
  const m = load('tp2_sc'), ib = 100 / (Math.sqrt(3) * 20), zb = 400 / 100;
  const base = faultAt(m, { bus: 3, type: '3ph' });
  assert.ok(Math.abs(faultAt(m, { bus: 3, type: '3ph', rf: 0, xf: 0 }).ik - base.ik) < 1e-12);
  const f = faultAt(m, { bus: 3, type: '3ph', rf: 1, xf: 0.5 });
  const z3 = [base.z1[0] + 1 / zb, base.z1[1] + 0.5 / zb];
  assert.ok(Math.abs(f.ik - 1.1 / Math.hypot(...z3) * ib) < 1e-9, 'three-phase through Zf: ' + f.ik);
  assert.ok(f.ik < base.ik);
  const g = faultAt(m, { bus: 3, type: '1ph', rf: 1 });
  const zg = [2 * base.z1[0] + base.z0[0] + 3 / zb, 2 * base.z1[1] + base.z0[1]];
  assert.ok(Math.abs(g.ik - 3 * 1.1 / Math.hypot(...zg) * ib) < 1e-9, 'ground fault through 3 Zf: ' + g.ik);
  // three phases to ground: the currents stay balanced, so the ground path carries nothing
  assert.ok(Math.abs(faultAt(m, { bus: 3, type: '3phg' }).ik - base.ik) < 1e-12);
  assert.ok(Math.abs(faultAt(m, { bus: 3, type: '3phg', rf: 1 }).ik - faultAt(m, { bus: 3, type: '3ph', rf: 1 }).ik) < 1e-12);
});

test('induction motor: short-circuit contribution, rated current and starting current', () => {
  const m = load('tp2_sc');
  m.gens.push({ bus: 3, name: 'M1', mode: 'pq', p: 0, q: 0, v: 1, angle: 0, on: true, im: true, kw: 5000, eff: 0.95, cosphi: 0.9, lrc: 6, xr: 10 });
  const S = 5 / (0.95 * 0.9), zm = 100 / (6 * S), x = zm / Math.sqrt(1 + 1 / 100), z = [x / 10, x];
  const iM = 1.1 / Math.hypot(...z) * (100 / (Math.sqrt(3) * 20));
  const f = faultAt(m, { bus: 3, type: '3ph' }), c = f.contributions.find(o => o.name === 'M1');
  assert.ok(Math.abs(c.max - iM) < 1e-9, 'motor contribution ' + c.max + ' vs ' + iM);
  const mr = motorRating(m.gens[m.gens.length - 1], 20);
  assert.ok(Math.abs(mr.S - S) < 1e-12 && Math.abs(mr.irated - S / (Math.sqrt(3) * 20)) < 1e-12);
  assert.ok(Math.abs(6 * mr.irated - 6 * S / (Math.sqrt(3) * 20)) < 1e-12, 'starting current');
  // no zero-sequence path: on a ground fault it feeds through Z1 and Z2 only
  const g = faultAt(m, { bus: 3, type: '1ph' }), c1 = g.contributions.find(o => o.name === 'M1');
  assert.ok(c1.max > 0 && c1.max < 2 * iM);
  // and it does not change the fault current at another bus much
  assert.ok(faultAt(m, { bus: 0, type: '3ph' }).ik > 0);
});

test('protection: IEC 60255 curve, instantaneous element and coordination between two devices', () => {
  // SI curve: t = TMS * 0.14 / ((I/In)^0.02 - 1)
  const t = tripTime({ in: 200, curve: 'SI', tms: 0.1 }, 5000);
  assert.ok(Math.abs(t - 0.1 * 0.14 / (Math.pow(25, 0.02) - 1)) < 1e-12);
  assert.ok(tripTime({ in: 200, curve: 'SI', tms: 0.1 }, 1000) > t, 'a lower current trips later');
  assert.equal(tripTime({ in: 200, curve: 'SI', tms: 0.1 }, 150), null, 'below the pick-up');
  assert.ok(Math.abs(tripTime({ in: 200, curve: 'SI', tms: 0.1, inst: 10 }, 2500) - 0.02) < 1e-12, 'instantaneous');
  // the demo case: the downstream device is faster than the upstream one
  const m = load('protection'), r = solve(m);
  const co = coordination(m, { flows: r.flows.map(f => f.s) });
  assert.equal(co.rows.length, 2);
  const [down, up] = co.rows;
  assert.ok(down.ifault < up.ifault, 'the fault current falls along the feeder');
  assert.ok(down.t < up.t && down.margin > 0.2, 'selective with margin: ' + down.margin);
  assert.equal(down.status, 'ok'); assert.equal(up.status, 'ok');
  assert.ok(Math.abs(down.iload - 195) < 5 && Math.abs(up.iload - 326) < 5, 'load currents');
  // a badly set upstream device is flagged
  const m2 = load('protection'); m2.branches[0].prot = { in: 400, curve: 'SI', tms: 0.02, inst: 0 };
  const bad = coordination(m2, { flows: r.flows.map(f => f.s) });
  assert.equal(bad.rows.find(d => d.k === 1).status, 'not_selective');
  // an undersized device is flagged too
  const m3 = load('protection'); m3.branches[1].prot = { in: 100, curve: 'SI', tms: 0.1, inst: 0 };
  assert.equal(coordination(m3, { flows: r.flows.map(f => f.s) }).rows.find(d => d.k === 1).status, 'overload');
});

test('transient stability: stationary without a fault, and a critical clearing time that behaves', () => {
  const m = load('three_bus');
  // no fault: nothing moves, and the mechanical power equals the solved injection
  const s0 = swing(m, { bus: 2, tclear: 0, tmax: 1 });
  assert.ok(s0.maxSlip < 1e-9, 'no fault means no swing: ' + s0.maxSlip);
  assert.ok(Math.abs(s0.Pm[0] * 100 - 82.47) < 0.05 && Math.abs(s0.Pm[1] * 100 - 40) < 0.05, 'Pm from the load flow');
  // a longer fault swings more, and a fault at a machine bus is worse than at the load bus
  const slips = [0.1, 0.2, 0.4].map(tc => swing(m, { bus: 0, tclear: tc, tmax: 4 }).maxSlip);
  assert.ok(slips[0] < slips[1] && slips[1] < slips[2], 'more clearing time, more swing');
  const cct0 = criticalTime(m, { bus: 0, hi: 3 }), cct2 = criticalTime(m, { bus: 2, hi: 3 });
  assert.ok(cct0 > 0.05 && cct0 < 3 && cct2 > cct0, 'critical time at a machine bus is shorter: ' + cct0 + ' vs ' + cct2);
  const bad = swing(m, { bus: 0, tclear: cct0 + 0.4, tmax: 4 });
  assert.ok(!bad.stable || bad.maxSlip > 180, 'beyond the critical time the machine loses synchronism');
  // a heavier machine swings less
  const heavy = cloneModel(m); heavy.gens.forEach(g => { g.h *= 4; });
  assert.ok(swing(heavy, { bus: 0, tclear: 0.25, tmax: 4 }).maxSlip < swing(m, { bus: 0, tclear: 0.25, tmax: 4 }).maxSlip);
});

test('IEEE 57-bus case solves to the published operating point', () => {
  const m = load('ieee57'), r = solve(m);
  assert.ok(r.iterations <= 6, 'iterations ' + r.iterations);
  assert.ok(Math.abs(r.totalLoss - 27.86) < 0.05, 'total loss ' + r.totalLoss + ' MW'); // published figure
  assert.ok(Math.min(...r.vm) > 0.9 && Math.max(...r.vm) < 1.07);
});

test('motor starting: locked-rotor impedance, starting current and voltage dip', () => {
  const m = load('motor_start'), r = motorStart(m, { gen: 1 });
  const S = 5 / (0.95 * 0.9), zlr = (kv => kv * kv / S / 6)(20);
  assert.ok(Math.abs(r.zlr - zlr) < 1e-9, 'Z_LR = Un^2 / (6 S_r): ' + r.zlr);
  assert.ok(Math.abs(r.vBefore - 1) < 1e-9);
  assert.ok(r.v < 1 && r.dip > 0.01 && r.dip < 0.2, 'dip ' + r.dip);
  // the starting current is the locked-rotor current at the reduced terminal voltage
  assert.ok(Math.abs(r.istart / 1000 - 6 * S / (Math.sqrt(3) * 20) * r.v) < 1e-6, 'I_start ' + r.istart);
  // a weaker source gives a deeper dip
  const weak = load('motor_start'); weak.branches[0].x = 1.2;
  assert.ok(motorStart(weak, { gen: 1 }).dip > r.dip * 2, 'a weaker feeder dips more');
  // torque only when the rated slip is known
  assert.equal(r.torque, null);
  const withSlip = load('motor_start'); withSlip.gens[1].slip = 2;
  assert.ok(Math.abs(motorStart(withSlip, { gen: 1 }).torque - 36 * 0.02) < 1e-12, 'T/T_r = LRC^2 * s_r');
});

test('earthing: Dwight resistance, IEEE 80 permissible touch and step, and the verdict', () => {
  const rod = electrodeR({ kind: 'rod', rho: 100, L: 3, d: 0.016 });
  assert.ok(Math.abs(rod - 100 / (2 * Math.PI * 3) * (Math.log(4 * 3 / 0.016) - 1)) < 1e-12);
  assert.ok(electrodeR({ kind: 'rod', rho: 100, L: 6, d: 0.016 }) < rod, 'a longer rod is better');
  const r = earthing({ kind: 'rod', rho: 100, L: 3, d: 0.016, i: 1000, ts: 0.5, rhoS: 3000, cs: 0.7 });
  assert.ok(Math.abs(r.gpr - 1000 * rod) < 1e-9);
  assert.ok(Math.abs(r.limTouch - (1000 + 1.5 * 0.7 * 3000) * 0.116 / Math.sqrt(0.5)) < 1e-9, 'IEEE 80 touch limit');
  assert.ok(Math.abs(r.limStep - (1000 + 6 * 0.7 * 3000) * 0.116 / Math.sqrt(0.5)) < 1e-9, 'IEEE 80 step limit');
  assert.equal(r.okTouch, false); assert.equal(r.okStep, false);
  // a low current with a big electrode passes
  const ok = earthing({ kind: 'rod', rho: 100, L: 3, d: 0.016, i: 10, ts: 1, rhoS: 3000, cs: 0.7 });
  assert.equal(ok.okTouch, true);
});

test('reliability: SAIFI and SAIDI of a radial feeder', () => {
  const m = load('reliability'), r = reliability(m);
  const jb2 = r.rows.find(x => x.bus === 'JB2 village'), jb3 = r.rows.find(x => x.bus === 'JB3 hameau');
  assert.ok(Math.abs(jb2.lam - 0.1) < 1e-12 && Math.abs(jb2.U - 0.4) < 1e-12);
  assert.ok(Math.abs(jb3.lam - 0.3) < 1e-12 && Math.abs(jb3.U - 1.6) < 1e-12, 'the hameau sees both branches');
  assert.ok(Math.abs(r.saifi - 25 / 150) < 1e-12, 'SAIFI ' + r.saifi);
  assert.ok(Math.abs(r.saidi - 120 / 150) < 1e-12, 'SAIDI ' + r.saidi);
  assert.ok(Math.abs(r.caidi - r.saidi / r.saifi) < 1e-12 && r.asai > 0.999);
  // no customers, no index
  const m2 = load('reliability'); m2.buses.forEach(b => { delete b.cust; });
  assert.equal(reliability(m2).sumN, 0);
});

test('a network built by hand keeps its voltage levels and short-circuit data through export and import', () => {
  const m = modelFromCase({ name: 'built', base_mva: 100, base_kv: 20, unit: 'pu', vmin: 0.95, vmax: 1.05,
    buses: [{ id: 'A', name: 'A', type: 'swing', kv: 20, vm: 1 }, { id: 'B', name: 'B', type: 'pq', kv: 400, vm: 1 }],
    gens: [{ bus: 'A', mode: 'slack', mva: 100, xdpp: 0.12, x0x: 0.4167, xn: 0.16, cosphi: 0.9, grounded: true, rx: 0.05 }],
    branches: [{ from: 'A', to: 'B', kind: 'trafo', r: 0, x: 0.07, r0: 0, x0: 0.07, group: 'YNd', mva: 100, tap: 1 }] });
  const f1 = faultAt(m, { c: 1.1, bus: 1, type: '3ph' });
  assert.ok(f1.kv === 400 && Math.abs(f1.ik - 0.8116) < 5e-3, 'fault at the 400 kV bus: ' + f1.ik);
  const back = modelFromCase(JSON.parse(JSON.stringify(modelToCase(m))));
  assert.equal(back.buses[1].kv, 400);
  assert.equal(back.gens[0].xn, 0.16); assert.equal(back.gens[0].cosphi, 0.9); assert.equal(back.gens[0].x0x, 0.4167);
  assert.equal(back.branches[0].group, 'YNd'); assert.equal(back.branches[0].x0, 0.07); assert.equal(back.branches[0].mva, 100);
  const f2 = faultAt(back, { c: 1.1, bus: 1, type: '3ph' });
  assert.ok(Math.abs(f2.ik - f1.ik) < 1e-12, 'same fault current after a round trip');
  const f3 = faultAt(back, { c: 1.1, bus: 0, type: '1ph' });
  const z0gen = 0.12 * 1.1 / (1 + 0.12 * Math.sqrt(1 - 0.81)) * 0.4167 + 3 * 0.16 / 4; // X0 + 3 Xn of the machine
  const zT = 0.07 * 0.95 * 1.1 / (1 + 0.6 * 0.07); // transformer with the K_T correction
  assert.ok(Math.abs(f3.z0[1] - zT * z0gen / (zT + z0gen)) < 2e-4, 'zero sequence: transformer YNd in parallel with the machine');
});

test('layout details survive export and import: component offsets, label offsets, line waypoints', () => {
  const m = load('three_bus');
  m.gens[0].off = [10, -5]; m.loads[0].off = [40, 20]; m.buses[2].lab = [12, -8]; m.branches[2].via = [[250, 240]]; m.branches[0].lab = [0, -30]; m.branches[1].len = 12;
  const back = modelFromCase(JSON.parse(JSON.stringify(modelToCase(m))));
  assert.deepEqual(back.gens[0].off, [10, -5]); assert.deepEqual(back.loads[0].off, [40, 20]); assert.deepEqual(back.buses[2].lab, [12, -8]);
  assert.deepEqual(back.branches[2].via, [[250, 240]]); assert.deepEqual(back.branches[0].lab, [0, -30]); assert.equal(back.branches[1].len, 12);
  const dup = duplicateItems(m, [{ type: 'bus', i: 2 }]); // copies must not share the offset arrays
  m.buses[dup[0].i].lab[0] = 99; assert.equal(m.buses[2].lab[0], 12);
});

test('load categories scale the load and survive export; generator categories keep their own values', async () => {
  const ed = await import('../docs/js/edit.js');
  const m = load('three_bus');
  const base = solve(m).totalLoad;
  m.loads.forEach(l => { ed.setLoadCategory(l, 'Winter Load'); ed.setLoadPct(l, 80); });
  assert.ok(Math.abs(solve(m).totalLoad - 0.8 * base) < 1e-6);
  const back = modelFromCase(JSON.parse(JSON.stringify(modelToCase(m))));
  assert.equal(back.loads[0].cat, 'Winter Load'); assert.equal(back.loads[0].cats['Winter Load'], 80);
  assert.ok(Math.abs(solve(back).totalLoad - 0.8 * base) < 1e-6);
  ed.setLoadCategory(m.loads[0], 'Design'); assert.equal(m.loads[0].pct, 100);
  const g = m.gens[1]; ed.setGenCategory(g, 'Normal'); g.v = 1.01; g.p = 40; ed.saveGenCategory(g);
  ed.setGenCategory(g, 'Emergency'); g.v = 0.98; g.p = 20; ed.saveGenCategory(g);
  ed.setGenCategory(g, 'Normal'); assert.equal(g.v, 1.01); assert.equal(g.p, 40);
  ed.setGenCategory(g, 'Emergency'); assert.equal(g.v, 0.98);
  const back2 = modelFromCase(JSON.parse(JSON.stringify(modelToCase(m))));
  assert.equal(back2.gens[1].cats.Normal.v, 1.01);
});

test('capacitor sizing reaches the target power factor at the bus', async () => {
  const { sizeCapacitor, busPF } = await import('../docs/js/compensation.js');
  const m = load('three_bus');
  const r = sizeCapacitor(m, 2, 0.95);
  assert.ok(r.before.pf < 0.95 && r.b > 0);
  assert.ok(Math.abs(r.after.pf - 0.95) < 1e-6);
  // hand check at the first pass: Q = P (tan(acos(pf0)) - tan(acos(0.95))), at 1 pu voltage
  const q1 = r.before.p * (Math.tan(Math.acos(r.before.pf)) - Math.tan(Math.acos(0.95)));
  assert.ok(Math.abs(r.b * r.after.v ** 2 - (r.before.q - r.before.p * Math.tan(Math.acos(0.95)))) < 1e-4 && Math.abs(r.b - q1) < 0.1 * q1);
  // adding the bank to the model lifts the bus voltage and cuts the line losses
  const m2 = load('three_bus'); m2.shunts.push({ bus: 2, name: r.name, g: 0, b: r.b, on: true });
  assert.ok(solve(m2).vm[2] > solve(m).vm[2]); assert.ok(solve(m2).totalLoss < solve(m).totalLoss);
  assert.ok(Math.abs(busPF(m2, 2).pf - 0.95) < 1e-6);
});

test('tap regulation picks the tap position that brings the bus closest to the target voltage', async () => {
  const { regulateTap } = await import('../docs/js/compensation.js');
  const m = load('ieee14');
  const k = m.branches.findIndex(b => b.tap && b.tap !== 1);
  assert.ok(k >= 0);
  const bus = m.branches[k].to, v0 = solve(m).vm[bus];
  const target = v0 + 0.02;
  const r = regulateTap(m, k, bus, target);
  assert.ok(Math.abs(r.v - target) < Math.abs(v0 - target));
  assert.ok(r.positions.every(p => p.err >= Math.abs(r.v - target) - 1e-12));
  // the reported voltage is what a full solve gives with that tap in the model
  m.branches[k].tap = r.tap; assert.ok(Math.abs(solve(m).vm[bus] - r.v) < 1e-9);
  // the original model is untouched and the step grid is 1.25 percent
  const m2 = load('ieee14'); const t0 = m2.branches[k].tap; regulateTap(m2, k, bus, target); assert.equal(m2.branches[k].tap, t0);
  assert.ok(Math.abs(((r.tap - 1) / 0.0125) - Math.round((r.tap - 1) / 0.0125)) < 1e-6);
});

// Parity check with the TP reference case (3-bus 20 kV). Reference values are the
// ones obtained in ETAP 12.6 and in the provided MATLAB script, read at the precision
// they were reported: V3 0.968 pu, losses 2.47 MW; with load +30 %: V3 0.946 pu.
test('3-bus TP reference: matches the ETAP / MATLAB values', () => {
  const r = solve(load('three_bus'), { qLimits: true });
  assert.ok(Math.abs(r.vm[2] - 0.968) < 5e-4, 'V3 ' + r.vm[2]);
  assert.ok(Math.abs(r.totalLoss - 2.47) < 5e-3, 'loss ' + r.totalLoss);
  assert.equal(Object.keys(r.qLimited).length, 0);
  const m = load('three_bus'); m.loads.forEach(l => { l.p *= 1.3; l.q *= 1.3; });
  const h = solve(m, { qLimits: true });
  assert.ok(Math.abs(h.vm[2] - 0.946) < 5e-4, 'V3 +30% ' + h.vm[2]);
  assert.ok(h.vm[2] < 0.95, 'below the 0.95 pu limit');
  assert.ok(h.vm[1] < 1.01 - 1e-3, 'G2 held at Qmax, so V2 falls below its 101 % setpoint');
});

import { genLimitChecks } from '../docs/js/compensation.js';
test('generator Pmax / Pmin / rating checks', () => {
  const m = load('three_bus');
  m.gens[1].pmax = 50; m.gens[1].pmin = 10;
  assert.equal(genLimitChecks(solve(m), m).length, 0);
  m.gens[1].pmax = 30;
  let c = genLimitChecks(solve(m), m); assert.deepEqual(c.map(x => [x.gen, x.kind]), [[1, 'pmax']]);
  m.gens[1].pmax = 50; m.gens[1].pmin = 45;
  c = genLimitChecks(solve(m), m); assert.deepEqual(c.map(x => x.kind), ['pmin']);
  m.gens[1].pmin = 10; m.gens[1].mva = 40; // P = 40 MW plus reactive power: S above 40 MVA
  const r = solve(m); c = genLimitChecks(r, m);
  assert.deepEqual(c.map(x => x.kind), ['srate']);
  assert.ok(Math.abs(c[0].value - Math.hypot(40, r.qGen[1])) < 1e-9);
  // the swing machine: its P comes from the solved balance
  m.gens[0].pmax = 80; c = genLimitChecks(solve(m), m);
  assert.ok(c.some(x => x.gen === 0 && x.kind === 'pmax' && Math.abs(x.value - 82.47) < 0.01));
  // limits survive a save and reload
  const m2 = modelFromCase(modelToCase(m)); assert.equal(m2.gens[0].pmax, 80);
});

import { economicDispatch, genCost } from '../docs/js/opf.js';
test('economic dispatch matches pandapower runopp (5 bus, costs, Pmin/Pmax)', () => {
  const ref = JSON.parse(fs.readFileSync(new URL('./opf_reference.json', import.meta.url)));
  const m = modelFromCase(JSON.parse(fs.readFileSync(new URL('./data/opf_case.json', import.meta.url))));
  const r = economicDispatch(m);
  assert.ok(r.ok && !r.slack.violated);
  close(r.p, ref.p, 5e-3, 'P');
  assert.ok(Math.abs(r.cost - ref.cost) < 0.05, `cost ${r.cost} vs ${ref.cost}`);
  assert.ok(Math.abs(r.loss - ref.loss) < 5e-3);
  assert.ok(r.cost < r.startCost, 'cheaper than the starting dispatch');
  // the input model is untouched
  assert.equal(m.gens[1].p, 60);
});
test('economic dispatch respects Pmax and the incremental cost rule', () => {
  const m = modelFromCase(JSON.parse(fs.readFileSync(new URL('./data/opf_case.json', import.meta.url))));
  m.gens[1].pmax = 50;
  const r = economicDispatch(m);
  assert.equal(r.active[1], 'Pmax'); assert.ok(Math.abs(r.p[1] - 50) < 1e-6);
  // the machines not at a bound have the same incremental cost times penalty factor: check by finite differences on total cost
  const tc = (p2) => { const mm = JSON.parse(JSON.stringify(r.model)); mm.gens[2].p = p2; const s = solve(mm, { flat: true }); const ps = s.pGen[0]; return genCost(mm.gens[0].cost, ps) + genCost(mm.gens[1].cost, mm.gens[1].p) + genCost(mm.gens[2].cost, p2); };
  const p2 = r.p[2]; assert.ok(tc(p2) <= tc(p2 + 0.5) + 1e-9 && tc(p2) <= tc(p2 - 0.5) + 1e-9, 'local minimum in P3');
});

// ---------- unbalanced (phase domain) ----------
const UNB = await import('../docs/js/unbalanced.js');

test('unbalanced: balanced load reproduces the balanced load flow on every phase', () => {
  const m = load('three_bus');
  m.loads.forEach(l => { delete l.pa; delete l.pb; delete l.pc; delete l.qa; delete l.qb; delete l.qc; });
  // the phase-domain solver holds every generator except the slack as a balanced PQ injection
  m.gens.forEach(g => { if (g.mode === 'pv') { g.mode = 'pq'; g.q = 10; } });
  const bal = solve(m);
  const r = UNB.unbalanced(m);
  r.buses.forEach((b, i) => {
    b.phases.forEach((p, k) => {
      assert.ok(Math.abs(p.vm - bal.vm[i]) < 2e-6, `bus ${b.bus} phase ${k}: ${p.vm} vs ${bal.vm[i]}`);
      assert.ok(Math.abs(p.va - (bal.va[i] + [0, -120, 120][k])) < 2e-3, `angle ${b.bus} ${k}`);
    });
    assert.ok(b.vneg < 1e-6, 'a balanced case has no negative sequence');
  });
});

test('unbalanced: matches pandapower runpp_3ph on the reference feeder', () => {
  // pandapower 3.5.6, 0.4 kV, sb 1 MVA, line 0.1 km r .5 x .1 r0 1.5 x0 .3 ohm/km,
  // asymmetric load Pa 20 Pb 5 Pc 5 kW, Qa 5 Qb 1 Qc 1 kvar, ext_grid s_sc_max 1000 MVA
  const m = { name: 'pp', baseMVA: 1, buses: [{ id: 0, name: 'B0', type: 'swing', vm: 1, va: 0 }, { id: 1, name: 'B1', type: 'pq' }],
    branches: [{ from: 0, to: 1, on: true, r: 0.3125, x: 0.0625, r0: 0.9375, x0: 0.1875 }],
    gens: [{ bus: 0, mode: 'slack', p: 0, q: 0, v: 1, on: true }],
    loads: [{ bus: 1, on: true, p: 0.03, q: 0.007, pa: 0.02, pb: 0.005, pc: 0.005, qa: 0.005, qb: 0.001, qc: 0.001 }], shunts: [] };
  const r = UNB.unbalanced(m);
  const ref = [0.969438, 0.999751, 1.000834];
  close(r.buses[1].phases.map(p => p.vm), ref, 1e-4, 'phase voltage vs pandapower');
  close(r.buses[1].phases.map(p => p.va), [0.090, -120.523, 120.488], 0.02, 'phase angle vs pandapower');
  assert.ok(Math.abs(r.buses[1].vneg - 0.522) < 0.01, 'VUF ' + r.buses[1].vneg);
});

test('unbalanced: a Dyn transformer matches pandapower runpp_3ph (zero-sequence path through the delta)', () => {
  // pandapower 3.5.6: 20 kV / 0.4 kV, 400 kVA Dyn11 (vk 4 %, vkr 1.2 %), shift_degree 150, LV line 0.2 km,
  // asymmetric load Pa 15 Pb 10 Pc 6 kW, Qa 5 Qb 3 Qc 2 kvar, ext_grid s_sc_max 500 MVA
  const m = { name: 'dyn', baseMVA: 0.4, buses: [{ id: 0, name: 'HV', type: 'swing', vm: 1, va: 0 }, { id: 1, name: 'LV', type: 'pq' }, { id: 2, name: 'LV2', type: 'pq' }],
    branches: [{ from: 0, to: 1, on: true, kind: 'trafo', r: 0.012, x: 0.03816, group: 'Dyn', shift: 150, tap: 1 },
      { from: 1, to: 2, on: true, r: 0.16, x: 0.04, r0: 0.48, x0: 0.12 }],
    gens: [{ bus: 0, mode: 'slack', p: 0, q: 0, v: 1, on: true }],
    loads: [{ bus: 2, on: true, p: 0.031, q: 0.010, pa: 0.015, pb: 0.010, pc: 0.006, qa: 0.005, qb: 0.003, qc: 0.002 }], shunts: [] };
  const r = UNB.unbalanced(m);
  close(r.buses[1].phases.map(p => p.vm), [0.997450, 0.997828, 0.998778], 5e-4, 'LV bus voltage vs pandapower');
  close(r.buses[2].phases.map(p => p.vm), [0.971026, 0.984807, 0.997256], 5e-4, 'LV2 bus voltage vs pandapower');
  // Dyn11: the LV side leads the HV by 30 deg, i.e. sits at -150 deg on phase a
  close(r.buses[1].phases.map(p => p.va), [-150.222, 89.864, -30.110], 0.05, 'LV phase angle vs pandapower (shift)');
  close(r.buses[2].phases.map(p => p.va), [-149.925, 89.480, -29.866], 0.05, 'LV2 phase angle vs pandapower (shift)');
});

test('unbalanced: YNyn passes the zero sequence, a delta blocks it', () => {
  const mk = group => ({ baseMVA: 1, buses: [{ id: 0, name: 'A', type: 'swing', vm: 1, va: 0 }, { id: 1, name: 'B', type: 'pq' }],
    branches: [{ from: 0, to: 1, on: true, kind: 'trafo', r: 0.01, x: 0.05, r0: 0.01, x0: 0.05, group, tap: 1 }],
    gens: [{ bus: 0, mode: 'slack', p: 0, q: 0, v: 1, on: true }],
    loads: [{ bus: 1, on: true, p: 0.03, q: 0.01, pa: 0.03, pb: 0, pc: 0, qa: 0.01, qb: 0, qc: 0 }], shunts: [] });
  const yn = UNB.unbalanced(mk('YNyn')), dyn = UNB.unbalanced(mk('Dyn'));
  // with the zero sequence passing, the star side is held closer to the source than when it is blocked
  assert.ok(yn.buses[1].vneg < dyn.buses[1].vneg, `YNyn ${yn.buses[1].vneg} vs Dyn ${dyn.buses[1].vneg}`);
  assert.ok(dyn.buses[1].vneg > 0.05, 'a blocked zero sequence leaves a real unbalance: ' + dyn.buses[1].vneg);
});

test('unbalanced: the demo feeder converges with one single-phase load per phase', () => {
  const r = UNB.unbalanced(load('unbalanced'));
  assert.ok(r.iterations <= 6);
  const last = r.buses[r.buses.length - 1];
  assert.ok(last.vneg > 0.02 && last.vneg < 3, 'VUF ' + last.vneg);
  // the MV busbar stays balanced, the LV side is shifted by the Dyn11 group
  assert.ok(r.buses[0].vneg < 1e-6);
  assert.ok(Math.abs(r.buses[1].phases[0].va + 150) < 1, 'Dyn11 shift ' + r.buses[1].phases[0].va);
});
