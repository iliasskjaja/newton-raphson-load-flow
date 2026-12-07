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
  const m2 = load('ieee14'); m2.buses[0].type = 'pq';
  assert.throws(() => solve(m2), /no_swing/);
});

test('step traces: fast decoupled records both corrections, Gauss-Seidel ends on the converged state', () => {
  const fd = solve(load('ieee14'), { method: 'fast_decoupled', flat: true });
  assert.ok(fd.trace[0].dth.length === 13 && fd.trace[0].dv.length === 9);
  assert.ok(fd.extra.bp.length === 13 && fd.extra.bpp.length === 9);
  const gs = solve(load('three_bus'), { method: 'gauss_seidel', flat: true });
  assert.ok(gs.trace.at(-1).err < 1e-8 && gs.trace.at(-1).iter === gs.iterations);
});
