// Economic dispatch with network losses, on top of the AC load flow.
// Minimises sum(a + b P + c P^2) over the active powers of the PV generators that have a cost and Pmin/Pmax,
// plus the cost of the swing machine, whose P is the balance of the load flow (so it includes the losses).
// Generator voltages are held at their setpoints. Method: projected Newton on the box Pmin..Pmax with finite
// difference gradient and Hessian of the full load-flow cost. The swing machine's own Pmin/Pmax are not enforced;
// the result says when they are violated.
import { solve, cloneModel } from './loadflow.js';

export const genCost = (c, p) => (c ? (c.a || 0) + (c.b || 0) * p + (c.c || 0) * p * p : 0);

export function dispatchableGens(m) {
  return m.gens.map((g, k) => ({ g, k })).filter(({ g }) => g.on && g.cost && Number.isFinite(g.pmin) && Number.isFinite(g.pmax) && g.mode === 'pv');
}

// Returns { ok, why?, p: [per generator index], cost, startCost, loss, iterations, slack: {p, cost, pmin, pmax, violated}, active: {k: 'Pmin'|'Pmax'}, result }
export function economicDispatch(m0, opts = {}) {
  const m = cloneModel(m0), tol = opts.tol || 1e-7, maxIt = opts.maxIter || 60, h = 1e-3;
  const sl = m.gens.findIndex(g => g.on && g.mode === 'slack');
  if (sl < 0) return { ok: false, why: 'no_slack' };
  const gs = m.gens[sl];
  if (!gs.cost) return { ok: false, why: 'no_cost_slack' };
  const dv = dispatchableGens(m);
  if (!dv.length) return { ok: false, why: 'no_dispatchable' };
  const sol = opt => solve(m, Object.assign({ flat: true, qLimits: !!opts.qLimits }, opt));
  const slackP = r => r.pGen[gs.bus] - m.gens.filter((o, q) => q !== sl && o.on && o.bus === gs.bus && o.mode !== 'slack').reduce((a, o) => a + o.p, 0);
  const lo = dv.map(d => d.g.pmin), hi = dv.map(d => d.g.pmax);
  const f = x => {
    dv.forEach((d, i) => { m.gens[d.k].p = x[i]; });
    let r; try { r = sol(); } catch (e) { return Infinity; }
    if (!r || !Number.isFinite(r.totalLoss)) return Infinity;
    return dv.reduce((a, d, i) => a + genCost(d.g.cost, x[i]), 0) + genCost(gs.cost, slackP(r));
  };
  const clamp = x => x.map((v, i) => Math.min(hi[i], Math.max(lo[i], v)));
  let x = clamp(dv.map(d => d.g.p));
  const startCost = f(x), n = x.length;
  const grad = x => x.map((_, i) => { const a = x.slice(), b = x.slice(); a[i] += h; b[i] -= h; return (f(a) - f(b)) / (2 * h); });
  const hess = x => { const H = []; const f0 = f(x); for (let i = 0; i < n; i++) { H.push([]); for (let j = 0; j < n; j++) { const pp = x.slice(), pm = x.slice(), mp = x.slice(), mm = x.slice(); if (i === j) { pp[i] += 2 * h; pm[i] -= 2 * h; H[i].push((f(pp) - 2 * f0 + f(pm)) / (4 * h * h)); } else { pp[i] += h; pp[j] += h; pm[i] += h; pm[j] -= h; mp[i] -= h; mp[j] += h; mm[i] -= h; mm[j] -= h; H[i].push((f(pp) - f(pm) - f(mp) + f(mm)) / (4 * h * h)); } } } return H; };
  const solveLin = (A, b) => { const N = b.length, M = A.map((r, i) => r.concat([b[i]])); for (let c = 0; c < N; c++) { let p = c; for (let r = c + 1; r < N; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r; if (Math.abs(M[p][c]) < 1e-12) return null; [M[c], M[p]] = [M[p], M[c]]; for (let r = 0; r < N; r++) if (r !== c) { const k = M[r][c] / M[c][c]; for (let q = c; q <= N; q++) M[r][q] -= k * M[c][q]; } } return M.map((r, i) => r[N] / r[i]); };
  let it = 0, fx = startCost, g = grad(x);
  for (; it < maxIt; it++) {
    const act = x.map((v, i) => (v <= lo[i] + 1e-9 && g[i] > 0) || (v >= hi[i] - 1e-9 && g[i] < 0));
    const free = x.map((_, i) => i).filter(i => !act[i]);
    if (!free.length || Math.max(...free.map(i => Math.abs(g[i]))) < tol) break;
    const H = hess(x), A = free.map(i => free.map(j => H[i][j])), b = free.map(i => -g[i]);
    let s = solveLin(A, b); if (!s) s = b;
    let step = 1, xn, fn;
    for (let ls = 0; ls < 30; ls++) {
      xn = x.slice(); free.forEach((i, q) => { xn[i] = x[i] + step * s[q]; }); xn = clamp(xn); fn = f(xn);
      if (fn <= fx - 1e-12) break; step /= 2;
    }
    if (!(fn <= fx)) break;
    const moved = Math.max(...xn.map((v, i) => Math.abs(v - x[i])));
    x = xn; fx = fn; g = grad(x);
    if (moved < 1e-10) break;
  }
  dv.forEach((d, i) => { m.gens[d.k].p = x[i]; });
  const r = sol(), sp = slackP(r);
  const p = m.gens.map(g2 => g2.p); p[sl] = sp;
  const active = {}; dv.forEach((d, i) => { if (x[i] <= lo[i] + 1e-7) active[d.k] = 'Pmin'; else if (x[i] >= hi[i] - 1e-7) active[d.k] = 'Pmax'; });
  const slack = { k: sl, p: sp, cost: genCost(gs.cost, sp), pmin: gs.pmin, pmax: gs.pmax, violated: (Number.isFinite(gs.pmax) && sp > gs.pmax + 1e-6) || (Number.isFinite(gs.pmin) && sp < gs.pmin - 1e-6) };
  return { ok: true, p, cost: fx, startCost, loss: r.totalLoss, iterations: it, slack, active, dispatched: dv.map(d => d.k), result: r, model: m };
}
