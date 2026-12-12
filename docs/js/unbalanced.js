// Unbalanced load flow in the phase domain (a, b, c). The network is described by its sequence impedances and the
// phase-domain branch admittance is Z_abc = A diag(Z0, Z1, Z2) A^-1 (Fortescue), so the same data as the short-circuit
// module is used. Loads are per phase (default: a third of the balanced value on each phase), the slack bus holds a
// balanced voltage, and the other generators are taken as balanced PQ injections split in thirds.
// Scope: lines and YNyn / Yy transformers. A delta winding (Dyn, YNd, Dd) is refused rather than approximated.
import { flatten, solveLinear } from './loadflow.js';

const ONE = [1, 0], W = [-0.5, -Math.sqrt(3) / 2], W2 = [-0.5, Math.sqrt(3) / 2];
const A = [[ONE, ONE, ONE], [ONE, W, W2], [ONE, W2, W]];
const cadd = (a, b) => [a[0] + b[0], a[1] + b[1]];
const cmul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const csub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const cdiv = (a, b) => { const d = b[0] * b[0] + b[1] * b[1]; return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]; };
const conj = a => [a[0], -a[1]];

// phase-domain 3x3 matrix from the three sequence values
function toPhase(z0, z1, z2) {
  const Z = [[z0, [0, 0], [0, 0]], [[0, 0], z1, [0, 0]], [[0, 0], [0, 0], z2]];
  const out = [[0, 0], [0, 0], [0, 0]].map(() => [[0, 0], [0, 0], [0, 0]]);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    let s = [0, 0];
    for (let p = 0; p < 3; p++) for (let q = 0; q < 3; q++) s = cadd(s, cmul(cmul(A[i][p], Z[p][q]), conj(A[j][q])));
    out[i][j] = [s[0] / 3, s[1] / 3];
  }
  return out;
}

function branchZ(br) {
  const z1 = [br.r, br.x], z0 = [br.r0 !== undefined ? br.r0 : 3 * br.r, br.x0 !== undefined ? br.x0 : 3 * br.x];
  return toPhase(z0, z1, z1);
}

export function unbalanced(m0, { tol = 1e-9, maxIter = 40 } = {}) {
  const m = flatten(m0), n = m.buses.length;
  for (const br of m.branches) if (br.on && br.kind === 'trafo' && br.group && /d/i.test(br.group)) throw new Error('delta_trafo');
  // 3n x 3n complex admittance
  const N = 3 * n;
  const Y = Array.from({ length: N }, () => Array.from({ length: N }, () => [0, 0]));
  const addBlock = (i, j, M, sign = 1) => {
    for (let p = 0; p < 3; p++) for (let q = 0; q < 3; q++) {
      const v = M[p][q];
      Y[3 * i + p][3 * j + q] = cadd(Y[3 * i + p][3 * j + q], [sign * v[0], sign * v[1]]);
    }
  };
  m.branches.forEach(br => {
    if (!br.on) return;
    const z = branchZ(br);
    const inv = invert3(z);
    addBlock(br.from, br.from, inv); addBlock(br.to, br.to, inv);
    addBlock(br.from, br.to, inv.map(r => r.map(x => [-x[0], -x[1]])));
    addBlock(br.to, br.from, inv.map(r => r.map(x => [-x[0], -x[1]])));
  });
  // shunts: balanced susceptance, split equally over the three phases
  m.buses.forEach((b, i) => {
    const y = [(b.gs || 0) / m.baseMVA, (b.bs || 0) / m.baseMVA];
    if (y[0] || y[1]) for (let p = 0; p < 3; p++) Y[3 * i + p][3 * i + p] = cadd(Y[3 * i + p][3 * i + p], [y[0] / 3, y[1] / 3]);
  });
  // specified injections per phase
  const S = Array.from({ length: N }, () => [0, 0]);
  m.buses.forEach((b, i) => {
    // the residual is V.conj(I) in phase pu, so a per-phase power is 3x its share of the three-phase base
    const per = [-(b.pd || 0) / m.baseMVA, -(b.qd || 0) / m.baseMVA];
    for (let p = 0; p < 3; p++) S[3 * i + p] = [per[0], per[1]];
  });
  (m.loads || []).forEach(l => {
    if (!l.on) return;
    const ph = [l.pa, l.pb, l.pc], qh = [l.qa, l.qb, l.qc];
    if (ph.some(v => v !== undefined) || qh.some(v => v !== undefined)) {
      // the load carries its own per-phase values: give back its third of the balanced split, then take the per-phase value
      const b = m.buses[l.bus], share = [b.pd / m.baseMVA, b.qd / m.baseMVA];
      for (let p = 0; p < 3; p++) S[3 * l.bus + p] = csub(cadd(S[3 * l.bus + p], share), [3 * (ph[p] || 0) / m.baseMVA, 3 * (qh[p] || 0) / m.baseMVA]);
    }
  });
  (m.gens || []).forEach(g => {
    if (!g.on || g.mode === 'slack') return;
    for (let p = 0; p < 3; p++) S[3 * g.bus + p] = cadd(S[3 * g.bus + p], [g.p / m.baseMVA, g.q / m.baseMVA]);
  });
  // slack bus: balanced voltage
  const sw = m.buses.findIndex(b => b.type === 'swing');
  if (sw < 0) throw new Error('no_swing');
  const vs = m.buses[sw].vm || 1, va = (m.buses[sw].va || 0) * Math.PI / 180;
  const rot = [0, -2 * Math.PI / 3, 2 * Math.PI / 3].map(a => [vs * Math.cos(va + a), vs * Math.sin(va + a)]);
  const fixed = new Set([0, 1, 2].map(p => 3 * sw + p));
  const idx = []; for (let k = 0; k < N; k++) if (!fixed.has(k)) idx.push(k);
  let V = Array.from({ length: N }, (_, k) => [1, 0]);
  for (let p = 0; p < 3; p++) V[3 * sw + p] = rot[p].slice();
  for (let k = 0; k < N; k++) if (!fixed.has(k)) V[k] = [Math.cos(-2 * Math.PI / 3 * (k % 3)), Math.sin(-2 * Math.PI / 3 * (k % 3))];
  const resid = vv => {
    const out = [];
    for (let k = 0; k < N; k++) {
      if (fixed.has(k)) continue;
      let cur = [0, 0];
      for (let j = 0; j < N; j++) cur = cadd(cur, cmul(Y[k][j], vv[j]));
      const s = cmul(vv[k], conj(cur));
      out.push(s[0] - S[k][0], s[1] - S[k][1]);
    }
    return out;
  };
  let iter = 0, norm = 1;
  while (iter < maxIter) {
    const F = resid(V);
    norm = Math.max(...F.map(Math.abs));
    if (norm < tol) break;
    const nv = idx.length * 2, J = Array.from({ length: nv }, () => new Float64Array(nv));
    const h = 1e-7;
    for (let c = 0; c < nv; c++) {
      const k = idx[Math.floor(c / 2)], part = c % 2;
      const V2 = V.map(x => x.slice()); V2[k][part] += h;
      const F2 = resid(V2);
      for (let r = 0; r < nv; r++) J[r][c] = (F2[r] - F[r]) / h;
    }
    const dx = solveLinear(J, F);
    for (let c = 0; c < nv; c++) { const k = idx[Math.floor(c / 2)], part = c % 2; V[k][part] -= dx[c]; }
    iter++;
  }
  if (!(norm < tol)) throw new Error('no_convergence');
  // results per bus and phase
  const out = m.buses.map((b, i) => {
    const ph = [0, 1, 2].map(p => {
      const v = V[3 * i + p];
      return { vm: Math.hypot(v[0], v[1]), va: Math.atan2(v[1], v[0]) * 180 / Math.PI };
    });
    let cur = [0, 0];
    for (let j = 0; j < N; j++) cur = cadd(cur, cmul(Y[3 * i][j], V[j]));
    return { bus: b.name, phases: ph, vneg: unbalance(ph) };
  });
  return { buses: out, iterations: iter, norm, Y };
}

// voltage unbalance factor of a bus (negative sequence / positive sequence, %), from the three phase voltages
function unbalance(ph) {
  const v = ph.map(p => [p.vm * Math.cos(p.va * Math.PI / 180), p.vm * Math.sin(p.va * Math.PI / 180)]);
  const a2 = [-0.5, -Math.sqrt(3) / 2], a1 = [-0.5, Math.sqrt(3) / 2];
  const v1 = cdiv(cadd(cadd(v[0], cmul(a1, v[1])), cmul(a2, v[2])), [3, 0]);
  const v2 = cdiv(cadd(cadd(v[0], cmul(a2, v[1])), cmul(a1, v[2])), [3, 0]);
  return 100 * Math.hypot(v2[0], v2[1]) / Math.max(1e-12, Math.hypot(v1[0], v1[1]));
}

function invert3(M) {
  const d = (a, b) => a[0] * b[0] - a[1] * b[1];
  const det = cadd(cadd(cmul(M[0][0], csub(cmul(M[1][1], M[2][2]), cmul(M[1][2], M[2][1]))),
    cmul([-1, 0], cmul(M[0][1], csub(cmul(M[1][0], M[2][2]), cmul(M[1][2], M[2][0]))))),
    cmul(M[0][2], csub(cmul(M[1][0], M[2][1]), cmul(M[1][1], M[2][0]))));
  const co = (i, j) => {
    const r = [0, 1, 2].filter(x => x !== i), c = [0, 1, 2].filter(x => x !== j);
    return csub(cmul(M[r[0]][c[0]], M[r[1]][c[1]]), cmul(M[r[0]][c[1]], M[r[1]][c[0]]));
  };
  return [0, 1, 2].map(i => [0, 1, 2].map(j => { const s = ((i + j) % 2 ? [-1, 0] : [1, 0]); return cdiv(cmul(s, co(j, i)), det); }));
}
