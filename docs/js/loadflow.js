// AC load flow engine: Newton-Raphson (polar, analytic Jacobian), fast decoupled (XB), Gauss-Seidel.
// Same formulation as the Python package in ../../newton_loadflow, checked against it in tests/engine.test.mjs.
// Network model (all in per unit on baseMVA unless stated):
//   {name, baseMVA, buses:[{id,name,type:'swing'|'pv'|'pq',pd,qd,gs,bs,vm,va,pg,qg,qmin,qmax,genOn,x,y}],
//    branches:[{from,to,r,x,b,tap,shift,on,rate,kind}]}   (from/to are bus indices; pd,qd,gs,bs,pg,qg in MW / Mvar)
// Editable form: generators, loads and shunts are elements of their own, any number per bus:
//   gens:[{bus,name,mode:'slack'|'pv'|'pq',p,q,v,angle,qmin,qmax,on}]  loads:[{bus,name,p,q,on}]  shunts:[{bus,name,g,b,on}]
// flatten() sums the elements into the bus fields above; solve, nMinus1 and loadingMargin call it themselves.

export const defaults = { flat: false };
export const METHODS = ['newton', 'fast_decoupled', 'gauss_seidel'];

export function cloneModel(m) { return JSON.parse(JSON.stringify(m)); }

// ---------- case import / export ----------
export function modelFromCase(d) {
  const unit = d.unit || 'pu';
  const baseKV = d.base_kv || 1;
  const baseMVA = d.base_mva || 100;
  const zb = baseKV * baseKV / baseMVA;
  const idx = {};
  const buses = d.buses.map((bd, i) => {
    idx[bd.id] = i;
    return { id: bd.id, name: String(bd.name !== undefined ? bd.name : bd.id), type: bd.type || 'pq', vm: bd.vm || 1, va: bd.va || 0,
      pd: 0, qd: 0, gs: 0, bs: 0, pg: 0, qg: 0, qmin: null, qmax: null, genOn: true, x: bd.x, y: bd.y, lab: bd.lab, kv: bd.kv, cust: bd.cust };
  });
  const gens = [], loads = [], shunts = [];
  // loads and shunts: explicit element lists win, otherwise one element per bus from the bus columns
  if (d.loads) d.loads.forEach(l => loads.push({ bus: idx[l.bus], name: l.name || ('L' + (loads.length + 1)), off: l.off, p: l.p || 0, q: l.q || 0, on: l.status === undefined ? true : !!l.status, cp: l.cp === undefined ? 1 : l.cp, ci: l.ci || 0, cz: l.cz || 0, pct: l.pct, cat: l.cat, cats: l.cats, pa: l.pa, pb: l.pb, pc: l.pc, qa: l.qa, qb: l.qb, qc: l.qc }));
  else d.buses.forEach((bd, i) => { if (bd.pd || bd.qd) loads.push({ bus: i, name: 'L' + (loads.length + 1), p: bd.pd || 0, q: bd.qd || 0, on: true, cp: 1, ci: 0, cz: 0 }); });
  if (d.shunts) d.shunts.forEach(h => shunts.push({ bus: idx[h.bus], name: h.name || ('Sh' + (shunts.length + 1)), g: h.g || 0, b: h.b || 0, off: h.off, on: h.status === undefined ? true : !!h.status }));
  else d.buses.forEach((bd, i) => { if (bd.gs || bd.bs) shunts.push({ bus: i, name: 'Sh' + (shunts.length + 1), g: bd.gs || 0, b: bd.bs || 0, on: true }); });
  const hasSlack = {};
  (d.gens || []).forEach(g => {
    const i = idx[g.bus], bt = buses[i].type;
    let mode = g.mode;
    if (!mode) mode = bt === 'swing' && !hasSlack[i] ? 'slack' : (bt === 'pq' ? 'pq' : 'pv');
    if (mode === 'slack') hasSlack[i] = true;
    gens.push({
      bus: i, name: g.name || ('G' + (gens.length + 1)), mode, p: g.pg || 0, q: g.qg || 0, v: g.vg !== undefined ? g.vg : buses[i].vm, angle: g.angle !== undefined ? g.angle : buses[i].va,
      qmin: g.qmin !== undefined ? g.qmin : null, qmax: g.qmax !== undefined ? g.qmax : null, on: g.status === undefined ? true : !!g.status,
      off: g.off, cat: g.cat, cats: g.cats, sk: g.sk, mva: g.mva, pmax: g.pmax, pmin: g.pmin, cost: g.cost, xdpp: g.xdpp, h: g.h, xdp: g.xdp, damp: g.damp, rx: g.rx, x0x: g.x0x, grounded: g.grounded, xn: g.xn, cosphi: g.cosphi, motor: g.motor, im: g.im, kw: g.kw, eff: g.eff, lrc: g.lrc, xr: g.xr, slip: g.slip,
    });
  });
  const branches = d.branches.map(br => {
    const k = unit === 'ohm' ? 1 / zb : 1;
    const o = {
      from: idx[br.from], to: idx[br.to], r: br.r * k, x: br.x * k, b: (br.b || 0) / k,
      tap: br.tap || 1, shift: br.shift || 0, on: br.status === undefined ? true : !!br.status, rate: br.rate || 0,
    };
    if (br.kind) o.kind = br.kind;
    if (br.len) o.len = br.len;
    if (br.via) o.via = br.via;
    if (br.lab) o.lab = br.lab;
    if (br.mva) o.mva = br.mva;
    if (br.r0 !== undefined) { o.r0 = br.r0 * k; o.x0 = br.x0 * k; }
    if (br.group) o.group = br.group;
    if (br.prot) o.prot = br.prot;
    if (br.lam) o.lam = br.lam;
    if (br.rep) o.rep = br.rep;
    return o;
  });
  const m = { name: d.name || '', source: d.source || '', baseMVA, baseKV: d.base_kv || 1, vmin: d.vmin || 0.95, vmax: d.vmax || 1.05, buses, branches, gens, loads, shunts };
  return flatten(m);
}

// Sum the generator, load and shunt elements into the bus fields the solver reads. Pure: returns a new model.
// Load models: a load has p, q (MW, Mvar at 1 pu voltage) and fractions cp, ci, cz (constant power, current, impedance; default 1, 0, 0).
// Constant power goes to the bus injection, constant impedance becomes a shunt, constant current is p*V, q*V (V = bus voltage in vm).
export const GEN_CATS = ['Design', 'Normal', 'Shutdown', 'Emergency', 'Standby', 'Startup'];
export const LOAD_CATS = ['Design', 'Normal', 'Brake', 'Winter Load', 'Summer Load', 'FL Reject', 'Emergency', 'Shutdown', 'Accident', 'Backup'];
export const loadPct = l => (l.pct === undefined ? 1 : l.pct / 100);
export const loadShares = l => ({ cp: l.cp === undefined ? 1 : l.cp, ci: l.ci || 0, cz: l.cz || 0 });
export function flatten(m, vm = null) {
  if (!m.gens) return m;
  const buses = m.buses.map(b => Object.assign({}, b, { pd: 0, qd: 0, gs: 0, bs: 0, pg: 0, qg: 0, qmin: null, qmax: null, genOn: true }));
  (m.loads || []).forEach(l => {
    if (!l.on || !buses[l.bus]) return;
    const { cp, ci, cz } = loadShares(l), v = vm ? vm[l.bus] : 1, b = buses[l.bus];
    const k = loadPct(l);
    b.pd += l.p * k * (cp + ci * v); b.qd += l.q * k * (cp + ci * v);
    if (cz) { b.gs += l.p * k * cz; b.bs -= l.q * k * cz; }
  });
  (m.shunts || []).forEach(h => { if (h.on && buses[h.bus]) { buses[h.bus].gs += h.g; buses[h.bus].bs += h.b; } });
  const per = buses.map(() => []);
  m.gens.forEach(g => { if (g.on && buses[g.bus]) per[g.bus].push(g); });
  buses.forEach((b, i) => {
    const gl = per[i];
    const slack = gl.find(g => g.mode === 'slack'), pvs = gl.filter(g => g.mode === 'pv'), pqs = gl.filter(g => g.mode === 'pq');
    b.pg = gl.reduce((a, g) => a + g.p, 0);
    b.qg = pqs.reduce((a, g) => a + g.q, 0);
    if (slack) { b.type = 'swing'; b.vm = slack.v; b.va = slack.angle || 0; }
    else if (pvs.length) { b.type = 'pv'; b.vm = pvs[0].v; }
    else b.type = 'pq';
    if (b.type === 'pv' && pvs.every(g => Number.isFinite(g.qmin) && Number.isFinite(g.qmax))) {
      b.qmin = pvs.reduce((a, g) => a + g.qmin, 0) + b.qg; b.qmax = pvs.reduce((a, g) => a + g.qmax, 0) + b.qg;
    }
  });
  return Object.assign({}, m, { buses });
}

export function modelToCase(m0) {
  const m = flatten(m0);
  const buses = m.buses.map(b => {
    const o = { id: b.id, name: b.name, type: b.type, pd: b.pd, qd: b.qd, gs: b.gs, bs: b.bs, vm: b.vm, va: b.va };
    if (b.x !== undefined) { o.x = Math.round(b.x * 10) / 10; o.y = Math.round(b.y * 10) / 10; }
    if (b.lab) o.lab = b.lab;
    if (b.kv) o.kv = b.kv;
    if (b.cust) o.cust = b.cust;
    return o;
  });
  const id = i => m.buses[i].id;
  const gens = (m0.gens || []).map(g => {
    const o = { bus: id(g.bus), name: g.name, mode: g.mode, pg: g.p, qg: g.q, vg: g.v, angle: g.angle, status: g.on ? 1 : 0 };
    if (Number.isFinite(g.qmax)) { o.qmax = g.qmax; o.qmin = g.qmin; }
    ['sk', 'mva', 'pmax', 'pmin', 'cost', 'xdpp', 'h', 'xdp', 'damp', 'rx', 'x0x', 'grounded', 'xn', 'cosphi', 'motor', 'im', 'kw', 'eff', 'lrc', 'xr', 'slip', 'off', 'cat', 'cats'].forEach(k => { if (g[k] !== undefined) o[k] = g[k]; });
    return o;
  });
  const loads = (m0.loads || []).map(l => ({ bus: id(l.bus), name: l.name, off: l.off, p: l.p, q: l.q, status: l.on ? 1 : 0, cp: loadShares(l).cp, ci: loadShares(l).ci, cz: loadShares(l).cz, pct: l.pct, cat: l.cat, cats: l.cats, pa: l.pa, pb: l.pb, pc: l.pc, qa: l.qa, qb: l.qb, qc: l.qc }));
  const shunts = (m0.shunts || []).map(h => ({ bus: id(h.bus), name: h.name, g: h.g, b: h.b, off: h.off, status: h.on ? 1 : 0 }));
  const branches = m.branches.map(br => {
    const o = { from: id(br.from), to: id(br.to), r: br.r, x: br.x, b: br.b, tap: br.tap, shift: br.shift, rate: br.rate, status: br.on ? 1 : 0 };
    if (br.kind) o.kind = br.kind;
    if (br.len) o.len = br.len;
    if (br.via) o.via = br.via;
    if (br.lab) o.lab = br.lab;
    if (br.mva) o.mva = br.mva;
    if (br.r0 !== undefined) { o.r0 = br.r0; o.x0 = br.x0; }
    if (br.group) o.group = br.group;
    if (br.prot) o.prot = br.prot;
    if (br.lam) o.lam = br.lam;
    if (br.rep) o.rep = br.rep;
    return o;
  });
  return { name: m.name, source: m.source || '', base_mva: m.baseMVA, base_kv: m.baseKV || 1, unit: 'pu', vmin: m.vmin, vmax: m.vmax, buses, branches, gens, loads, shunts };
}

// Minimal MATPOWER .m reader (bus, gen, branch matrices, baseMVA)
export function parseMatpower(text, name = 'MATPOWER case') {
  const mat = n => {
    const m = text.match(new RegExp('mpc\\.' + n + '\\s*=\\s*\\[([\\s\\S]*?)\\];'));
    if (!m) throw new Error('missing mpc.' + n);
    return m[1].split(';').map(l => l.split('%')[0].trim()).filter(l => l).map(l => l.split(/[\s,]+/).map(Number));
  };
  const bm = text.match(/mpc\.baseMVA\s*=\s*([\d.]+)/);
  const kinds = { 1: 'pq', 2: 'pv', 3: 'swing' };
  const buses = mat('bus').map(r => ({ id: r[0], type: kinds[r[1]], pd: r[2], qd: r[3], gs: r[4], bs: r[5], vm: r[7], va: r[8] }));
  const gens = mat('gen').filter(r => r[7] > 0).map(r => ({ bus: r[0], pg: r[1], qg: r[2], qmax: r[3], qmin: r[4], vg: r[5] }));
  const branches = mat('branch').map(r => ({ from: r[0], to: r[1], r: r[2], x: r[3], b: r[4], rate: r[5], tap: r[8] || 1, shift: r[9], status: r[10] }));
  const m = modelFromCase({ name, base_mva: bm ? +bm[1] : 100, unit: 'pu', buses, gens, branches });
  return m;
}

// ---------- linear algebra (dense, small networks) ----------
export function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((r, i) => Float64Array.from([...r, b[i]]));
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let k = i + 1; k < n; k++) if (Math.abs(M[k][i]) > Math.abs(M[p][i])) p = k;
    if (Math.abs(M[p][i]) < 1e-14) throw new Error('singular matrix');
    [M[i], M[p]] = [M[p], M[i]];
    for (let k = i + 1; k < n; k++) {
      const f = M[k][i] / M[i][i];
      if (f !== 0) for (let j = i; j <= n; j++) M[k][j] -= f * M[i][j];
    }
  }
  const x = new Float64Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let s = M[i][n];
    for (let j = i + 1; j < n; j++) s -= M[i][j] * x[j];
    x[i] = s / M[i][i];
  }
  return x;
}

export function invert(A) {
  const n = A.length;
  const cols = [];
  for (let j = 0; j < n; j++) {
    const e = new Float64Array(n); e[j] = 1;
    cols.push(solveLinear(A, e));
  }
  return A.map((_, i) => Float64Array.from(cols.map(c => c[i])));
}

// ---------- admittances ----------
function branchY(br) {
  // returns complex [re,im] for yff, yft, ytf, ytt (MATPOWER pi model with tap and phase shift)
  const den = br.r * br.r + br.x * br.x;
  const ys = [br.r / den, -br.x / den];
  const t = br.tap || 1, a = (br.shift || 0) * Math.PI / 180;
  const tr = t * Math.cos(a), ti = t * Math.sin(a);
  const ytt = [ys[0], ys[1] + br.b / 2];
  const yff = [ytt[0] / (t * t), ytt[1] / (t * t)];
  // yft = -ys / conj(tap), ytf = -ys / tap
  const cdiv = (z, w) => { const d = w[0] * w[0] + w[1] * w[1]; return [(z[0] * w[0] + z[1] * w[1]) / d, (z[1] * w[0] - z[0] * w[1]) / d]; };
  const yft = cdiv([-ys[0], -ys[1]], [tr, -ti]);
  const ytf = cdiv([-ys[0], -ys[1]], [tr, ti]);
  return { yff, yft, ytf, ytt };
}

export function buildYbus(m, variant = 'full') {
  const n = m.buses.length;
  const G = Array.from({ length: n }, () => new Float64Array(n));
  const B = Array.from({ length: n }, () => new Float64Array(n));
  for (const br of m.branches) {
    if (!br.on) continue;
    const i = br.from, j = br.to;
    let y;
    if (variant === 'xb') {
      const ys = [0, -1 / br.x];
      y = { yff: ys, ytt: ys, yft: [0, 1 / br.x], ytf: [0, 1 / br.x] };
    } else y = branchY(br);
    G[i][i] += y.yff[0]; B[i][i] += y.yff[1];
    G[j][j] += y.ytt[0]; B[j][j] += y.ytt[1];
    G[i][j] += y.yft[0]; B[i][j] += y.yft[1];
    G[j][i] += y.ytf[0]; B[j][i] += y.ytf[1];
  }
  if (variant !== 'xb') m.buses.forEach((b, i) => { G[i][i] += b.gs / m.baseMVA; B[i][i] += b.bs / m.baseMVA; });
  return { G, B };
}

export function islands(m) {
  const n = m.buses.length, adj = Array.from({ length: n }, () => []);
  m.branches.forEach(br => { if (br.on) { adj[br.from].push(br.to); adj[br.to].push(br.from); } });
  const seen = new Array(n).fill(false), groups = [];
  for (let s = 0; s < n; s++) {
    if (seen[s]) continue;
    const st = [s], comp = []; seen[s] = true;
    while (st.length) { const u = st.pop(); comp.push(u); adj[u].forEach(w => { if (!seen[w]) { seen[w] = true; st.push(w); } }); }
    groups.push(comp.sort((a, b) => a - b));
  }
  return groups;
}

export function validate(m) {
  const sw = m.buses.filter(b => b.type === 'swing').length;
  if (sw !== 1) throw new Error(sw === 0 ? 'no_swing' : 'many_swing');
  if (m.buses.length < 2) throw new Error('too_small');
  if (islands(m).length > 1) throw new Error('islands');
  for (const br of m.branches) if (br.on && br.r === 0 && br.x === 0) throw new Error('zero_impedance');
}

// ---------- power flow ----------
function injections(G, B, vm, va) {
  const n = vm.length, P = new Float64Array(n), Q = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    let p = 0, q = 0;
    for (let k = 0; k < n; k++) {
      const g = G[i][k], b = B[i][k];
      if (g === 0 && b === 0) continue;
      const t = va[i] - va[k], c = Math.cos(t), s = Math.sin(t);
      p += vm[k] * (g * c + b * s);
      q += vm[k] * (g * s - b * c);
    }
    P[i] = vm[i] * p; Q[i] = vm[i] * q;
  }
  return { P, Q };
}

export function jacobian(G, B, vm, va, P, Q, pvpq, pq) {
  const rows = pvpq.length + pq.length, J = Array.from({ length: rows }, () => new Float64Array(rows));
  const el = (i, k, kind) => {
    const t = va[i] - va[k], g = G[i][k], b = B[i][k], c = Math.cos(t), s = Math.sin(t);
    if (i === k) {
      switch (kind) {
        case 'H': return -Q[i] - B[i][i] * vm[i] * vm[i];
        case 'N': return P[i] / vm[i] + G[i][i] * vm[i];
        case 'M': return P[i] - G[i][i] * vm[i] * vm[i];
        default: return Q[i] / vm[i] - B[i][i] * vm[i];
      }
    }
    switch (kind) {
      case 'H': return vm[i] * vm[k] * (g * s - b * c);
      case 'N': return vm[i] * (g * c + b * s);
      case 'M': return -vm[i] * vm[k] * (g * c + b * s);
      default: return vm[i] * (g * s - b * c);
    }
  };
  pvpq.forEach((i, r) => {
    pvpq.forEach((k, c) => { J[r][c] = el(i, k, 'H'); });
    pq.forEach((k, c) => { J[r][pvpq.length + c] = el(i, k, 'N'); });
  });
  pq.forEach((i, r) => {
    pvpq.forEach((k, c) => { J[pvpq.length + r][c] = el(i, k, 'M'); });
    pq.forEach((k, c) => { J[pvpq.length + r][pvpq.length + c] = el(i, k, 'L'); });
  });
  return J;
}

function solveOnce(m, kinds, qFixed, o) {
  const n = m.buses.length, { G, B } = buildYbus(m);
  const pv = [], pq = [];
  kinds.forEach((k, i) => { if (k === 'pv') pv.push(i); else if (k === 'pq') pq.push(i); });
  const pvpq = pv.concat(pq);
  const vm = Float64Array.from(m.buses.map(b => b.vm)), va = Float64Array.from(m.buses.map(b => b.va * Math.PI / 180));
  if (o.flat) { pq.forEach(i => { vm[i] = 1; }); pvpq.forEach(i => { va[i] = 0; }); }
  {
    // carry the phase shift of the branches from the swing bus, so a phase-shifting transformer
    // (or a vector group such as Dyn11) does not start the Newton 150 deg away from its solution
    const sw0 = kinds.indexOf('swing');
    if (sw0 >= 0 && m.branches.some(b => b.on && b.shift)) {
      const phi = new Array(n).fill(null); phi[sw0] = 0; const q = [sw0];
      while (q.length) {
        const i = q.shift();
        m.branches.forEach(b => {
          if (!b.on) return;
          const j = b.from === i ? b.to : (b.to === i ? b.from : -1);
          if (j < 0 || phi[j] !== null) return;
          const d = b.shift || 0;
          phi[j] = phi[i] + (b.from === i ? -d : d);
          q.push(j);
        });
      }
      phi.forEach((p, i) => { if (p) va[i] = va[sw0] + p * Math.PI / 180; });
    }
  }
  const base = m.baseMVA;
  const pSpec = m.buses.map(b => ((b.genOn ? b.pg : 0) - b.pd) / base);
  const qSpec = m.buses.map((b, i) => (((b.genOn ? b.qg : 0) - b.qd) / base));
  Object.keys(qFixed).forEach(i => { qSpec[i] = (qFixed[i] - m.buses[i].qd) / base; });
  const history = [], trace = [];
  const mismatch = (vm_, va_) => {
    const { P, Q } = injections(G, B, vm_, va_);
    const dp = pvpq.map(i => pSpec[i] - P[i]), dq = pq.map(i => qSpec[i] - Q[i]);
    return { dp, dq, P, Q, vec: dp.concat(dq) };
  };
  const maxabs = v => v.reduce((a, x) => Math.max(a, Math.abs(x)), 0);
  let converged = false, it = 0;
  const extra = {};
  const method = o.method;
  if (method === 'newton') {
    for (it = 0; it <= o.maxIter; it++) {
      const mm = mismatch(vm, va), err = maxabs(mm.vec);
      history.push(err);
      const step = { iter: it, vm: Array.from(vm), va: Array.from(va), dp: mm.dp, dq: mm.dq, err };
      trace.push(step);
      if (err < o.tol) { converged = true; break; }
      if (it === o.maxIter) break;
      const J = jacobian(G, B, vm, va, mm.P, mm.Q, pvpq, pq);
      step.J = J;
      let dx;
      try { dx = solveLinear(J, mm.vec); } catch (e) { throw new Error('singular_jacobian'); }
      step.dx = Array.from(dx);
      pvpq.forEach((i, c) => { va[i] += dx[c]; });
      pq.forEach((i, c) => { vm[i] += dx[pvpq.length + c]; });
    }
    trace.forEach(s => { s.pvpq = pvpq; s.pq = pq; });
  } else if (method === 'fast_decoupled') {
    const xb = buildYbus(m, 'xb');
    const bp = pvpq.map(i => Float64Array.from(pvpq.map(k => -xb.B[i][k])));
    const bpp = pq.map(i => Float64Array.from(pq.map(k => -B[i][k])));
    let bpI, bppI;
    try { bpI = invert(bp); bppI = pq.length ? invert(bpp) : []; } catch (e) { throw new Error('singular_jacobian'); }
    const mulv = (M, v) => M.map(r => r.reduce((s, x, j) => s + x * v[j], 0));
    for (it = 0; it <= o.maxIter; it++) {
      const mm = mismatch(vm, va), err = maxabs(mm.vec);
      history.push(err);
      trace.push({ iter: it, vm: Array.from(vm), va: Array.from(va), err });
      if (err < o.tol) { converged = true; break; }
      if (it === o.maxIter) break;
      const dth = mulv(bpI, mm.dp.map((x, c) => x / vm[pvpq[c]]));
      pvpq.forEach((i, c) => { va[i] += dth[c]; });
      const m2 = mismatch(vm, va);
      let dv = [];
      if (pq.length) { dv = mulv(bppI, m2.dq.map((x, c) => x / vm[pq[c]])); pq.forEach((i, c) => { vm[i] += dv[c]; }); }
      const stp = trace[trace.length - 1];
      stp.dth = Array.from(dth); stp.dv = Array.from(dv); stp.dq2 = m2.dq;
      if (!vm.every(Number.isFinite)) throw new Error('diverged');
    }
    trace.forEach(st => { st.pvpq = pvpq; st.pq = pq; });
    extra.bp = bp.map(r => Array.from(r)); extra.bpp = bpp.map(r => Array.from(r));
  } else if (method === 'gauss_seidel') {
    const vr = Float64Array.from(vm, (v, i) => v * Math.cos(va[i])), vi = Float64Array.from(vm, (v, i) => v * Math.sin(va[i]));
    const cur = () => { const a = Float64Array.from(vr, (x, i) => Math.hypot(x, vi[i])); const t = Float64Array.from(vr, (x, i) => Math.atan2(vi[i], x)); return [a, t]; };
    for (it = 0; it <= o.maxIter; it++) {
      const [a, t] = cur();
      const mm = mismatch(a, t), err = maxabs(mm.vec);
      history.push(err);
      if (it < 60 || it % 10 === 0 || err < o.tol) trace.push({ iter: it, vm: Array.from(a), va: Array.from(t), err, pvpq, pq });
      if (err < o.tol) { converged = true; break; }
      if (it === o.maxIter) break;
      for (const i of pvpq) {
        let sr = 0, si = 0;  // sum over k != i of Y_ik V_k
        let tr = 0, ti = 0;  // full sum including k = i
        for (let k = 0; k < n; k++) {
          const g = G[i][k], b = B[i][k];
          if (g === 0 && b === 0) continue;
          const pr = g * vr[k] - b * vi[k], pi = g * vi[k] + b * vr[k];
          tr += pr; ti += pi;
          if (k !== i) { sr += pr; si += pi; }
        }
        let sRe = pSpec[i], sIm = qSpec[i];
        if (kinds[i] === 'pv') sIm = -(vr[i] * ti - vi[i] * tr);   // Q = -Im(conj(V) * (YV))
        // V_new = (conj(S)/conj(V) - sigma) / Yii
        const d = vr[i] * vr[i] + vi[i] * vi[i];
        // conj(S)/conj(V) = (sRe - j sIm) / (vr - j vi) = (sRe - j sIm)(vr + j vi)/d
        const ar = (sRe * vr[i] + sIm * vi[i]) / d - sr, ai = (sRe * vi[i] - sIm * vr[i]) / d - si;
        const g = G[i][i], b = B[i][i], yd = g * g + b * b;
        let nr = (ar * g + ai * b) / yd, ni = (ai * g - ar * b) / yd;
        if (kinds[i] === 'pv') { const mag = Math.hypot(nr, ni); nr = vm[i] * nr / mag; ni = vm[i] * ni / mag; }
        vr[i] = nr; vi[i] = ni;
      }
      if (!vr.every(Number.isFinite)) throw new Error('diverged');
    }
    const [a, t] = cur();
    vm.set(a); va.set(t);
  } else throw new Error('unknown method');
  if (!converged) throw new Error('no_convergence:' + history[history.length - 1].toExponential(2));

  const { P, Q } = injections(G, B, vm, va);
  const pGen = Array.from(P, (p, i) => p * base + m.buses[i].pd);
  const qGen = Array.from(Q, (q, i) => q * base + m.buses[i].qd);
  return { extra, vm: Array.from(vm), va: Array.from(va, a => a * 180 / Math.PI), pInj: Array.from(P, p => p * base), qInj: Array.from(Q, q => q * base), pGen, qGen, iterations: it, history, trace, method };
}

export function branchFlows(m, vm, vaDeg) {
  const base = m.baseMVA;
  return m.branches.map(br => {
    if (!br.on) return { pf: 0, qf: 0, pt: 0, qt: 0, s: 0, loss: 0, qloss: 0 };
    const y = branchY(br), i = br.from, j = br.to;
    const vi = [vm[i] * Math.cos(vaDeg[i] * Math.PI / 180), vm[i] * Math.sin(vaDeg[i] * Math.PI / 180)];
    const vj = [vm[j] * Math.cos(vaDeg[j] * Math.PI / 180), vm[j] * Math.sin(vaDeg[j] * Math.PI / 180)];
    const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
    const cur = (a, b, c, d) => { const x = mul(a, b), z = mul(c, d); return [x[0] + z[0], x[1] + z[1]]; };
    const If = cur(y.yff, vi, y.yft, vj), It = cur(y.ytf, vi, y.ytt, vj);
    const sf = mul(vi, [If[0], -If[1]]), st = mul(vj, [It[0], -It[1]]);
    const pf = sf[0] * base, qf = sf[1] * base, pt = st[0] * base, qt = st[1] * base;
    return { pf, qf, pt, qt, s: Math.max(Math.hypot(pf, qf), Math.hypot(pt, qt)), loss: pf + pt, qloss: qf + qt };
  });
}

export function solve(m0, opts = {}) {
  const hasI = (m0.loads || []).some(l => l.on && loadShares(l).ci > 0);
  let m = flatten(m0), res = solveFlat(m, opts);
  if (hasI) { // constant-current loads depend on the voltage: repeat with the new voltages until they stop moving
    for (let k = 0; k < 50; k++) {
      const m2 = flatten(m0, res.vm), r2 = solveFlat(m2, opts);
      const d = r2.vm.reduce((a, v, i) => Math.max(a, Math.abs(v - res.vm[i])), 0);
      m = m2; res = r2;
      if (d < 1e-10) break;
    }
  }
  res.model = m;
  res.loadP = res.vm.map(() => 0); res.loadQ = res.vm.map(() => 0);
  (m0.loads || []).forEach(l => { if (!l.on) return; const { cp, ci, cz } = loadShares(l), v = res.vm[l.bus], k = cp + ci * v + cz * v * v; const pc = loadPct(l); res.loadP[l.bus] += l.p * pc * k; res.loadQ[l.bus] += l.q * pc * k; });
  if (m0.loads) res.totalLoad = m0.loads.reduce((a, l) => { if (!l.on) return a; const { cp, ci, cz } = loadShares(l), v = res.vm[l.bus]; return a + l.p * loadPct(l) * (cp + ci * v + cz * v * v); }, 0);
  return res;
}

function solveFlat(m, opts = {}) {
  const o = Object.assign({ method: 'newton', tol: 1e-8, flat: defaults.flat, qLimits: false, maxOuter: 20 }, opts);
  if (o.maxIter === undefined) o.maxIter = { newton: 30, fast_decoupled: 100, gauss_seidel: 20000 }[o.method];
  validate(m);
  const kinds = m.buses.map(b => (b.type === 'swing' ? 'swing' : (b.type === 'pv' && b.genOn ? 'pv' : 'pq')));
  const qFixed = {}, limited = {};
  let res = solveOnce(m, kinds, qFixed, o);
  if (o.qLimits) {
    let settled = false;
    for (let k = 0; k < o.maxOuter && !settled; k++) {
      let changed = false;
      m.buses.forEach((b, i) => {
        if (kinds[i] !== 'pv') return;
        const q = res.qGen[i];
        if (b.qmax !== null && b.qmax !== undefined && q > b.qmax + 1e-9) { kinds[i] = 'pq'; qFixed[i] = b.qmax; limited[i] = 'Qmax'; changed = true; }
        else if (b.qmin !== null && b.qmin !== undefined && q < b.qmin - 1e-9) { kinds[i] = 'pq'; qFixed[i] = b.qmin; limited[i] = 'Qmin'; changed = true; }
      });
      if (!changed) settled = true; else res = solveOnce(m, kinds, qFixed, o);
    }
    if (!settled) throw new Error('no_convergence:q_limits');
  }
  res.qLimited = limited;
  res.flows = branchFlows(m, res.vm, res.va);
  res.totalLoss = res.flows.reduce((s, f) => s + f.loss, 0);
  res.totalLossQ = res.flows.reduce((s, f) => s + f.qloss, 0);
  res.totalLoad = m.buses.reduce((s, b) => s + b.pd, 0);
  return res;
}

// ---------- studies ----------
export function nMinus1(m0, { vmin = m0.vmin || 0.95, vmax = m0.vmax || 1.05, method = 'newton', generators = true, qLimits = false } = {}) {
  const m = flatten(m0);
  const out = [];
  const cases = [];
  // buses that already violate the limits in the intact network are not counted again in each outage
  const pre = new Set();
  try {
    const r0 = solve(m, { method, qLimits });
    m.buses.forEach((b, i) => { const reg = b.type === 'swing' || (b.type === 'pv' && b.genOn && !(i in r0.qLimited)); if (!reg && (r0.vm[i] < vmin || r0.vm[i] > vmax)) pre.add(i); });
  } catch (e) { /* base case without solution: nothing to exclude */ }
  m.branches.forEach((br, k) => { if (br.on) cases.push(['line', k]); });
  if (generators) (m0.gens || []).map((g, k) => [g, k]).sort((a, b) => a[0].bus - b[0].bus || a[1] - b[1]).forEach(([g, k]) => { if (g.on && g.mode === 'pv' && g.p > 0) cases.push(['generator', k]); });
  for (const [kind, idx] of cases) {
    const m2 = cloneModel(m0);
    let name;
    if (kind === 'line') { m2.branches[idx].on = false; name = m.buses[m.branches[idx].from].name + '-' + m.buses[m.branches[idx].to].name; }
    else { m2.gens[idx].on = false; name = m0.gens[idx].name + ' (' + m.buses[m0.gens[idx].bus].name + ')'; }
    const c = { kind, index: idx, element: name, status: 'ok', violations: [], overloads: [], vmin: null, vminBus: null, loss: null };
    if (islands(flatten(m2)).length > 1) { c.status = 'islanded'; out.push(c); continue; }
    let r;
    try { r = solve(m2, { method, qLimits }); } catch (e) { c.status = 'no_convergence'; out.push(c); continue; }
    c.loss = r.totalLoss;
    let lo = 0;
    r.vm.forEach((v, i) => { if (v < r.vm[lo]) lo = i; });
    c.vmin = r.vm[lo]; c.vminBus = m.buses[lo].name;
    m.buses.forEach((b, i) => {
      const regulated = b.type === 'swing' || (b.type === 'pv' && b.genOn && !(i in r.qLimited));
      if (regulated || pre.has(i)) return;
      if (r.vm[i] < vmin || r.vm[i] > vmax) c.violations.push({ bus: b.name, v: r.vm[i] });
    });
    m2.branches.forEach((br, k) => { if (br.on && br.rate > 0 && r.flows[k].s > br.rate) c.overloads.push({ line: m.buses[br.from].name + '-' + m.buses[br.to].name, pct: 100 * r.flows[k].s / br.rate }); });
    if (c.violations.length || c.overloads.length) c.status = 'violations';
    out.push(c);
  }
  return out;
}

// Multiply every load (and, optionally, the active power of every PV generator) by lam, in place.
export function scaleModel(m, lam, scaleGeneration = true) {
  if (m.gens) {
    m.loads.forEach(l => { l.p *= lam; l.q *= lam; });
    if (scaleGeneration) m.gens.forEach(g => { if (g.mode === 'pv') g.p *= lam; });
  } else m.buses.forEach(b => { b.pd *= lam; b.qd *= lam; if (scaleGeneration && b.type === 'pv') b.pg *= lam; });
  return m;
}

export function loadingMargin(m, { method = 'newton', step = 0.05, tolLambda = 1e-3, maxLambda = 20, scaleGeneration = true } = {}) {
  const run = lam => {
    const m2 = cloneModel(m);
    scaleModel(m2, lam, scaleGeneration);
    try { return solve(m2, { method }); } catch (e) { return null; }
  };
  const pts = [];
  const rec = (lam, r) => pts.push({ lambda: lam, vm: r.vm, loss: r.totalLoss });
  const r0 = run(1);
  if (!r0) throw new Error('no_convergence:base');
  rec(1, r0);
  let lam = 1, lastOk = 1;
  while (lam < maxLambda) {
    lam += step;
    const r = run(lam);
    if (!r) break;
    lastOk = lam; rec(lam, r);
  }
  let lo = lastOk, hi = lam;
  while (hi - lo > tolLambda && hi < maxLambda) {
    const mid = (lo + hi) / 2, r = run(mid);
    if (!r) hi = mid; else { lo = mid; rec(mid, r); }
  }
  pts.sort((a, b) => a.lambda - b.lambda);
  return { points: pts, maxLambda: lo, baseLoad: flatten(m).buses.reduce((s, b) => s + b.pd, 0) };
}
