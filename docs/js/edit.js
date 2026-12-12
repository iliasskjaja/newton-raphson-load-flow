// Network editing operations on the element model (see loadflow.js). All of them change the model in place.
// A selection item is {type:'bus'|'gen'|'load'|'sh'|'br', i:index}.

const LIST = { gen: 'gens', load: 'loads', sh: 'shunts', br: 'branches', bus: 'buses' };
export const keyOf = it => it.type + ':' + it.i;

export function blankModel(name = '') {
  return {
    name, source: '', baseMVA: 100, vmin: 0.95, vmax: 1.05,
    buses: [{ id: 1, name: '1', type: 'swing', vm: 1, va: 0, pd: 0, qd: 0, gs: 0, bs: 0, pg: 0, qg: 0, qmin: null, qmax: null, genOn: true, x: 300, y: 300 }],
    branches: [], loads: [], shunts: [],
    gens: [{ bus: 0, name: 'G1', mode: 'slack', p: 0, q: 0, v: 1, angle: 0, qmin: null, qmax: null, on: true }],
  };
}

function uniqueName(prefix, list) {
  let n = list.length + 1;
  const used = new Set(list.map(e => String(e.name)));
  while (used.has(prefix + n)) n++;
  return prefix + n;
}
const deep = o => JSON.parse(JSON.stringify(o));
const nextBusId = m => Math.max(0, ...m.buses.map(b => +b.id || 0)) + 1;

export function addBus(m, x, y) {
  const id = nextBusId(m);
  m.buses.push({ id, name: String(id), type: 'pq', vm: 1, va: 0, pd: 0, qd: 0, gs: 0, bs: 0, pg: 0, qg: 0, qmin: null, qmax: null, genOn: true, x: Math.round(x), y: Math.round(y), kv: m.baseKV });
  return { type: 'bus', i: m.buses.length - 1 };
}
export function addGen(m, bus) {
  const hasSlack = m.gens.some(g => g.mode === 'slack');
  m.gens.push({ bus, name: uniqueName('G', m.gens), mode: hasSlack ? 'pv' : 'slack', p: hasSlack ? 10 : 0, q: 0, v: 1, angle: 0, qmin: hasSlack ? -50 : null, qmax: hasSlack ? 50 : null, on: true });
  return { type: 'gen', i: m.gens.length - 1 };
}
export function addLoad(m, bus) {
  m.loads.push({ bus, name: uniqueName('L', m.loads), p: 10, q: 5, on: true, cp: 1, ci: 0, cz: 0 });
  return { type: 'load', i: m.loads.length - 1 };
}
export function addShunt(m, bus) {
  m.shunts.push({ bus, name: uniqueName('Sh', m.shunts), g: 0, b: 10, on: true });
  return { type: 'sh', i: m.shunts.length - 1 };
}
export function addBranch(m, from, to, kind = 'line') {
  if (from === to) return null;
  const trafo = kind === 'trafo';
  m.branches.push({ from, to, r: trafo ? 0.005 : 0.01, x: trafo ? 0.08 : 0.1, b: 0, tap: 1, shift: 0, on: true, rate: 0, kind: trafo ? 'trafo' : undefined });
  if (!trafo) delete m.branches[m.branches.length - 1].kind;
  return { type: 'br', i: m.branches.length - 1 };
}

export function deleteItems(m, items) {
  const sel = {}; Object.keys(LIST).forEach(k => { sel[k] = new Set(items.filter(it => it.type === k).map(it => it.i)); });
  const bdel = sel.bus;
  const remap = []; let n = 0;
  m.buses.forEach((_, i) => { remap[i] = bdel.has(i) ? -1 : n++; });
  m.buses = m.buses.filter((_, i) => !bdel.has(i));
  const keep = (arr, set, ends) => arr.filter((e, i) => !set.has(i) && ends(e).every(b => remap[b] >= 0));
  m.gens = keep(m.gens, sel.gen, e => [e.bus]); m.loads = keep(m.loads, sel.load, e => [e.bus]); m.shunts = keep(m.shunts, sel.sh, e => [e.bus]);
  m.branches = keep(m.branches, sel.br, e => [e.from, e.to]);
  m.gens.forEach(e => { e.bus = remap[e.bus]; }); m.loads.forEach(e => { e.bus = remap[e.bus]; }); m.shunts.forEach(e => { e.bus = remap[e.bus]; });
  m.branches.forEach(e => { e.from = remap[e.from]; e.to = remap[e.to]; });
}

// Copy the selection. Buses are copied with their generators, loads and shunts and the lines between copied buses;
// loose elements are copied onto the same bus; a loose line is doubled. Returns the new selection.
export function duplicateItems(m, items, dx = 45, dy = 45) {
  const out = [];
  const busSel = new Set(items.filter(it => it.type === 'bus').map(it => it.i));
  const map = {};
  [...busSel].sort((a, b) => a - b).forEach(i => {
    const b = m.buses[i], id = nextBusId(m);
    const nb = Object.assign({}, deep(b), { id, name: String(b.name) === String(b.id) ? String(id) : b.name + ' copy', x: Math.min(980, b.x + dx), y: Math.min(600, b.y + dy) });
    m.buses.push(nb); map[i] = m.buses.length - 1; out.push({ type: 'bus', i: map[i] });
  });
  const copyEl = (list, type, it) => {
    const e = m[list][it.i]; if (!e) return;
    const c = Object.assign({}, deep(e), { name: uniqueName(String(e.name).replace(/\d+$/, '') || type, m[list]) });
    if (c.mode === 'slack') c.mode = 'pv';
    return c;
  };
  [['gens', 'gen'], ['loads', 'load'], ['shunts', 'sh']].forEach(([list, type]) => {
    const src = m[list].map((e, i) => [e, i]);
    src.forEach(([e, i]) => {
      const wholeBus = busSel.has(e.bus), picked = items.some(it => it.type === type && it.i === i);
      if (wholeBus) { const c = copyEl(list, type, { i }); c.bus = map[e.bus]; m[list].push(c); out.push({ type, i: m[list].length - 1 }); }
      else if (picked) { const c = copyEl(list, type, { i }); m[list].push(c); out.push({ type, i: m[list].length - 1 }); }
    });
  });
  const brs = m.branches.map((b, i) => [b, i]);
  brs.forEach(([b, i]) => {
    const picked = items.some(it => it.type === 'br' && it.i === i);
    if (busSel.has(b.from) && busSel.has(b.to)) { m.branches.push(Object.assign({}, deep(b), { from: map[b.from], to: map[b.to] })); out.push({ type: 'br', i: m.branches.length - 1 }); }
    else if (picked && !busSel.has(b.from) && !busSel.has(b.to)) { m.branches.push(deep(b)); out.push({ type: 'br', i: m.branches.length - 1 }); }
  });
  return out;
}

// Which items does the rectangle (x0,y0)-(x1,y1) contain? Buses by position; elements follow their bus.
export function itemsInRect(m, x0, y0, x1, y1) {
  const lo = (a, b) => Math.min(a, b), hi = (a, b) => Math.max(a, b);
  const inside = new Set();
  m.buses.forEach((b, i) => { if (b.x >= lo(x0, x1) && b.x <= hi(x0, x1) && b.y >= lo(y0, y1) && b.y <= hi(y0, y1)) inside.add(i); });
  const out = [...inside].map(i => ({ type: 'bus', i }));
  m.branches.forEach((b, i) => { if (inside.has(b.from) && inside.has(b.to)) out.push({ type: 'br', i }); });
  return out;
}

// ETAP-style categories. A load category sets % loading; a generator category stores its own
// %V, angle, MW and Mvar limits and loads them into the generator when selected.
export function setLoadCategory(l, name) {
  if (!l.cats) l.cats = {};
  l.cat = name;
  l.pct = l.cats[name] !== undefined ? l.cats[name] : 100;
}
export function setLoadPct(l, pct) {
  l.pct = pct;
  if (l.cat) { if (!l.cats) l.cats = {}; l.cats[l.cat] = pct; }
}
export function setGenCategory(g, name) {
  if (!g.cats) g.cats = {};
  g.cat = name;
  const c = g.cats[name];
  if (c) { g.v = c.v; g.angle = c.angle; g.p = c.p; g.qmin = c.qmin; g.qmax = c.qmax; }
  else g.cats[name] = { v: g.v, angle: g.angle, p: g.p, qmin: g.qmin, qmax: g.qmax };
}
export function saveGenCategory(g) {
  if (g.cat) { if (!g.cats) g.cats = {}; g.cats[g.cat] = { v: g.v, angle: g.angle, p: g.p, qmin: g.qmin, qmax: g.qmax }; }
}
