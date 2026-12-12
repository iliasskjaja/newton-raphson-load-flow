import {
  GEN_CATS, LOAD_CATS,
  METHODS, cloneModel, modelFromCase, modelToCase, parseMatpower, buildYbus, solve, defaults, branchFlows, nMinus1, loadingMargin, islands, flatten, scaleModel, loadShares,
} from './loadflow.js';
import { blankModel, addBus, addGen, addLoad, addShunt, addBranch, deleteItems, duplicateItems, itemsInRect, keyOf, setGenCategory, saveGenCategory, setLoadCategory, setLoadPct } from './edit.js';
import { STR } from './i18n.js';
import { shortCircuit, faultAt, motorRating } from './shortcircuit.js';
import { coordination, tripTime, curvePoints, CURVES } from './protection.js';
import { swing, criticalTime } from './stability.js';
import { motorStart } from './starting.js';
import { earthing } from './earthing.js';
import { unbalanced } from './unbalanced.js';
import { reliability } from './reliability.js';
import { economicDispatch } from './opf.js';
import { busPF, sizeCapacitor, regulateTap, genLimitChecks } from './compensation.js';

defaults.flat = true; // the app starts every solve from a flat start so the iterations are worth watching
const $ = s => document.querySelector(s);
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const CASES = [['empty', 'Nouveau réseau vide'], ['three_bus', '3 jeux de barres 20 kV (TP)'], ['tp2_sc', 'TP2 - 4 jeux de barres, défaut au JB4'], ['motor_start', 'Départ moteur 5 MW'], ['protection', 'Départ protégé (coordination)'], ['reliability', 'Départ rural (fiabilité)'], ['unbalanced', 'Poste MT/BT 20 kV/400 V déséquilibré (Dyn11)'], ['ieee14', 'IEEE 14 jeux de barres'], ['ieee30', 'IEEE 30 jeux de barres'], ['ieee57', 'IEEE 57 jeux de barres'], ['opf5', '5 jeux de barres - dispatch']];

const S = {
  lang: (localStorage.getItem('nr-lang') || (navigator.language || 'en').slice(0, 2)) === 'fr' ? 'fr' : 'en',
  caseName: 'three_bus', model: null, res: null, err: null, base: null,
  method: 'newton', qLimits: false, tool: 'select', sel: [], pending: null, clip: null, band: null,
  lam: 1, lamGen: true, outage: null,
  flows: null, angles: false, names: true, heatBus: 'v', heatLine: 'load', view: null,
  tab: 'results', stepIter: 0, playing: null,
  n1: { vmin: 0.95, vmax: 1.05, data: null }, pvBus: null,
  sc: { c: 1.1, bus: null, type: '3ph', std: 'iec', rf: 0, xf: 0 }, prot: null, stab: { bus: null, tclear: 0.15, res: null, cct: null, err: null },
  start: { gen: null, vmin: 0.8 }, earth: { kind: 'rod', rho: 100, L: 3, d: 0.016, h: 0.7, i: 1000, ts: 0.5, rhoS: 3000, cs: 0.7 },
  study: { tol: 1e-8, maxIter: 0, flat: true }, units: 'pu', alert: { vmlo: 0.98, vmhi: 1.02, lmarg: 95 },
  hist: [], histIdx: -1, cases: {},
};
const t = (k, a) => {
  let s = (STR[S.lang][k] !== undefined ? STR[S.lang][k] : STR.en[k]);
  if (s === undefined) return k;
  if (a && typeof s === 'string') Object.keys(a).forEach(x => { s = s.split('{' + x + '}').join(a[x]); });
  return s;
};
const f = (x, d = 3) => (Number.isFinite(x) ? x.toFixed(d) : '-');
// below 0.1 MW a decimal of MW says nothing: show kW instead (a 400 V feeder carries a few tens of kW)
const mw = (x, d = 1) => (Number.isFinite(x) ? (x !== 0 && Math.abs(x) < 0.1 ? `${f(x * 1000, 0)} kW` : `${f(x, d)} MW`) : '-');
const VLIM = () => [S.n1.vmin, S.n1.vmax];

// ---------- model helpers ----------
function scenarioBase() { // model with the load multiplier applied but no outage
  const m = cloneModel(S.model);
  if (S.lam !== 1) scaleModel(m, S.lam, S.lamGen);
  return m;
}
function withOutage(m) {
  if (S.outage) {
    if (S.outage.kind === 'line') m.branches[S.outage.index].on = false;
    else m.gens[S.outage.index].on = false;
  }
  return m;
}
function scenarioModel() { return flatten(withOutage(scenarioBase())); }
function bname(m, i) { return m.buses[i].name; }
function layoutIfMissing(m) {
  if (m.buses.every(b => b.x !== undefined && b.y !== undefined)) return;
  autoLayout(m, true);
}
function autoLayout(m, fromCircle) {
  const n = m.buses.length;
  const pos = m.buses.map((b, i) => (fromCircle || b.x === undefined ? { x: 500 + 260 * Math.cos(2 * Math.PI * i / n), y: 310 + 230 * Math.sin(2 * Math.PI * i / n) } : { x: b.x, y: b.y }));
  const k = Math.sqrt((900 * 520) / n) * 0.8;
  for (let it = 0; it < 400; it++) {
    const disp = pos.map(() => ({ x: 0, y: 0 }));
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
      let dx = pos[i].x - pos[j].x, dy = pos[i].y - pos[j].y; const d = Math.max(Math.hypot(dx, dy), 0.01);
      const rep = k * k / d; dx /= d; dy /= d;
      disp[i].x += dx * rep; disp[i].y += dy * rep; disp[j].x -= dx * rep; disp[j].y -= dy * rep;
    }
    m.branches.forEach(br => {
      let dx = pos[br.from].x - pos[br.to].x, dy = pos[br.from].y - pos[br.to].y; const d = Math.max(Math.hypot(dx, dy), 0.01);
      const att = d * d / k; dx /= d; dy /= d;
      disp[br.from].x -= dx * att; disp[br.from].y -= dy * att; disp[br.to].x += dx * att; disp[br.to].y += dy * att;
    });
    const temp = 60 * (1 - it / 400) + 1;
    pos.forEach((p, i) => { const d = Math.max(Math.hypot(disp[i].x, disp[i].y), 0.01); p.x += disp[i].x / d * Math.min(d, temp); p.y += disp[i].y / d * Math.min(d, temp); });
  }
  const xs = pos.map(p => p.x), ys = pos.map(p => p.y);
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  m.buses.forEach((b, i) => {
    b.x = Math.round(70 + (pos[i].x - x0) / Math.max(x1 - x0, 1) * 860);
    b.y = Math.round(70 + (pos[i].y - y0) / Math.max(y1 - y0, 1) * 480);
  });
}

// ---------- history ----------
function snapshot() { return JSON.stringify(S.model); }
function pushHistory() {
  S.hist = S.hist.slice(0, S.histIdx + 1); S.hist.push(snapshot()); S.histIdx = S.hist.length - 1;
  if (S.hist.length > 100) { S.hist.shift(); S.histIdx--; }
  updateUndo();
}
function updateUndo() { $('#btn-undo').disabled = S.histIdx <= 0; $('#btn-redo').disabled = S.histIdx >= S.hist.length - 1; }
function undoRedo(d) {
  const i = S.histIdx + d; if (i < 0 || i >= S.hist.length) return;
  S.histIdx = i; S.model = JSON.parse(S.hist[i]);
  pruneSel();
  updateUndo(); recompute();
}

// ---------- solve ----------
function recompute() {
  const m = scenarioModel();
  S.scn = m;
  try {
    const o = { method: S.method, qLimits: S.qLimits, tol: S.study.tol, flat: S.study.flat };
    if (S.study.maxIter > 0) o.maxIter = S.study.maxIter;
    S.res = solve(m, o);
    S.scn = S.res.model;
    S.err = null;
  } catch (e) {
    S.res = null; S.err = String(e.message || e);
  }
  S.n1.data = null; S.pv = null; S.meth = null;
  renderAll();
}
function whyText(err) {
  const [code, arg] = err.split(':');
  return t('why_' + code, { e: arg });
}

// ---------- colors ----------
function lerp(a, b, u) { return a + (b - a) * u; }
function vColor(v, light) {
  const stops = [[0.90, 0], [0.95, 28], [1.0, 150], [1.05, 195], [1.10, 270]];
  let h = stops[0][1];
  if (v >= stops[stops.length - 1][0]) h = stops[stops.length - 1][1];
  else for (let i = 0; i < stops.length - 1; i++) if (v >= stops[i][0] && v < stops[i + 1][0]) h = lerp(stops[i][1], stops[i + 1][1], (v - stops[i][0]) / (stops[i + 1][0] - stops[i][0]));
  return `hsl(${h.toFixed(0)} ${light ? 70 : 78}% ${light ? 45 : 55}%)`;
}
function aColor(a, lo, hi) {
  const u = hi - lo < 1e-9 ? 0 : (a - lo) / (hi - lo);
  return `hsl(${(215 - 215 * u).toFixed(0)} 75% 55%)`;
}
function lColor(r) {
  const stops = [[0, [56, 189, 248]], [0.5, [163, 230, 53]], [0.8, [251, 191, 36]], [1, [239, 68, 68]]];
  r = Math.max(0, Math.min(1, r));
  for (let i = 0; i < stops.length - 1; i++) if (r <= stops[i + 1][0]) {
    const u = (r - stops[i][0]) / (stops[i + 1][0] - stops[i][0]);
    const c = stops[i][1].map((x, j) => Math.round(lerp(x, stops[i + 1][1][j], u)));
    return `rgb(${c})`;
  }
  return 'rgb(239,68,68)';
}

// ---------- diagram ----------
function diagramState() {
  // result used to color the diagram (the Step tab shows an intermediate iteration)
  if (S.tab === 'step' && S.stepRes) {
    const tr = S.stepRes.trace[Math.min(S.stepIter, S.stepRes.trace.length - 1)];
    const va = tr.va.map(a => a * 180 / Math.PI);
    return { vm: tr.vm, va, flows: branchFlows(S.scn, tr.vm, va), step: true };
  }
  return S.res;
}
function polyMid(pts) {
  let tot = 0; const seg = [];
  for (let i = 1; i < pts.length; i++) { const d = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]); seg.push(d); tot += d; }
  let h = tot / 2;
  for (let i = 0; i < seg.length; i++) {
    if (h <= seg[i] || i === seg.length - 1) { const u = seg[i] ? h / seg[i] : 0; return { x: pts[i][0] + (pts[i + 1][0] - pts[i][0]) * u, y: pts[i][1] + (pts[i + 1][1] - pts[i][1]) * u, ang: Math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]) }; }
    h -= seg[i];
  }
  return { x: pts[0][0], y: pts[0][1], ang: 0 };
}
function renderDiagram(svgEl, theme = 'dark', interactive = true) {
  const m = S.scn || S.model, R = interactive ? diagramState() : S.res;
  const light = theme === 'light';
  const ink = light ? '#111827' : '#e2e8f0', muted = light ? '#4b5563' : '#93a1ba', edge = light ? '#374151' : '#0b1220';
  let maxS = 0, maxLoss = 0, aMin = 0, aMax = 0;
  if (R) { R.flows.forEach(fl => { if (fl.s > maxS) maxS = fl.s; if (fl.loss > maxLoss) maxLoss = fl.loss; }); aMin = Math.min(...R.va); aMax = Math.max(...R.va); }
  let out = '';
  // branches
  m.branches.forEach((br, k) => {
    const a = m.buses[br.from], b = m.buses[br.to];
    const fl = R ? R.flows[k] : null;
    const rated = br.rate > 0;
    let ratio = fl && br.on ? (rated ? fl.s / br.rate : (maxS > 0 ? fl.s / maxS : 0)) : 0;
    let cr = rated ? ratio : ratio * 0.8;
    if (S.heatLine === 'loss') { ratio = cr = fl && br.on && maxLoss > 0 ? Math.sqrt(Math.max(0, fl.loss) / maxLoss) : 0; }
    const col = !br.on ? (light ? '#9ca3af' : '#475569') : (R ? lColor(cr) : (light ? '#6b7280' : '#64748b'));
    const w = br.on ? 2.2 + (R && maxS > 0 ? 4.5 * Math.sqrt(fl.s / maxS) : 0) : 1.6;
    const sel = isSel('br', k);
    const pts = [[a.x, a.y]].concat((br.via || []).map(v => [v[0], v[1]]), [[b.x, b.y]]), P = pts.map(q => q.join(',')).join(' ');
    const mid = polyMid(pts);
    const tip = `${esc(a.name)}-${esc(b.name)}` + (fl && br.on ? `  P ${mw(fl.pf, 2)}  Q ${f(fl.qf, 2)} Mvar  S ${f(fl.s, 1)} MVA  loss ${mw(fl.loss, 3)}` : '  (out of service)');
    if (sel) out += `<polyline points="${P}" fill="none" stroke="#38bdf8" stroke-width="${w + 8}" stroke-opacity=".28" stroke-linecap="round" stroke-linejoin="round"/>`;
    out += `<g data-br="${k}" style="cursor:pointer"><title>${tip}</title>` +
      `<polyline points="${P}" fill="none" stroke="transparent" stroke-width="16"/>` +
      `<polyline points="${P}" fill="none" stroke="${col}" stroke-width="${w.toFixed(1)}" stroke-linecap="round" stroke-linejoin="round" ${br.on ? '' : 'stroke-dasharray="6 6"'}/>`;
    if (interactive && br.on && fl && Math.abs(fl.pf) > 0.05) {
      const fwd = fl.pf >= 0;
      out += `<polyline class="flow ${fwd ? '' : 'rev'}" fill="none" points="${P}" stroke="${light ? '#fff' : '#f8fafc'}" stroke-opacity=".75" stroke-width="${Math.max(1.4, w * 0.35).toFixed(1)}" stroke-linecap="round" stroke-linejoin="round" pointer-events="none"/>`;
    }
    const mx = mid.x, my = mid.y;
    if (br.kind === 'trafo' || br.tap !== 1 || br.shift !== 0) {
      const ang = mid.ang, ux = Math.cos(ang) * 5, uy = Math.sin(ang) * 5;
      out += `<circle cx="${mx - ux}" cy="${my - uy}" r="8" fill="${light ? '#fff' : '#0b1220'}" stroke="${col}" stroke-width="2"/><circle cx="${mx + ux}" cy="${my + uy}" r="8" fill="${light ? '#fff' : '#0b1220'}" stroke="${col}" stroke-width="2"/>`;
    }
    if (S.flows && fl && br.on) {
      const px = mx + (br.lab ? br.lab[0] : 0), py = my + (br.lab ? br.lab[1] : 0);
      out += `<g data-flab="${k}" style="cursor:move"><rect x="${px - 28}" y="${py - 20}" width="56" height="14" rx="4" fill="${light ? '#fff' : '#0b1220'}" fill-opacity=".85"/><text x="${px}" y="${py - 9.5}" text-anchor="middle" font-size="10.5" fill="${ink}" font-family="ui-monospace,monospace">${fl.pf >= 0 ? '→' : '←'} ${Math.abs(fl.pf) < 0.1 ? f(Math.abs(fl.pf) * 1000, 0) + ' kW' : f(Math.abs(fl.pf), 1)}</text></g>`;
    }
    out += '</g>';
    if (interactive && sel && S.sel.length === 1) (br.via || []).forEach((v, j) => { out += `<rect data-via="${k}:${j}" x="${v[0] - 5}" y="${v[1] - 5}" width="10" height="10" rx="2" fill="#38bdf8" stroke="#06101f" style="cursor:move"/>`; });
  });
  // buses
  m.buses.forEach((b, i) => {
    const v = R ? R.vm[i] : null;
    const fill = v === null ? (light ? '#9ca3af' : '#64748b') : (S.heatBus === 'a' ? aColor(R.va[i], aMin, aMax) : vColor(v, light));
    const [lo, hi] = VLIM();
    const regulated = b.type === 'swing' || (b.type === 'pv' && b.genOn && !(R && R.qLimited && i in R.qLimited));
    const bad = v !== null && !regulated && (v < lo || v > hi);
    const sel = isSel('bus', i);
    const pend = S.pending === i;
    const R0 = 13;
    out += `<g data-bus="${i}" style="cursor:${S.tool === 'select' ? 'grab' : 'pointer'}">`;
    if (sel || pend) out += `<circle cx="${b.x}" cy="${b.y}" r="${R0 + 8}" fill="#38bdf8" fill-opacity=".25" stroke="#38bdf8" stroke-width="1.5"/>`;
    // elements: generators above, loads below, shunts lower left; several per bus fan out
    const pos = (ang, d) => [b.x + d * Math.cos(ang * Math.PI / 180), b.y + d * Math.sin(ang * Math.PI / 180)];
    const panel = light ? '#fff' : '#0b1220';
    const fan = (list, base, gap) => list.map((k, n) => [k, base + (n - (list.length - 1) / 2) * gap]);
    const here = (arr) => arr.map((e, k) => (e.bus === i ? k : -1)).filter(k => k >= 0);
    fan(here(m.gens), -90, 46).forEach(([k, ang]) => {
      const g = m.gens[k], on = g.on, [sx, sy] = pos(ang, R0), [ex0, ey0] = pos(ang, 27), [cx, cy] = pos(ang, 37), [lx, ly] = pos(ang, 55), [ox, oy] = g.off || [0, 0], ex = ex0 + ox, ey = ey0 + oy;
      const col = on ? '#fbbf24' : muted, sl = g.mode === 'slack';
      let pv = g.p;
      if (sl && R && R.pGen) pv = R.pGen[i] - m.gens.filter((o, q) => q !== k && o.on && o.bus === i && o.mode !== 'slack').reduce((a2, o) => a2 + o.p, 0);
      out += `<g data-gen="${k}" style="cursor:pointer"><title>${esc(g.name)}  ${g.mode}  P ${f(pv, 1)} MW${on ? '' : ' (out of service)'}</title>` +
        (isSel('gen', k) ? `<circle cx="${cx}" cy="${cy}" r="17" fill="#38bdf8" fill-opacity=".25" stroke="#38bdf8" stroke-width="1.5"/>` : '') +
        `<circle cx="${cx}" cy="${cy}" r="14" fill="transparent"/><line x1="${sx}" y1="${sy}" x2="${ex}" y2="${ey}" stroke="${on ? ink : muted}" stroke-width="1.6"/><g transform="translate(${ox} ${oy})">` +
        `<circle cx="${cx}" cy="${cy}" r="10" fill="${panel}" stroke="${col}" stroke-width="2" ${on ? '' : 'stroke-dasharray="3 3"'}/><text x="${cx}" y="${cy + 3.8}" text-anchor="middle" font-size="11" fill="${col}" font-weight="700" pointer-events="none">${sl ? 'S' : g.mode === 'pq' ? 'P' : 'G'}</text>` +
        (on && R ? `<text x="${lx}" y="${ly + 3}" text-anchor="middle" font-size="10" fill="${muted}" font-family="ui-monospace,monospace" pointer-events="none">${f(pv, 0)}</text>` : '') + '</g></g>';
    });
    fan(here(m.loads), 90, 46).forEach(([k, ang]) => {
      const l = m.loads[k], on = l.on, [sx, sy] = pos(ang, R0), [ex0, ey0] = pos(ang, 27), [lx, ly] = pos(ang, 46), [cx, cy] = pos(ang, 22), [ox, oy] = l.off || [0, 0], ex = ex0, ey = ey0;
      const col = on ? ink : muted, ux = Math.cos(ang * Math.PI / 180), uy = Math.sin(ang * Math.PI / 180);
      const [tx, ty] = pos(ang, 36);
      out += `<g data-load="${k}" style="cursor:pointer"><title>${esc(l.name)}  P ${f(l.p, 1)} MW  Q ${f(l.q, 1)} Mvar${on ? '' : ' (out of service)'}</title>` +
        (isSel('load', k) ? `<circle cx="${cx + ux * 6}" cy="${cy + uy * 6}" r="19" fill="#38bdf8" fill-opacity=".25" stroke="#38bdf8" stroke-width="1.5"/>` : '') +
        `<line x1="${sx}" y1="${sy}" x2="${ex + ox}" y2="${ey + oy}" stroke="${col}" stroke-width="1.6" ${on ? '' : 'stroke-dasharray="3 3"'}/><g transform="translate(${ox} ${oy})"><circle cx="${cx + ux * 6}" cy="${cy + uy * 6}" r="15" fill="transparent"/>` +
        `<path d="M${ex - uy * 6} ${ey + ux * 6}L${ex + uy * 6} ${ey - ux * 6}L${tx} ${ty}Z" fill="${on ? ink : 'none'}" stroke="${col}" stroke-width="1.4"/>` +
        (on ? `<text x="${lx + ux * 6}" y="${ly + uy * 6 + 3}" text-anchor="middle" font-size="10" fill="${muted}" font-family="ui-monospace,monospace" pointer-events="none">${l.p && Math.abs(l.p) < 0.1 ? f(l.p * 1000, 0) + ' kW' : f(l.p, l.p < 10 ? 1 : 0)}</text>` : '') + '</g></g>';
    });
    fan(here(m.shunts), 150, 34).forEach(([k, ang]) => {
      const h = m.shunts[k], on = h.on, [sx, sy] = pos(ang, R0), [ex0, ey0] = pos(ang, 24), [lx, ly] = pos(ang, 46), [ox, oy] = h.off || [0, 0], ex = ex0, ey = ey0, ux = Math.cos(ang * Math.PI / 180), uy = Math.sin(ang * Math.PI / 180);
      const col = on ? ink : muted, nx = -uy, ny = ux;
      const [p1x, p1y] = pos(ang, 24), [p2x, p2y] = pos(ang, 29), [gx, gy] = pos(ang, 36);
      out += `<g data-sh="${k}" style="cursor:pointer"><title>${esc(h.name)}  B ${f(h.b, 1)} Mvar  G ${f(h.g, 2)} MW${on ? '' : ' (out of service)'}</title>` +
        (isSel('sh', k) ? `<circle cx="${p1x}" cy="${p1y}" r="19" fill="#38bdf8" fill-opacity=".25" stroke="#38bdf8" stroke-width="1.5"/>` : '') +
        `<line x1="${sx}" y1="${sy}" x2="${ex + ox}" y2="${ey + oy}" stroke="${col}" stroke-width="1.6"/><g transform="translate(${ox} ${oy})"><circle cx="${p1x}" cy="${p1y}" r="15" fill="transparent"/><g stroke="${col}" stroke-width="1.6" ${on ? '' : 'stroke-dasharray="3 3"'}>` +
        `<line x1="${p1x - nx * 7}" y1="${p1y - ny * 7}" x2="${p1x + nx * 7}" y2="${p1y + ny * 7}"/><line x1="${p2x - nx * 7}" y1="${p2y - ny * 7}" x2="${p2x + nx * 7}" y2="${p2y + ny * 7}"/>` +
        `<line x1="${p2x}" y1="${p2y}" x2="${gx}" y2="${gy}"/><line x1="${gx - nx * 6}" y1="${gy - ny * 6}" x2="${gx + nx * 6}" y2="${gy + ny * 6}"/></g>` +
        (on ? `<text x="${lx}" y="${ly + 3}" text-anchor="middle" font-size="10" fill="${muted}" font-family="ui-monospace,monospace" pointer-events="none">${f(h.b, 0)}</text>` : '') + '</g></g>';
    });
    const swing = b.type === 'swing';
    out += swing ? `<rect x="${b.x - R0}" y="${b.y - R0}" width="${2 * R0}" height="${2 * R0}" rx="5" fill="${fill}" stroke="${bad ? '#ef4444' : edge}" stroke-width="${bad ? 3 : 2}"/>` :
      `<circle cx="${b.x}" cy="${b.y}" r="${R0}" fill="${fill}" stroke="${bad ? '#ef4444' : edge}" stroke-width="${bad ? 3 : 2}"/>`;
    out += `<text x="${b.x}" y="${b.y + 4}" text-anchor="middle" font-size="${String(b.id).length > 2 ? 9 : 11.5}" font-weight="700" fill="#06101f" pointer-events="none">${esc(b.id)}</text>`;
    if (v !== null) {
      out += `<text data-lab="${i}" style="cursor:move" x="${b.x + R0 + 4 + (b.lab ? b.lab[0] : 0)}" y="${b.y - 1 + (b.lab ? b.lab[1] : 0)}" font-size="10.5" fill="${bad ? '#f87171' : ink}" font-family="ui-monospace,monospace">${f(v, 3)}${S.angles ? ' ∠' + f(R.va[i], 1) + '°' : ''}</text>`;
    }
    if (S.names && String(b.name) !== String(b.id)) out += `<text x="${b.x + R0 + 4 + (b.lab ? b.lab[0] : 0)}" y="${b.y + 11 + (b.lab ? b.lab[1] : 0)}" font-size="10" fill="${muted}" pointer-events="none">${esc(b.name)}</text>`;
    out += '</g>';
  });
  if (S.tab === 'sc' && Number.isInteger(S.sc.bus) && m.buses[S.sc.bus]) {
    const b = m.buses[S.sc.bus];
    out += `<g pointer-events="none"><circle cx="${b.x}" cy="${b.y}" r="27" fill="#ef4444" fill-opacity=".14"/><circle cx="${b.x}" cy="${b.y}" r="21" fill="none" stroke="#f87171" stroke-width="2" stroke-dasharray="5 4"/>` +
      `<g transform="translate(${b.x + 20} ${b.y + 20})"><path d="M0 -13 L-5 1 L0 1 L-3 13 L7 -3 L1 -3 Z" fill="#f87171" stroke="#7f1d1d" stroke-width=".8"/></g>` +
      `<text x="${b.x + 32}" y="${b.y + 33}" font-size="10.5" fill="#fca5a5" font-family="ui-monospace,monospace">${t('sc_fault_at')}</text></g>`;
  }
  if (interactive && S.band) { const b = S.band; out += `<rect x="${Math.min(b.x0, b.x1)}" y="${Math.min(b.y0, b.y1)}" width="${Math.abs(b.x1 - b.x0)}" height="${Math.abs(b.y1 - b.y0)}" fill="#38bdf8" fill-opacity=".12" stroke="#38bdf8" stroke-dasharray="5 4" pointer-events="none"/>`; }
  svgEl.innerHTML = out;
  svgEl.setAttribute('viewBox', S.view ? `${S.view.x} ${S.view.y} ${S.view.w} ${S.view.h}` : '0 0 1000 620');
}

function renderLegend() {
  const vstops = [0.9, 0.95, 1.0, 1.05, 1.1].map(v => vColor(v)).join(',');
  const astops = [0, 0.25, 0.5, 0.75, 1].map(u => aColor(u, 0, 1)).join(',');
  const lstops = [0, 0.25, 0.5, 0.75, 1].map(r => lColor(r)).join(',');
  const rated = S.scn && S.scn.branches.some(b => b.rate > 0);
  const R = S.res;
  const amin = R ? Math.min(...R.va) : 0, amax = R ? Math.max(...R.va) : 0;
  const busLeg = S.heatBus === 'a'
    ? `<div><div>${t('legend_a')}</div><i class="bar" style="background:linear-gradient(90deg,${astops})"></i><div class="scale"><span>${amin.toFixed(1)}</span><span>${amax.toFixed(1)}</span></div></div>`
    : `<div><div>${t('legend_v')}</div><i class="bar" style="background:linear-gradient(90deg,${vstops})"></i><div class="scale"><span>0.90</span><span>1.00</span><span>1.10</span></div></div>`;
  const lineLeg = S.heatLine === 'loss'
    ? `<div><div>${t('legend_loss')}, % ${t('legend_loss_u')}</div><i class="bar" style="background:linear-gradient(90deg,${lstops})"></i><div class="scale"><span>0</span><span>25</span><span>100%</span></div></div>`
    : `<div><div>${t('legend_l')}, % ${rated ? t('legend_l_rated') : t('legend_l_rel')}</div><i class="bar" style="background:linear-gradient(90deg,${lstops})"></i><div class="scale"><span>0</span><span>50</span><span>100%</span></div></div>`;
  $('#legend').innerHTML = busLeg + lineLeg;
}

function renderBanner() {
  const el = $('#banner');
  el.className = 'banner';
  let h = '';
  if (S.err) {
    el.classList.add('bad');
    h = `<div>${t('fail', { why: esc(whyText(S.err)) })}</div>`;
  } else {
    const R = S.res, m = S.scn, [lo, hi] = VLIM();
    h = `<div>${t('conv', { n: R.iterations, m: t(S.method), e: R.history[R.history.length - 1].toExponential(1) })} · ${t('generation')} ${mw(R.pGen.reduce((a, b) => a + b, 0))} · ${t('load')} ${mw(R.totalLoad)} · ${t('losses')} ${mw(R.totalLoss, 3)}</div>`;
    const viol = [];
    m.buses.forEach((b, i) => {
      const regulated = b.type === 'swing' || (b.type === 'pv' && b.genOn && !(i in R.qLimited));
      if (!regulated && (R.vm[i] < lo || R.vm[i] > hi)) viol.push(`${esc(b.name)} ${f(R.vm[i], 4)}`);
    });
    const over = [];
    m.branches.forEach((br, k) => { if (br.on && br.rate > 0 && R.flows[k].s > br.rate) over.push(`${esc(bname(m, br.from))}-${esc(bname(m, br.to))} ${(100 * R.flows[k].s / br.rate).toFixed(0)}%`); });
    if (viol.length || over.length) {
      el.classList.add('warn');
      h += `<div>${viol.length ? t('vviol', { lo, hi, list: viol.join(', ') }) : ''} ${over.length ? '⚠ ' + over.join(', ') : ''}</div>`;
    } else h += `<div>${t('vok', { lo, hi })}</div>`;
    const ql = Object.keys(R.qLimited);
    if (ql.length) { el.classList.add('warn'); h += `<div>${t('qhit', { list: ql.map(i => esc(m.buses[i].name) + ' ' + R.qLimited[i]).join(', ') })}</div>`; }
  }
  if (S.outage) {
    const m = S.model, nm = S.outage.kind === 'line' ? t('n1_line', { x: `${esc(bname(m, m.branches[S.outage.index].from))}-${esc(bname(m, m.branches[S.outage.index].to))}` }) : t('n1_gen', { x: esc(m.gens[S.outage.index].name + ' (' + bname(m, m.gens[S.outage.index].bus) + ')') });
    h += `<div>${t('preview', { x: nm })} <button id="btn-reset-out">${t('preview_reset')}</button></div>`;
  }
  el.innerHTML = h;
  const rb = $('#btn-reset-out'); if (rb) rb.onclick = () => { S.outage = null; recompute(); };
}

// ---------- selection ----------
const isSel = (type, i) => S.sel.some(s => s.type === type && s.i === i);
const one = () => (S.sel.length === 1 ? S.sel[0] : null);
const ITEM = { bus: 'buses', gen: 'gens', load: 'loads', sh: 'shunts', br: 'branches' };
function pruneSel() { S.sel = S.sel.filter(s => S.model[ITEM[s.type]] && S.model[ITEM[s.type]][s.i]); }
function itemOf(el) {
  const g = el.closest('[data-bus],[data-gen],[data-load],[data-sh],[data-br]'); if (!g) return null;
  for (const k of ['bus', 'gen', 'load', 'sh', 'br']) if (g.dataset[k] !== undefined) return { type: k, i: +g.dataset[k] };
  return null;
}
function toast(msg) { const el = $('#toast'); el.textContent = msg; el.hidden = false; clearTimeout(toast.t); toast.t = setTimeout(() => { el.hidden = true; }, 3200); }
function commit() { pushHistory(); recompute(); }

// ---------- inspector ----------
function fld(label, key, val, type = 'number', step = 'any') {
  return `<label class="fld"><span>${label}</span><input data-f="${key}" type="${type}" ${type === 'number' ? `step="${step}"` : ''} value="${esc(val === null || val === undefined || Number.isNaN(val) ? '' : val)}"></label>`;
}
const chk = (label, key, v) => `<label class="fld"><span>${label}</span><input type="checkbox" data-f="${key}" ${v ? 'checked' : ''}></label>`;
const selectFld = (label, key, opts, cur) => `<label class="fld"><span>${label}</span><select data-f="${key}">${opts.map(([v, n]) => `<option value="${v}" ${String(v) === String(cur) ? 'selected' : ''}>${esc(n)}</option>`).join('')}</select></label>`;
const kv = rows => `<div class="kv">${rows.map(([a, b]) => `<span>${a}</span><span>${b}</span>`).join('')}</div>`;
const actions = (extra = '') => `<p class="acts">${extra}<button data-act="copy">${t('copy')}</button><button data-act="del" class="danger">${t('delete')}</button></p>`;

function loadModelOf(l) {
  const { cp, ci, cz } = loadShares(l), e = 1e-9;
  if (cp > 1 - e && !ci && !cz) return 'P'; if (cz > 1 - e && !cp && !ci) return 'Z'; if (ci > 1 - e && !cp && !cz) return 'I'; return 'ZIP';
}
function renderInspector() {
  const m = S.model, el = $('#inspector'), R = S.res;
  pruneSel();
  let h = '';
  const it = one();
  const busOpts = m.buses.map((b, i) => [i, b.name]);
  if (S.sel.length > 1) {
    const c = {}; S.sel.forEach(s => { c[s.type] = (c[s.type] || 0) + 1; });
    h += `<h2>${t('multi_sel', { n: S.sel.length })}</h2><p class="note">${['bus', 'gen', 'load', 'sh', 'br'].filter(k => c[k]).map(k => `${c[k]} ${t('n_' + k)}`).join(', ')}</p><p class="note">${t('multi_hint')}</p>` + actions();
  } else if (it && it.type === 'bus') {
    const i = it.i, b = m.buses[i];
    h += `<h2>${t('selected_bus', { n: esc(b.name) })}</h2>` + fld(t('name'), 'name', b.name, 'text') + fld(t('bus_kv'), 'kv', b.kv || m.baseKV) + fld(t('rel_cust_n'), 'cust', b.cust) + `<p class="note">${t('bus_kv_note')}</p>`;
    const here = (list, type, label) => m[list].map((e, k) => e.bus === i ? `<button class="chip-btn ${e.on ? '' : 'off'}" data-pick="${type}:${k}">${label} ${esc(e.name)}</button>` : '').join('');
    h += `<h3>${t('elements')}</h3><div class="chips">${here('gens', 'gen', 'G')}${here('loads', 'load', 'L')}${here('shunts', 'sh', 'Sh')}</div>`;
    h += `<p class="acts"><button data-add="gen">+ ${t('pal_gen')}</button><button data-add="load">+ ${t('pal_load')}</button><button data-add="sh">+ ${t('pal_shunt')}</button></p>`;
    if (m.loads.some(l => l.bus === i && l.on)) {
      let pfh = '';
      try { const cur = busPF(m, i); if (cur) pfh = kv([['PF', f(cur.pf, 4) + (cur.q >= 0 ? ' ' + t('lagging') : ' ' + t('leading'))], ['P / Q', f(cur.p, 2) + ' MW / ' + f(cur.q, 2) + ' Mvar']]); } catch (e) { /* no solution */ }
      h += `<h3>${t('pfc_title')}</h3>${pfh}` + fld(t('pfc_target'), 'pfc_target', S.pfcTarget || 0.95) + `<p class="acts"><button data-pfc="1">${t('pfc_apply')}</button></p><p class="note">${t('pfc_note')}</p>`;
    }
    if (R) {
      const bs = S.scn.buses[i];
      h += `<h3>${t('result_here')}</h3>` + kv([['V', f(R.vm[i], 4) + ' pu'], [t('va'), f(R.va[i], 3) + '°'], [t('col_pg'), f(R.pGen[i], 2)], [t('col_qg'), f(R.qGen[i], 2)], [t('type'), t(bs.type)], [t('pd'), f(bs.pd, 2)], [t('qd'), f(bs.qd, 2)]]);
    }
    h += actions();
  } else if (it && it.type === 'gen') {
    const g = m.gens[it.i];
    h += `<h2>${t('selected_gen', { n: esc(g.name) })}</h2>` + fld(t('name'), 'name', g.name, 'text') + selectFld(t('attach'), 'bus', busOpts, g.bus) +
      selectFld(t('mode'), 'mode', [['slack', t('mode_slack')], ['pv', t('mode_pv')], ['pq', t('mode_pq')]], g.mode) + selectFld(t('category'), 'gcat', [['', '-']].concat(GEN_CATS.map(c => [c, c])), g.cat || '') + chk(t('status'), 'on', g.on);
    if (g.mode !== 'slack') h += fld(t('p_mw'), 'p', g.p);
    if (g.mode === 'pq') h += fld(t('q_mvar'), 'q', g.q);
    if (g.mode !== 'pq') h += fld(t('v_set'), 'v', +Number(g.v).toFixed(5)) + fld('%V', 'v_pct', +(g.v * 100).toFixed(3));
    if (g.mode === 'pq') { const Sg = Math.hypot(g.p, g.q), pfg = Sg > 0 ? g.p / Sg : 1; h += fld('S (MVA)', 'g_s', +Sg.toPrecision(5)) + fld('%PF', 'g_pf', +(pfg * 100).toPrecision(5)); }
    if (g.mode === 'pv' && g.p) { const Qr = R ? R.qGen[g.bus] : null; if (Qr !== null) h += kv([['%PF', f(100 * Math.abs(g.p) / Math.hypot(g.p, Qr), 2)]]); }
    if (g.mode === 'slack') h += fld(t('angle_deg'), 'angle', g.angle);
    if (g.mode === 'pv') h += fld(t('qmin'), 'qmin', g.qmin) + fld(t('qmax'), 'qmax', g.qmax) + `<p class="note">${t('qlim_note')}</p>`;
    h += `<h3>${t('gen_rating')}</h3>` + fld(t('pmax'), 'pmax', g.pmax) + fld(t('pmin'), 'pmin', g.pmin) + `<p class="note">${t('gen_rating_note')}</p>`;
    h += `<h3>${t('stab_machine')}</h3>` + fld(t('stab_h'), 'h', g.h) + fld(t('stab_xdp'), 'xdp', g.xdp) + fld(t('stab_damp'), 'damp', g.damp) + `<p class="note">${t('stab_machine_note')}</p>`;
    h += `<h3>${t('opf_cost')}</h3>` + fld('a ($/h)', 'cost_a', g.cost && g.cost.a) + fld('b ($/MWh)', 'cost_b', g.cost && g.cost.b) + fld('c ($/MW²h)', 'cost_c', g.cost && g.cost.c) + `<p class="note">${t('opf_cost_note')}</p>`;
    h += `<h3>${t('sc_data')}</h3>` + fld(t('sc_sk'), 'sk', g.sk) + fld(t('sc_mva'), 'mva', g.mva) + fld(t('sc_xdpp'), 'xdpp', g.xdpp) + fld(t('sc_rx'), 'rx', g.rx) + fld(t('sc_x0x'), 'x0x', g.x0x) +
      chk(t('sc_grounded'), 'grounded', g.grounded !== false) + fld(t('sc_xn'), 'xn', g.xn) + fld(t('sc_cosphi'), 'cosphi', g.cosphi) + `<p class="note">${t('sc_note')}</p>`;
    h += `<h3>${t('im_title')}</h3>` + chk(t('im_on'), 'im', g.im === true) + fld(t('im_kw'), 'kw', g.kw) + fld(t('im_eff'), 'eff', g.eff) + fld(t('im_lrc'), 'lrc', g.lrc) + fld(t('im_xr'), 'xr', g.xr) + fld(t('im_slip'), 'slip', g.slip);
    if (g.im) {
      const mr = motorRating(g, m.buses[g.bus].kv || m.baseKV);
      h += kv([[t('im_s'), f(mr.S, 3) + ' MVA'], [t('im_irated'), f(mr.irated * 1000, 0) + ' A'], [t('im_istart'), g.lrc > 0 ? f(g.lrc * mr.irated * 1000, 0) + ' A' : '-']]);
    }
    h += `<p class="note">${t('im_note')}</p>`;
    if (R && g.on) {
      const b = g.bus, others = m.gens.filter((x, k) => k !== it.i && x.on && x.bus === b && x.mode !== 'slack').reduce((a, x) => a + x.p, 0);
      if (g.mode === 'slack') h += `<h3>${t('result_here')}</h3>` + kv([[t('col_pg'), f(R.pGen[b] - others, 2)], [t('col_qg'), f(R.qGen[b], 2)], ['V', f(R.vm[b], 4)]]);
      else h += `<h3>${t('result_here')}</h3>` + kv([['V', f(R.vm[b], 4)], [t('col_qg') + ' (' + t('bus') + ')', f(R.qGen[b], 2)]]);
    }
    h += actions();
  } else if (it && it.type === 'load') {
    const l = m.loads[it.i];
    h += `<h2>${t('selected_load', { n: esc(l.name) })}</h2>` + fld(t('name'), 'name', l.name, 'text') + selectFld(t('attach'), 'bus', busOpts, l.bus) + chk(t('status'), 'on', l.on) + fld(t('p_mw') + ' ' + t('at_1pu'), 'p', l.p) + fld(t('q_mvar') + ' ' + t('at_1pu'), 'q', l.q) + selectFld(t('category'), 'lcat', [['', '-']].concat(LOAD_CATS.map(c => [c, c])), l.cat || '') + fld(t('pct_loading'), 'pct', l.pct === undefined ? 100 : l.pct);
    const Sl = Math.hypot(l.p, l.q), pf = Sl > 0 ? l.p / Sl : 1;
    h += fld('S (MVA)', 's_mva', +Sl.toPrecision(5)) + fld('PF', 'pf', +pf.toPrecision(5)) + selectFld(t('pf_type'), 'pf_type', [['lag', t('lagging')], ['lead', t('leading')]], l.q < 0 ? 'lead' : 'lag') + fld('I (A)', 'i_a', +(Sl / (Math.sqrt(3) * (m.baseKV || 1)) * 1000).toPrecision(5));
    const lm = loadModelOf(l);
    h += selectFld(t('load_model'), 'lmodel', [['P', t('lm_p')], ['Z', t('lm_z')], ['I', t('lm_i')], ['ZIP', t('lm_zip')]], lm);
    if (lm === 'ZIP') h += fld(t('share_p'), 'cp', +(l.cp * 100).toFixed(2)) + fld(t('share_i'), 'ci', +(l.ci * 100).toFixed(2)) + fld(t('share_z'), 'cz', +(l.cz * 100).toFixed(2)) + `<p class="note">${t('zip_note')}</p>`;
    if (R) h += `<h3>${t('result_here')}</h3>` + kv([['V', f(R.vm[l.bus], 4) + ' pu'], ['S', f(Math.hypot(l.p * S.lam, l.q * S.lam), 2) + ' MVA']]);
    h += actions();
  } else if (it && it.type === 'sh') {
    const s = m.shunts[it.i];
    h += `<h2>${t('selected_sh', { n: esc(s.name) })}</h2>` + fld(t('name'), 'name', s.name, 'text') + selectFld(t('attach'), 'bus', busOpts, s.bus) + chk(t('status'), 'on', s.on) + fld(t('b_mvar'), 'b', s.b) + fld(t('g_mw'), 'g', s.g);
    if (R && s.on) { const v = R.vm[s.bus]; h += `<h3>${t('result_here')}</h3>` + kv([['V', f(v, 4) + ' pu'], ['Q', f(s.b * v * v, 2) + ' Mvar'], ['P', f(s.g * v * v, 3) + ' MW']]); }
    h += actions();
  } else if (it && it.type === 'br') {
    const k = it.i, br = m.branches[k], trafo = br.kind === 'trafo';
    h += `<h2>${t(trafo ? 'selected_trafo' : 'selected_line', { n: esc(bname(m, br.from)) + ' – ' + esc(bname(m, br.to)) })}</h2>`;
    h += selectFld(t('kind'), 'kind', [['line', t('pal_line')], ['trafo', t('pal_trafo')]], trafo ? 'trafo' : 'line') + chk(t('status'), 'on', br.on);
    h += selectFld(t('from'), 'from', busOpts, br.from) + selectFld(t('to'), 'to', busOpts, br.to);
    const kvb = m.buses[br.from].kv || m.baseKV || 1, zb = kvb * kvb / m.baseMVA, len = br.len > 0 ? br.len : 1, Ro = br.r * zb, Xo = br.x * zb, Zm = Math.hypot(Ro, Xo), Za = Math.atan2(Xo, Ro) * 180 / Math.PI;
    const r0 = br.r0 !== undefined ? br.r0 : 3 * br.r, x0 = br.x0 !== undefined ? br.x0 : 3 * br.x;
    const g4 = x => +Number(x).toPrecision(5);
    h += `<h3>${t('imp_title')}</h3>` + fld(t('len_km'), 'len', len) +
      fld('R1 (' + t('ohm_km') + ')', 'r_km', g4(Ro / len)) + fld('X1 (' + t('ohm_km') + ')', 'x_km', g4(Xo / len)) +
      fld('R1 (ohm)', 'r_ohm', g4(Ro)) + fld('X1 (ohm)', 'x_ohm', g4(Xo)) + fld('|Z1| (ohm)', 'z_mag', g4(Zm)) + fld('∠Z1 (deg)', 'z_ang', g4(Za)) +
      fld('R1 (pu)', 'r', g4(br.r)) + fld('X1 (pu)', 'x', g4(br.x)) + fld('|Z1| (pu)', 'z_pu', g4(Math.hypot(br.r, br.x))) +
      fld('R0 (ohm)', 'r0_ohm', g4(r0 * zb)) + fld('X0 (ohm)', 'x0_ohm', g4(x0 * zb)) +
      fld(t('b_us'), 'b_us', g4(br.b / zb * 1e6)) + fld(t('b'), 'b', g4(br.b)) + `<p class="note">${t('imp_note', { zb: g4(zb) })}</p>`;
    if (trafo) {
      const sn = br.mva > 0 ? br.mva : m.baseMVA, zp = Math.hypot(br.r, br.x) * sn / m.baseMVA * 100, xr = br.r > 0 ? br.x / br.r : 0;
      h += `<h3>${t('trafo_name')}</h3>` + fld(t('trafo_mva'), 'mva', sn) + fld('%Z', 'zpct', +zp.toPrecision(5)) + fld('X/R', 'xr', +xr.toPrecision(5)) + fld('%R', 'rpct', +(br.r * sn / m.baseMVA * 100).toPrecision(5)) + fld('%X', 'xpct', +(br.x * sn / m.baseMVA * 100).toPrecision(5)) + `<p class="note">${t('trafo_note')}</p>`;
    }
    h += fld(t('tap'), 'tap', br.tap) + fld(t('shift'), 'shift', br.shift) + fld(t('rate'), 'rate', br.rate);
    h += `<h3>${t('rel_title')}</h3>` + fld(t('rel_lambda') + ' (1/an)', 'lam', br.lam) + fld(t('rel_rep') + ' (h)', 'rep', br.rep) + `<p class="note">${t('rel_branch_note')}</p>`;
    const pr = br.prot || {};
    h += `<h3>${t('prot_title')}</h3>` + selectFld(t('prot_type'), 'prot_type', [['', t('prot_none')], ['brk', t('prot_brk')]], br.prot ? 'brk' : '') +
      (br.prot ? fld(t('prot_in'), 'prot_in', pr.in) + selectFld(t('prot_curve'), 'prot_curve', Object.keys(CURVES).map(c => [c, t('curve_' + c)]), pr.curve || 'SI') + fld(t('prot_tms'), 'prot_tms', pr.tms) + fld(t('prot_inst'), 'prot_inst', pr.inst) + `<p class="note">${t('prot_note')}</p>` : `<p class="note">${t('prot_none_note')}</p>`);
    if (br.on) {
      const cb = S.tapBus && S.tapBus.k === k ? S.tapBus.bus : br.to, tv = S.tapV && S.tapV.k === k ? S.tapV.v : 1;
      h += `<h3>${t('tapreg_title')}</h3>` + selectFld(t('tapreg_bus'), 'tap_bus', [[br.from, bname(m, br.from)], [br.to, bname(m, br.to)]], cb) + fld(t('tapreg_v'), 'tap_v', tv) + `<p class="acts"><button data-tapreg="1">${t('tapreg_apply')}</button></p><p class="note">${S.tapMsg && S.tapMsg.k === k ? S.tapMsg.text : t('tapreg_note')}</p>`;
    }
    h += `<h3>${t('sc_data')}</h3>` + fld('R0 (pu)', 'r0', br.r0 === undefined ? '' : +br.r0.toPrecision(6)) + fld('X0 (pu)', 'x0', br.x0 === undefined ? '' : +br.x0.toPrecision(6)) + (trafo ? selectFld(t('sc_group'), 'group', [['YNyn', 'YNyn'], ['YNd', 'YNd'], ['Dyn', 'Dyn'], ['Yy', 'Yy / Dd']], br.group || 'YNyn') : '') + `<p class="note">${t('sc_zero_note')}</p>`;
    if (R && br.on) {
      const fl = R.flows[k];
      h += `<h3>${t('result_here')}</h3>` + kv([[t('col_pf'), f(fl.pf, 2)], [t('col_qf'), f(fl.qf, 2)], [t('col_pt'), f(fl.pt, 2)], [t('col_qt'), f(fl.qt, 2)], [t('col_loss'), f(fl.loss, 3)], [t('col_s'), f(fl.s, 1)]]);
    }
    h += actions();
  } else {
    h += `<h2>${t('sys_title')}</h2>` + fld(t('name'), 'sys.name', m.name || '', 'text') + fld(t('base_mva'), 'sys.baseMVA', m.baseMVA) + fld(t('base_kv'), 'sys.baseKV', m.baseKV || 1);
    h += `<h3>${t('study_case')}</h3>` + fld(t('tol'), 'sys.tol', S.study.tol) + fld(t('max_iter'), 'sys.maxIter', S.study.maxIter) + chk(t('flat_start'), 'sys.flat', S.study.flat);
    h += `<h3>${t('alerts')}</h3>` + fld(t('vmin_lim'), 'sys.vmin', S.n1.vmin) + fld(t('vmax_lim'), 'sys.vmax', S.n1.vmax) + fld(t('vm_lo'), 'sys.vmlo', S.alert.vmlo) + fld(t('vm_hi'), 'sys.vmhi', S.alert.vmhi) + fld(t('l_marg'), 'sys.lmarg', S.alert.lmarg);
    h += `<p class="note">${t('base_note')}</p>`;
    h += kv([[t('bus'), m.buses.length], [t('line'), m.branches.length], [t('pal_gen'), m.gens.length], [t('pal_load'), m.loads.length], [t('pal_shunt'), m.shunts.length]]);
    if (m.source) h += `<p class="note" style="color:var(--muted);font-size:12px">${esc(m.source)}</p>`;
    h += `<h3>${t('help_title')}</h3><ul class="help">${t('help').map(x => `<li>${esc(x)}</li>`).join('')}</ul>`;
  }
  el.innerHTML = h;
  el.querySelectorAll('[data-f]').forEach(inp => {
    inp.addEventListener('input', () => applyField(inp, false));
    inp.addEventListener('change', () => applyField(inp, true));
  });
  el.querySelectorAll('[data-act=del]').forEach(b => { b.onclick = () => deleteSel(); });
  el.querySelectorAll('[data-act=copy]').forEach(b => { b.onclick = () => { copySel(); pasteSel(); }; });
  el.querySelectorAll('[data-pick]').forEach(b => { b.onclick = () => { const [ty, i] = b.dataset.pick.split(':'); S.sel = [{ type: ty, i: +i }]; renderAll(); }; });
  el.querySelectorAll('[data-tapreg]').forEach(b => { b.onclick = () => { const k = one().i, br = S.model.branches[k], cb = S.tapBus && S.tapBus.k === k ? S.tapBus.bus : br.to, tv = S.tapV && S.tapV.k === k ? S.tapV.v : 1; let r; try { r = regulateTap(S.model, k, cb, tv); } catch (e) { r = null; } if (!r) { S.tapMsg = { k, text: t('tapreg_fail') }; renderAll(); return; } br.tap = r.tap; S.tapMsg = { k, text: t('tapreg_done', { tap: r.tap.toFixed(4), v: r.v.toFixed(4) }) }; pushHistory(); recompute(); }; });
  el.querySelectorAll('[data-pfc]').forEach(b => { b.onclick = () => { const bus = one().i; let r; try { r = sizeCapacitor(S.model, bus, S.pfcTarget || 0.95); } catch (e) { return; } if (!r) return; const old = S.model.shunts.find(h => h.name === r.name); if (old) { old.b = r.b; old.on = true; } else S.model.shunts.push({ bus, name: r.name, g: 0, b: r.b, on: true }); pushHistory(); recompute(); }; });
  el.querySelectorAll('[data-add]').forEach(b => { b.onclick = () => { const bus = one().i, ty = b.dataset.add; S.sel = [ty === 'gen' ? addGen(S.model, bus) : ty === 'load' ? addLoad(S.model, bus) : addShunt(S.model, bus)]; commit(); }; });
}
function applyField(inp, doCommit) {
  const m = S.model, key = inp.dataset.f;
  let val;
  if (inp.type === 'checkbox') val = inp.checked;
  else if (inp.type === 'text' || inp.tagName === 'SELECT') val = inp.value;
  else if (inp.value.trim() === '') val = (key === 'qmin' || key === 'qmax') ? null : (['sk', 'mva', 'xdpp', 'rx', 'x0x', 'r0', 'x0', 'pmax', 'pmin', 'cost_a', 'cost_b', 'cost_c'].includes(key) ? undefined : NaN);
  else val = parseFloat(inp.value);
  if (typeof val === 'number' && !Number.isFinite(val)) return;
  if (val === undefined) { const it0 = one(); if (it0) { const tg = m[ITEM[it0.type]][it0.i]; if (key === 'r0' || key === 'x0') { delete tg.r0; delete tg.x0; } else if (key.startsWith('cost_')) { if (tg.cost) { delete tg.cost[key.slice(5)]; if (!Object.keys(tg.cost).length) delete tg.cost; } } else delete tg[key]; pushHistory(); recompute(); } return; }
  if (key.startsWith('sys.')) {
    const k = key.slice(4);
    if (k === 'name') m.name = val;
    else if (k === 'baseMVA') { if (val <= 0) return; m.baseMVA = val; }
    else if (k === 'baseKV') { if (val <= 0) return; m.baseKV = val; }
    else if (k === 'units') { S.units = val; doCommit = false; renderInspector(); return; }
    else if (k === 'tol') { if (val <= 0 || val > 1) return; S.study.tol = val; }
    else if (k === 'maxIter') { S.study.maxIter = Math.max(0, Math.round(val)); }
    else if (k === 'flat') S.study.flat = val;
    else if (k === 'vmlo' || k === 'vmhi' || k === 'lmarg') S.alert[k] = val;
    else { const nv = Object.assign({}, S.n1); nv[k] = val; if (nv.vmin > 0 && nv.vmax > nv.vmin) { S.n1[k] = val; m[k] = val; } else return; }
    if (['tol', 'maxIter', 'flat', 'vmlo', 'vmhi', 'lmarg'].includes(k)) doCommit = false;
    if (doCommit) pushHistory();
    recompute(); return;
  }
  const it = one(); if (!it) return;
  const tgt = m[ITEM[it.type]][it.i];
  if (!tgt) return;
  if (['bus', 'from', 'to'].includes(key) && it.type !== 'bus') {
    val = +val;
    if (it.type === 'br') { const other = key === 'from' ? tgt.to : tgt.from; if (val === other) return; }
    tgt[key] = val; doCommit = true;
  } else if (key.startsWith('cost_')) { tgt.cost = Object.assign({}, tgt.cost); tgt.cost[key.slice(5)] = val;
  } else if (it.type === 'bus' && key === 'kv') {
    if (!(val > 0)) return;
    const old = tgt.kv || m.baseKV, k = (old / val) ** 2;
    m.branches.forEach(br => {
      if (br.kind === 'trafo' || (br.from !== it.i && br.to !== it.i)) return;
      br.r *= k; br.x *= k; br.b /= k;
      if (br.r0 !== undefined) { br.r0 *= k; br.x0 *= k; }
    });
    tgt.kv = val; doCommit = true;
  } else if (key === 'v_pct') { if (val <= 0) return; tgt.v = val / 100;
  } else if (it.type === 'gen' && (key === 'g_s' || key === 'g_pf')) {
    let Sg = Math.hypot(tgt.p, tgt.q), pf = Sg > 0 ? tgt.p / Sg : 1; const neg = tgt.q < 0;
    if (key === 'g_s') Sg = val; else { if (val <= 0 || val > 100) return; pf = val / 100; }
    tgt.p = Sg * pf; tgt.q = Sg * Math.sqrt(Math.max(0, 1 - pf * pf)) * (neg ? -1 : 1);
  } else if (it.type === 'load' && ['s_mva', 'pf', 'pf_type', 'i_a'].includes(key)) {
    let Sl = Math.hypot(tgt.p, tgt.q), pf = Sl > 0 ? tgt.p / Sl : 1, lead = tgt.q < 0;
    if (key === 's_mva') Sl = val; else if (key === 'i_a') Sl = val * Math.sqrt(3) * (m.baseKV || 1) / 1000; else if (key === 'pf') { if (val <= 0 || val > 1) return; pf = val; } else lead = val === 'lead';
    tgt.p = Sl * pf; tgt.q = Sl * Math.sqrt(Math.max(0, 1 - pf * pf)) * (lead ? -1 : 1);
    if (key === 'pf_type') doCommit = true;
  } else if (key === 'lmodel') {
    const set = { P: [1, 0, 0], Z: [0, 0, 1], I: [0, 1, 0], ZIP: [0.5, 0.3, 0.2] }[val];
    if (val !== loadModelOf(tgt)) { [tgt.cp, tgt.ci, tgt.cz] = set; doCommit = true; } else return;
  } else if (['cp', 'ci', 'cz'].includes(key)) {
    tgt[key] = Math.max(0, val) / 100;
    const o = ['cp', 'ci', 'cz'].filter(k => k !== key), rest = 1 - tgt[key];
    // keep the three shares summing to 100 %: the other two keep their ratio and fill the remainder
    const tot = tgt[o[0]] + tgt[o[1]];
    if (tot > 0) { tgt[o[0]] = tgt[o[0]] / tot * Math.max(0, rest); tgt[o[1]] = tgt[o[1]] / tot * Math.max(0, rest); } else { tgt[o[0]] = Math.max(0, rest); }
  } else if (key === 'kind') { if (val === 'trafo') tgt.kind = 'trafo'; else delete tgt.kind; doCommit = true; }
  else if (key === 'tap_bus') { S.tapBus = { k: S.sel[0].i, bus: +val }; return; }
  else if (key === 'tap_v') { if (val <= 0) return; S.tapV = { k: S.sel[0].i, v: val }; return; }
  else if (key === 'pfc_target') { if (val <= 0 || val > 1) return; S.pfcTarget = val; return; }
  else if (key === 'gcat') { if (val) setGenCategory(tgt, val); else delete tgt.cat; doCommit = true; }
  else if (key.startsWith('prot_')) {
    if (key === 'prot_type') { if (!val) delete tgt.prot; else tgt.prot = Object.assign({ in: 200, curve: 'SI', tms: 0.1, inst: 0 }, tgt.prot || {}); }
    else { tgt.prot = Object.assign({}, tgt.prot); tgt.prot[key.slice(5)] = val; }
    doCommit = true;
  }
  else if (key === 'lcat') { if (val) setLoadCategory(tgt, val); else delete tgt.cat; doCommit = true; }
  else if (key === 'pct') { if (val < 0) return; setLoadPct(tgt, val); }
  else if (key === 'mode') {
    if (val === 'slack') m.gens.forEach(g => { if (g.mode === 'slack') g.mode = 'pv'; });
    tgt.mode = val; doCommit = true;
    if (val === 'pv' && (tgt.qmin === null || tgt.qmax === null)) { /* limits stay optional */ }
  } else if (key === 'qmin' || key === 'qmax') { tgt[key] = val; if (tgt.qmin === null && tgt.qmax !== null) tgt.qmin = -9999; if (tgt.qmax === null && tgt.qmin !== null) tgt.qmax = 9999; }
  else if (['len', 'r_km', 'x_km', 'z_mag', 'z_ang', 'z_pu', 'r0_ohm', 'x0_ohm'].includes(key)) {
    const zb = (m.baseKV || 1) ** 2 / m.baseMVA, len = tgt.len > 0 ? tgt.len : 1;
    if (key === 'len') { if (val <= 0) return; const Ro = tgt.r * zb / len, Xo = tgt.x * zb / len, B = tgt.b / zb / len; tgt.len = val; tgt.r = Ro * val / zb; tgt.x = Xo * val / zb; tgt.b = B * val * zb; }
    else if (key === 'r_km') tgt.r = val * len / zb; else if (key === 'x_km') tgt.x = val * len / zb;
    else if (key === 'z_mag' || key === 'z_pu' || key === 'z_ang') {
      const k = key === 'z_pu' ? 1 : 1 / zb, ang = key === 'z_ang' ? val * Math.PI / 180 : Math.atan2(tgt.x, tgt.r);
      const mag = key === 'z_ang' ? Math.hypot(tgt.r, tgt.x) : val * k;
      tgt.r = mag * Math.cos(ang); tgt.x = mag * Math.sin(ang);
    } else if (key === 'r0_ohm') { if (tgt.x0 === undefined) { tgt.x0 = 3 * tgt.x; } tgt.r0 = val / zb; } else { if (tgt.r0 === undefined) tgt.r0 = 3 * tgt.r; tgt.x0 = val / zb; }
  } else if (['mva', 'zpct', 'xr', 'rpct', 'xpct'].includes(key)) {
    const sn = tgt.mva > 0 ? tgt.mva : m.baseMVA;
    if (key === 'mva') { if (val <= 0) return; const k = val / sn; tgt.mva = val; tgt.r /= k; tgt.x /= k; tgt.rate = val; } // same %Z on the new rating
    else {
      let zp = Math.hypot(tgt.r, tgt.x) * sn / m.baseMVA * 100, xr = tgt.r > 0 ? tgt.x / tgt.r : 10;
      if (key === 'zpct') zp = val; else if (key === 'xr') xr = val;
      let rp = zp / Math.sqrt(1 + xr * xr), xp = rp * xr;
      if (key === 'rpct') { rp = val; xp = tgt.x * sn / m.baseMVA * 100; } else if (key === 'xpct') { xp = val; rp = tgt.r * sn / m.baseMVA * 100; }
      tgt.mva = sn; tgt.r = rp / 100 * m.baseMVA / sn; tgt.x = xp / 100 * m.baseMVA / sn;
    }
  } else if (key === 'r_ohm' || key === 'x_ohm' || key === 'b_us') {
    const zb = (m.baseKV || 1) ** 2 / m.baseMVA;
    if (key === 'r_ohm') tgt.r = val / zb; else if (key === 'x_ohm') tgt.x = val / zb; else tgt.b = val * 1e-6 * zb;
  } else if (key === 'tap' && val === 0) return;
  else tgt[key] = val;
  if (it.type === 'gen' && key !== 'gcat') saveGenCategory(tgt);
  if (doCommit) pushHistory();
  recompute();
}

function deleteSel() {
  if (!S.sel.length) return;
  deleteItems(S.model, S.sel);
  S.sel = []; S.outage = null; commit();
}
function copySel() { S.clip = S.sel.map(s => Object.assign({}, s)); if (S.clip.length) toast(t('copied', { n: S.clip.length })); }
function pasteSel() {
  const items = S.clip && S.clip.length ? S.clip : S.sel;
  if (!items.length) return;
  const m = S.model;
  // a loose generator, load or shunt copied onto the selected bus when one bus is selected
  const target = one() && one().type === 'bus' ? one().i : null;
  if (target !== null && items.every(s => ['gen', 'load', 'sh'].includes(s.type))) {
    S.sel = duplicateItems(m, items);
    S.sel.forEach(s => { m[ITEM[s.type]][s.i].bus = target; });
  } else S.sel = duplicateItems(m, items);
  commit();
}

// ---------- diagram interaction ----------
let drag = null, palDrag = null;
function distSeg(p, a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy || 1, u = Math.max(0, Math.min(1, ((p.x - a[0]) * dx + (p.y - a[1]) * dy) / l2));
  return Math.hypot(p.x - (a[0] + u * dx), p.y - (a[1] + u * dy));
}
function svgPoint(ev) {
  const svg = $('#diagram'), pt = svg.createSVGPoint(); pt.x = ev.clientX; pt.y = ev.clientY;
  const p = pt.matrixTransform(svg.getScreenCTM().inverse()); return { x: p.x, y: p.y };
}
function place(tool, p, bus) {
  const m = S.model;
  if (tool === 'bus') { if (bus === null) { S.sel = [addBus(m, p.x, p.y)]; return true; } toast(t('hint_free_spot')); return false; }
  if (['gen', 'load', 'shunt'].includes(tool)) {
    if (bus === null) { toast(t('hint_need_bus')); return false; }
    S.sel = [tool === 'gen' ? addGen(m, bus) : tool === 'load' ? addLoad(m, bus) : addShunt(m, bus)]; return true;
  }
  return false;
}
let lastDown = null;
function dbl(ev) {
  const now = Date.now(), prev = lastDown; lastDown = { t: now, x: ev.clientX, y: ev.clientY };
  if (!(prev && now - prev.t < 400 && Math.hypot(ev.clientX - prev.x, ev.clientY - prev.y) < 6)) return false;
  lastDown = null;
  if (S.tool !== 'select') return false;
  const v = ev.target.closest('[data-via]');
  if (v) { const [bk, vj] = v.dataset.via.split(':').map(Number); S.model.branches[bk].via.splice(vj, 1); if (!S.model.branches[bk].via.length) delete S.model.branches[bk].via; commit(); return true; }
  const hit = itemOf(ev.target); if (!hit || hit.type !== 'br') return false;
  const br = S.model.branches[hit.i], p = svgPoint(ev), a = S.model.buses[br.from], b = S.model.buses[br.to];
  const pts = [[a.x, a.y]].concat(br.via || [], [[b.x, b.y]]);
  let best = 0, bd = 1e9;
  for (let i = 1; i < pts.length; i++) { const d = distSeg(p, pts[i - 1], pts[i]); if (d < bd) { bd = d; best = i - 1; } }
  br.via = br.via || []; br.via.splice(best, 0, [Math.round(p.x), Math.round(p.y)]); S.sel = [hit]; commit(); return true;
}
function initDiagram() {
  const svg = $('#diagram');
  svg.addEventListener('pointerdown', ev => {
    if (dbl(ev)) return;
    if (S.tab === 'sc' && S.tool === 'select') {
      const hit0 = itemOf(ev.target);
      if (hit0 && hit0.type === 'bus') { S.sc.bus = hit0.i; S.sel = [hit0]; renderTab(); renderDiagram(svg); ev.preventDefault(); return; }
    }
    const p0 = svgPoint(ev), labEl = ev.target.closest('[data-lab],[data-flab],[data-via]');
    if (S.tool === 'select' && labEl) {
      const tgt = labEl.dataset.lab !== undefined ? S.model.buses[+labEl.dataset.lab] : labEl.dataset.flab !== undefined ? S.model.branches[+labEl.dataset.flab] : null;
      if (tgt) drag = { part: 'lab', tgt, o0: (tgt.lab || [0, 0]).slice(), p0, moved: false };
      else { const [bk, vj] = labEl.dataset.via.split(':').map(Number); drag = { part: 'via', tgt: S.model.branches[bk], j: vj, p0, moved: false }; }
      svg.setPointerCapture(ev.pointerId); ev.preventDefault(); return;
    }
    const hit = itemOf(ev.target), p = svgPoint(ev);
    const busIdx = hit && hit.type === 'bus' ? hit.i : null;
    const mod = ev.shiftKey || ev.ctrlKey || ev.metaKey;
    if (S.tool === 'select') {
      if (hit) {
        const was = isSel(hit.type, hit.i);
        if (['gen', 'load', 'sh'].includes(hit.type) && !mod) {
          S.sel = [hit]; const el = S.model[ITEM[hit.type]][hit.i];
          drag = { part: 'off', tgt: el, o0: (el.off || [0, 0]).slice(), p0: p, moved: false };
          svg.setPointerCapture(ev.pointerId); renderInspector(); renderDiagram(svg); return;
        }
        if (mod) { S.sel = was ? S.sel.filter(s => !(s.type === hit.type && s.i === hit.i)) : S.sel.concat([hit]); } else if (!was) S.sel = [hit];
        const movers = [...new Set(S.sel.filter(s => s.type === 'bus').map(s => s.i))];
        if (hit.type === 'bus' && was !== undefined && isSel('bus', hit.i)) {
          drag = { ids: movers, start: movers.map(i => ({ x: S.model.buses[i].x, y: S.model.buses[i].y })), p0: p, moved: false, clicked: hit, mod };
          svg.setPointerCapture(ev.pointerId);
        }
        renderInspector(); renderDiagram(svg);
      } else {
        S.band = { x0: p.x, y0: p.y, x1: p.x, y1: p.y, add: mod };
        svg.setPointerCapture(ev.pointerId);
        if (!mod) { S.sel = []; renderInspector(); }
        renderDiagram(svg);
      }
    } else if (S.tool === 'line' || S.tool === 'trafo') {
      if (busIdx !== null) {
        if (S.pending === null) { S.pending = busIdx; renderDiagram(svg); } else if (S.pending !== busIdx) {
          S.sel = [addBranch(S.model, S.pending, busIdx, S.tool)]; S.pending = null; S.tool = 'select'; updateTools(); commit();
        }
      } else { S.pending = null; renderDiagram(svg); }
    } else if (S.tool === 'pan') {
      drag = { part: 'pan', p0: p, v0: Object.assign({ x: 0, y: 0, w: 1000, h: 620 }, S.view || {}) };
      svg.setPointerCapture(ev.pointerId); svg.style.cursor = 'grabbing';
    } else if (S.tool === 'del') {
      if (hit) { S.sel = [hit]; deleteSel(); }
    } else if (place(S.tool, p, busIdx)) { S.tool = 'select'; updateTools(); commit(); }
  });
  svg.addEventListener('pointermove', ev => {
    if (drag && drag.part === 'pan') {
      const p = svgPoint(ev), k = drag.v0.w / 1000;
      S.view = { x: drag.v0.x - (p.x - drag.p0.x) * k, y: drag.v0.y - (p.y - drag.p0.y) * k, w: drag.v0.w, h: drag.v0.h };
      renderDiagram(svg); return;
    }
    if (drag && drag.part) {
      const p = svgPoint(ev), dx = p.x - drag.p0.x, dy = p.y - drag.p0.y;
      if (!drag.moved && Math.hypot(dx, dy) < 3) return;
      drag.moved = true;
      if (drag.part === 'via') drag.tgt.via[drag.j] = [Math.round(p.x), Math.round(p.y)];
      else drag.tgt[drag.part === 'off' ? 'off' : 'lab'] = [Math.round(drag.o0[0] + dx), Math.round(drag.o0[1] + dy)];
      const sc = S.scn; if (sc) { sc.gens = S.model.gens; sc.loads = S.model.loads; sc.shunts = S.model.shunts; sc.branches.forEach((b2, i) => { const s2 = S.model.branches[i]; b2.via = s2.via; b2.lab = s2.lab; }); sc.buses.forEach((b2, i) => { b2.lab = S.model.buses[i].lab; }); }
      renderDiagram(svg); return;
    }
    if (drag) {
      const p = svgPoint(ev), dx = p.x - drag.p0.x, dy = p.y - drag.p0.y;
      if (!drag.moved && Math.hypot(dx, dy) < 3) return;
      drag.moved = true;
      drag.ids.forEach((i, k) => {
        const x = Math.max(20, Math.min(980, Math.round(drag.start[k].x + dx))), y = Math.max(20, Math.min(600, Math.round(drag.start[k].y + dy)));
        S.model.buses[i].x = x; S.model.buses[i].y = y; S.scn.buses[i].x = x; S.scn.buses[i].y = y;
      });
      renderDiagram(svg);
    } else if (S.band) { const p = svgPoint(ev); S.band.x1 = p.x; S.band.y1 = p.y; renderDiagram(svg); }
  });
  const end = ev => {
    if (drag && drag.part) { if (drag.moved && drag.part !== 'pan') { pushHistory(); renderAll(); } drag = null; svg.style.cursor = ''; try { svg.releasePointerCapture(ev.pointerId); } catch (e) { /* ignore */ } return; }
    if (drag) {
      if (drag.moved) pushHistory(); else if (S.sel.length > 1 && !drag.mod) { S.sel = [drag.clicked]; renderInspector(); renderDiagram(svg); }
      drag = null;
    }
    if (S.band) {
      const b = S.band; S.band = null;
      if (Math.hypot(b.x1 - b.x0, b.y1 - b.y0) > 6) {
        const found = itemsInRect(S.model, b.x0, b.y0, b.x1, b.y1);
        const keys = new Set(S.sel.map(keyOf));
        S.sel = b.add ? S.sel.concat(found.filter(s => !keys.has(keyOf(s)))) : found;
      }
      renderInspector(); renderDiagram(svg);
    }
    try { svg.releasePointerCapture(ev.pointerId); } catch (e) { /* ignore */ }
  };
  svg.addEventListener('pointerup', end); svg.addEventListener('pointercancel', end);
  // palette: click arms a tool; dragging a component from the palette onto the diagram places it there
  document.querySelectorAll('#tools button').forEach(b => {
    b.addEventListener('pointerdown', ev => { palDrag = { tool: b.dataset.tool, x: ev.clientX, y: ev.clientY, moved: false }; });
  });
  window.addEventListener('pointermove', ev => {
    if (!palDrag) return;
    if (Math.hypot(ev.clientX - palDrag.x, ev.clientY - palDrag.y) > 10) { palDrag.moved = true; document.body.classList.add('dragging-comp'); }
  });
  window.addEventListener('pointerup', ev => {
    const pd = palDrag; palDrag = null; document.body.classList.remove('dragging-comp');
    if (!pd || !pd.moved || ['select', 'del', 'line', 'trafo'].includes(pd.tool)) return;
    const under = document.elementFromPoint(ev.clientX, ev.clientY);
    if (!under || !svg.contains(under)) return;
    const hit = itemOf(under), p = svgPoint(ev);
    if (place(pd.tool, p, hit && hit.type === 'bus' ? hit.i : null)) { S.tool = 'select'; updateTools(); commit(); }
    ev.preventDefault();
  });
}
function zoomBy(f) {
  const v = Object.assign({ x: 0, y: 0, w: 1000, h: 620 }, S.view || {});
  const cx = v.x + v.w / 2, cy = v.y + v.h / 2, w = Math.max(220, Math.min(1400, v.w * f)), h = w * 620 / 1000;
  S.view = w >= 1399 ? null : { x: cx - w / 2, y: cy - h / 2, w, h };
  renderDiagram($('#diagram'));
}
function updateTools() {
  document.querySelectorAll('#tools button').forEach(b => b.classList.toggle('on', b.dataset.tool === S.tool));
  if (S.tool !== 'line' && S.tool !== 'trafo') S.pending = null;
  $('#diagram').style.cursor = S.tool === 'select' ? 'default' : S.tool === 'pan' ? 'grab' : 'crosshair';
  $('#diagram').style.touchAction = S.tool === 'pan' ? 'none' : 'auto';
  if (S.tool === 'select') $('#toast').hidden = true;
  const hint = { bus: 'hint_bus', gen: 'hint_gen', load: 'hint_load', shunt: 'hint_shunt', line: 'hint_line', trafo: 'hint_line', del: 'hint_del' }[S.tool];
  if (hint) toast(t(hint));
}

// ---------- charts ----------
function chart({ series, xlog = false, ylog = false, xlabel = '', ylabel = '', w = 560, h = 300, marks = [], vline = null, xmin, xmax, ymin, ymax }) {
  const pad = { l: 54, r: 14, t: 12, b: 38 };
  const all = series.flatMap(s => s.pts);
  const tx = x => (xlog ? Math.log10(Math.max(x, 1e-12)) : x), ty = y => (ylog ? Math.log10(Math.max(y, 1e-18)) : y);
  const X0 = xmin !== undefined ? tx(xmin) : Math.min(...all.map(p => tx(p[0]))), X1 = xmax !== undefined ? tx(xmax) : Math.max(...all.map(p => tx(p[0])));
  let Y0 = ymin !== undefined ? ty(ymin) : Math.min(...all.map(p => ty(p[1]))), Y1 = ymax !== undefined ? ty(ymax) : Math.max(...all.map(p => ty(p[1])));
  if (ylog) { Y0 = Math.floor(Y0); Y1 = Math.ceil(Y1); }
  if (Y1 === Y0) Y1 += 1;
  const sx = x => pad.l + (tx(x) - X0) / Math.max(X1 - X0, 1e-12) * (w - pad.l - pad.r), sy = y => h - pad.b - (ty(y) - Y0) / (Y1 - Y0) * (h - pad.t - pad.b);
  let g = `<rect x="${pad.l}" y="${pad.t}" width="${w - pad.l - pad.r}" height="${h - pad.t - pad.b}" fill="none" stroke="#25324f"/>`;
  const ystep = ylog ? Math.max(1, Math.ceil((Y1 - Y0) / 8)) : 1;
  const yt = ylog ? Array.from({ length: Math.floor((Y1 - Y0) / ystep) + 1 }, (_, i) => Y0 + i * ystep) : Array.from({ length: 5 }, (_, i) => Y0 + (Y1 - Y0) * i / 4);
  yt.forEach(v => { const y = h - pad.b - (v - Y0) / (Y1 - Y0) * (h - pad.t - pad.b); g += `<line x1="${pad.l}" x2="${w - pad.r}" y1="${y}" y2="${y}" stroke="#1b2640"/><text x="${pad.l - 6}" y="${y + 4}" text-anchor="end">${ylog ? '1e' + v : (+v.toFixed(2))}</text>`; });
  const xt = xlog ? [] : Array.from({ length: 6 }, (_, i) => X0 + (X1 - X0) * i / 5);
  if (xlog) for (let e = Math.ceil(X0); e <= Math.floor(X1); e++) xt.push(e);
  xt.forEach(v => { const x = pad.l + (v - X0) / Math.max(X1 - X0, 1e-12) * (w - pad.l - pad.r); g += `<line y1="${pad.t}" y2="${h - pad.b}" x1="${x}" x2="${x}" stroke="#1b2640"/><text x="${x}" y="${h - pad.b + 15}" text-anchor="middle">${xlog ? Math.round(10 ** v) : Math.round(v * 10) / 10}</text>`; });
  if (vline !== null) g += `<line x1="${sx(vline)}" x2="${sx(vline)}" y1="${pad.t}" y2="${h - pad.b}" stroke="#fbbf24" stroke-dasharray="4 4"/>`;
  series.forEach(s => {
    const d = s.pts.map((p, i) => (i ? 'L' : 'M') + sx(p[0]).toFixed(1) + ' ' + sy(p[1]).toFixed(1)).join('');
    g += `<path d="${d}" fill="none" stroke="${s.color}" stroke-width="2"/>`;
    if (s.dots) s.pts.forEach(p => { g += `<circle cx="${sx(p[0])}" cy="${sy(p[1])}" r="3.5" fill="${s.color}"/>`; });
  });
  marks.forEach(mk => { g += `<circle cx="${sx(mk.x)}" cy="${sy(mk.y)}" r="5" fill="none" stroke="${mk.color}" stroke-width="2"/><text x="${sx(mk.x) + (sx(mk.x) > w - 120 ? -8 : 8)}" y="${sy(mk.y) - 8}" text-anchor="${sx(mk.x) > w - 120 ? 'end' : 'start'}" style="fill:${mk.color}">${esc(mk.label)}</text>`; });
  g += `<text x="${(w + pad.l) / 2}" y="${h - 4}" text-anchor="middle">${esc(xlabel)}</text><text transform="translate(12 ${h / 2}) rotate(-90)" text-anchor="middle">${esc(ylabel)}</text>`;
  const legend = series.filter(s => s.name).map((s, i) => `<text x="${w - pad.r - 6}" y="${pad.t + 14 + i * 14}" text-anchor="end" style="fill:${s.color}">${esc(s.name)}</text>`).join('');
  return `<svg class="chart" viewBox="0 0 ${w} ${h}" width="100%" style="max-width:${w}px">${g}${legend}</svg>`;
}

// ---------- tabs ----------
function mkTable(heads, rows, opts = {}) {
  const left = opts.left || [0];
  return `<table class="dt"><thead><tr>${heads.map((x, i) => `<th class="${left.includes(i) ? 'l' : ''}">${x}</th>`).join('')}</tr></thead><tbody>${rows.join('')}</tbody></table>`;
}
function genChecks(R, m) {
  return genLimitChecks(R, m).map(c => ['critical', t('pal_gen') + ' ' + m.gens[c.gen].name, t('al_' + c.kind, { p: f(c.value, 2), s: f(c.value, 2), l: f(c.limit, 2) })]);
}
function alertList(R, m) {
  const [lo, hi] = VLIM(), A = S.alert, out = [];
  m.buses.forEach((b, i) => {
    const v = R.vm[i];
    if (v < lo) out.push(['critical', t('bus') + ' ' + b.name, t('al_under', { v: f(v, 4) })]);
    else if (v > hi) out.push(['critical', t('bus') + ' ' + b.name, t('al_over', { v: f(v, 4) })]);
    else if (v < A.vmlo) out.push(['marginal', t('bus') + ' ' + b.name, t('al_under', { v: f(v, 4) })]);
    else if (v > A.vmhi) out.push(['marginal', t('bus') + ' ' + b.name, t('al_over', { v: f(v, 4) })]);
  });
  m.branches.forEach((br, k) => {
    if (!br.on || !(br.rate > 0)) return;
    const pct = 100 * R.flows[k].s / br.rate, nm = bname(m, br.from) + ' → ' + bname(m, br.to);
    if (pct >= 100) out.push(['critical', nm, t('al_load', { p: pct.toFixed(1) })]);
    else if (pct >= A.lmarg) out.push(['marginal', nm, t('al_load', { p: pct.toFixed(1) })]);
  });
  genChecks(R, m).forEach(x => out.push(x));
  Object.keys(R.qLimited).forEach(i => out.push(['marginal', t('bus') + ' ' + m.buses[i].name, t('al_qlim', { l: R.qLimited[i] })]));
  return out;
}
function profileHTML(R, m) {
  const [lo, hi] = VLIM(), A = S.alert, n = m.buses.length, w = 760, rowH = 15, h = n * rowH + 26, x0 = 80, lo0 = Math.min(0.9, ...R.vm) - 0.01, hi0 = Math.max(1.1, ...R.vm) + 0.01;
  const X = v => x0 + (v - lo0) / (hi0 - lo0) * (w - x0 - 40);
  let o = `<svg viewBox="0 0 ${w} ${h}" class="profile" role="img" aria-label="${t('profile')}">`;
  [[lo, '#ef4444'], [hi, '#ef4444'], [A.vmlo, '#f59e0b'], [A.vmhi, '#f59e0b'], [1, '#64748b']].forEach(([v, c]) => { o += `<line x1="${X(v)}" y1="14" x2="${X(v)}" y2="${h - 6}" stroke="${c}" stroke-dasharray="4 3" stroke-width="1"/><text x="${X(v)}" y="10" font-size="9" text-anchor="middle" fill="${c}">${v}</text>`; });
  m.buses.forEach((b, i) => {
    const v = R.vm[i], bad = v < lo || v > hi, marg = !bad && (v < A.vmlo || v > A.vmhi), y = 20 + i * rowH;
    o += `<text x="${x0 - 6}" y="${y + 10}" font-size="10" text-anchor="end" fill="#93a1ba">${esc(b.name)}</text><rect x="${Math.min(X(1), X(v))}" y="${y + 2}" width="${Math.max(2, Math.abs(X(v) - X(1)))}" height="9" rx="2" fill="${bad ? '#ef4444' : marg ? '#f59e0b' : '#38bdf8'}"/><text x="${X(v) + (v >= 1 ? 4 : -4)}" y="${y + 10}" font-size="9" text-anchor="${v >= 1 ? 'start' : 'end'}" fill="#cbd5e1" font-family="ui-monospace,monospace">${f(v, 4)}</text>`;
  });
  return o + '</svg>';
}
function alertsHTML(R, m) {
  const a = alertList(R, m), nc = a.filter(x => x[0] === 'critical').length, nm = a.length - nc;
  const sum = `<p class="note"><b>${t('al_summary', { c: nc, m: nm })}</b> · ${t('generation')} ${f(R.pGen.reduce((x, y) => x + y, 0), 2)} MW / ${f(R.qGen.reduce((x, y) => x + y, 0), 2)} Mvar · ${t('load')} ${f(R.totalLoad, 2)} MW · ${t('losses')} ${f(R.totalLoss, 3)} MW / ${f(R.totalLossQ, 3)} Mvar</p>`;
  if (!a.length) return sum + `<p class="note">${t('al_none')}</p>`;
  return sum + mkTable([t('al_level'), t('al_element'), t('al_what')], a.map(x => `<tr><td class="l"><span class="chip ${x[0] === 'critical' ? 'islanded' : 'violations'}">${t('al_' + x[0])}</span></td><td class="l">${esc(x[1])}</td><td class="l">${x[2]}</td></tr>`), { left: [0, 1, 2] });
}
function resultsHTML(R, m, forReport) {
  if (!R) return `<p class="note">${t('fail', { why: esc(whyText(S.err || 'x')) })}</p>`;
  const busRows = m.buses.map((b, i) => `<tr ${!forReport && isSel('bus', i) ? 'class="sel"' : ''}><td>${esc(b.name)}</td><td class="l">${t(b.type)}${i in R.qLimited ? ' (' + R.qLimited[i] + ')' : ''}</td><td>${f(R.vm[i], 4)}</td><td>${f(R.va[i], 3)}</td><td>${f(R.pGen[i], 2)}</td><td>${f(R.qGen[i], 2)}</td><td>${f(R.loadP ? R.loadP[i] : b.pd, 2)}</td><td>${f(R.loadQ ? R.loadQ[i] : b.qd, 2)}</td></tr>`);
  const sum = k => m.buses.reduce((a, b, i) => a + (k === 'pg' ? R.pGen[i] : k === 'qg' ? R.qGen[i] : k === 'pd' ? (R.loadP ? R.loadP[i] : b.pd) : (R.loadQ ? R.loadQ[i] : b.qd)), 0);
  busRows.push(`<tr><td><b>${t('total')}</b></td><td></td><td></td><td></td><td><b>${f(sum('pg'), 2)}</b></td><td><b>${f(sum('qg'), 2)}</b></td><td><b>${f(sum('pd'), 2)}</b></td><td><b>${f(sum('qd'), 2)}</b></td></tr>`);
  const maxS = Math.max(0, ...R.flows.map(x => x.s));
  const brRows = m.branches.map((br, k) => { const fl = R.flows[k]; const load = br.rate > 0 ? (100 * fl.s / br.rate).toFixed(0) + '%' : (maxS > 0 ? (100 * fl.s / maxS).toFixed(0) + '%*' : '-');
    return `<tr><td>${esc(bname(m, br.from))} → ${esc(bname(m, br.to))}${br.on ? '' : ' (out)'}</td><td>${f(fl.pf, 2)}</td><td>${f(fl.qf, 2)}</td><td>${f(fl.pt, 2)}</td><td>${f(fl.qt, 2)}</td><td>${f(fl.loss, 3)}</td><td>${f(fl.s, 1)}</td><td>${load}</td></tr>`; });
  brRows.push(`<tr><td><b>${t('total')}</b></td><td></td><td></td><td></td><td></td><td><b>${f(R.totalLoss, 3)}</b></td><td></td><td></td></tr>`);
  const hasRate = m.branches.some(b => b.rate > 0);
  return `<h3>${t('alerts')}</h3>${alertsHTML(R, m)}${forReport ? '' : `<h3>${t('profile')}</h3>${profileHTML(R, m)}`}<div class="grid2"><div>${mkTable([t('bus'), t('type'), t('col_v'), t('col_ang'), t('col_pg'), t('col_qg'), t('col_pd'), t('col_qd')], busRows)}</div>` +
    `<div>${mkTable([t('line'), t('col_pf'), t('col_qf'), t('col_pt'), t('col_qt'), t('col_loss'), t('col_s'), t('col_load')], brRows)}${hasRate ? '' : `<p class="note">* ${t('legend_l_rel')}</p>`}</div></div>`;
}

// colored matrix
function heatCell(v, maxAbs) {
  if (v === 0) return '#111a2e';
  const u = Math.min(1, Math.log10(1 + 9 * Math.abs(v) / maxAbs));
  return v > 0 ? `rgba(248,113,113,${0.12 + 0.75 * u})` : `rgba(96,165,250,${0.12 + 0.75 * u})`;
}
function matrixHTML(rowLabels, colLabels, M, { digits = 2, numbers = true } = {}) {
  const maxAbs = Math.max(1e-12, ...M.flatMap(r => Array.from(r, Math.abs)));
  let h = '<div class="matscroll"><table class="mat"><tr><th></th>' + colLabels.map(c => `<th>${c}</th>`).join('') + '</tr>';
  M.forEach((row, i) => {
    h += `<tr><th>${rowLabels[i]}</th>` + Array.from(row).map((v, j) => `<td title="${esc(rowLabels[i])} / ${esc(colLabels[j])} = ${(+v).toPrecision(5)}" style="background:${heatCell(v, maxAbs)}">${numbers ? (Math.abs(v) < 1e-9 ? '·' : (+v).toFixed(digits)) : '&nbsp;'}</td>`).join('') + '</tr>';
  });
  return h + '</table></div>';
}
function ybusHTML(m) {
  const { G, B } = buildYbus(m);
  const n = m.buses.length, names = m.buses.map(b => esc(b.name));
  const maxAbs = Math.max(1e-12, ...G.flatMap(r => Array.from(r, Math.abs)), ...B.flatMap(r => Array.from(r, Math.abs)));
  const show = n <= 14;
  let h = '<div class="matscroll"><table class="mat"><tr><th></th>' + names.map(c => `<th>${c}</th>`).join('') + '</tr>';
  for (let i = 0; i < n; i++) {
    h += `<tr><th>${names[i]}</th>`;
    for (let j = 0; j < n; j++) {
      const g = G[i][j], b = B[i][j], mag = Math.hypot(g, b);
      const u = mag === 0 ? 0 : Math.min(1, Math.log10(1 + 9 * mag / Math.hypot(maxAbs, maxAbs)));
      h += `<td title="Y(${names[i]},${names[j]}) = ${g.toPrecision(5)} ${b < 0 ? '-' : '+'} j${Math.abs(b).toPrecision(5)} pu" style="background:${mag === 0 ? '#111a2e' : `rgba(56,189,248,${0.1 + 0.6 * u})`}">${show ? (mag === 0 ? '·' : `${g.toFixed(1)}<br>${b < 0 ? '-' : '+'}j${Math.abs(b).toFixed(1)}`) : '&nbsp;'}</td>`;
    }
    h += '</tr>';
  }
  return h + '</table></div>';
}

function stepHTML() {
  const m = S.scn;
  let res;
  try { res = solve(m, { method: S.method, qLimits: S.qLimits }); } catch (e) { S.stepRes = null; return `<p class="note">${t('fail', { why: esc(whyText(String(e.message))) })}</p>`; }
  S.stepRes = res;
  const me = S.method, tr = res.trace, N = tr.length - 1;
  S.stepIter = Math.max(0, Math.min(S.stepIter, N));
  const k = S.stepIter, st = tr[k], n = m.buses.length;
  const names = m.buses.map(b => esc(b.name));
  const pvpq = tr[0].pvpq, pq = tr[0].pq;
  const lastIter = tr[N].iter;
  let h = `<p class="note">${t('step_intro')} ${t('step_what_' + me)}</p>`;
  h += `<div class="steps"><button id="st-prev">◀ ${t('prev')}</button><button id="st-play">${S.playing ? '❚❚ ' + t('pause') : '▶ ' + t('play')}</button><button id="st-next">${t('next')} ▶</button>` +
    `<input type="range" id="st-range" min="0" max="${N}" value="${k}"><b>${t('iter')} ${st.iter} / ${lastIter}</b><span style="color:var(--muted)">${t('max_mis')} ${st.err.toExponential(2)} pu</span></div>`;
  h += `<div class="stepcard"><h4>${t('st_ybus_t')}</h4><p>${t('st_ybus')}</p>${ybusHTML(m)}</div>`;
  h += `<div class="stepcard"><h4>${t('st_state_t', { k: st.iter })}</h4><p>${st.iter === 0 ? t('st_state0') : t('st_state', { k: st.iter })}</p>` +
    mkTable([t('bus'), t('type'), 'V (pu)', 'θ (deg)'], m.buses.map((b, i) => `<tr><td>${names[i]}</td><td class="l">${t(b.type)}</td><td>${f(st.vm[i], 5)}</td><td>${f(st.va[i] * 180 / Math.PI, 4)}</td></tr>`)) + '</div>';
  const tol = 1e-8;
  const { G, B } = buildYbus(m);
  const Pc = new Array(n).fill(0), Qc = new Array(n).fill(0);
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) { const th = st.va[i] - st.va[j]; Pc[i] += st.vm[i] * st.vm[j] * (G[i][j] * Math.cos(th) + B[i][j] * Math.sin(th)); Qc[i] += st.vm[i] * st.vm[j] * (G[i][j] * Math.sin(th) - B[i][j] * Math.cos(th)); }
  const dp = pvpq.map(i => ((m.buses[i].genOn ? m.buses[i].pg : 0) - m.buses[i].pd) / m.baseMVA - Pc[i]);
  const dq = pq.map(i => ((m.buses[i].genOn ? m.buses[i].qg : 0) - m.buses[i].qd) / m.baseMVA - Qc[i]);
  const mx = Math.max(1e-12, ...dp.map(Math.abs), ...dq.map(Math.abs));
  const bars = (labels, vals, kind, scale = mx) => labels.map((lb, i) => { const v = vals[i], w = Math.min(50, Math.abs(v) / scale * 50); return `<div class="barrow"><span>${kind} ${lb}</span><div class="track"><div class="fill" style="background:${v >= 0 ? '#f87171' : '#60a5fa'};left:${v >= 0 ? 50 : 50 - w}%;width:${w}%"></div></div><span>${v.toExponential(2)}</span></div>`; }).join('');
  h += `<div class="stepcard"><h4>${t('st_mis_t')}</h4><p>${t('st_mis', { base: m.baseMVA, tol: tol.toExponential(0) })}</p><div class="grid2"><div>${bars(pvpq.map(i => names[i]), dp, 'ΔP')}</div><div>${bars(pq.map(i => names[i]), dq, 'ΔQ')}</div></div></div>`;
  if (me === 'newton') {
    if (st.J) {
      const lab = pvpq.map(i => 'Δθ ' + names[i]).concat(pq.map(i => 'ΔV ' + names[i]));
      const rl = pvpq.map(i => 'P ' + names[i]).concat(pq.map(i => 'Q ' + names[i]));
      h += `<div class="stepcard"><h4>${t('st_jac_t')} (${st.J.length} × ${st.J.length})</h4><p>${t('st_jac')}</p>${matrixHTML(rl, lab, st.J, { digits: 1, numbers: st.J.length <= 13 })}</div>`;
      const dxs = Math.max(1e-12, ...st.dx.map(Math.abs));
      h += `<div class="stepcard"><h4>${t('st_dx_t')}</h4><p>${t('st_dx')}</p><div class="grid2"><div>${bars(pvpq.map(i => names[i]), st.dx.slice(0, pvpq.length), 'Δθ', dxs)}</div><div>${bars(pq.map(i => names[i]), st.dx.slice(pvpq.length), 'ΔV', dxs)}</div></div></div>`;
    } else h += `<div class="stepcard"><h4>✔ ${t('st_done')}</h4></div>`;
  } else if (me === 'fast_decoupled') {
    if (st.dth) {
      const bp = res.extra.bp, bpp = res.extra.bpp;
      h += `<div class="stepcard"><h4>${t('st_bp_t')}</h4><p>${t('st_bp')}</p><div class="grid2"><div><b>B' (${bp.length}×${bp.length})</b>${matrixHTML(pvpq.map(i => names[i]), pvpq.map(i => names[i]), bp, { digits: 1, numbers: bp.length <= 13 })}</div>` +
        `<div><b>B'' (${bpp.length}×${bpp.length})</b>${bpp.length ? matrixHTML(pq.map(i => names[i]), pq.map(i => names[i]), bpp, { digits: 1, numbers: bpp.length <= 13 }) : ''}</div></div></div>`;
      const sc = Math.max(1e-12, ...st.dth.map(Math.abs), ...st.dv.map(Math.abs));
      h += `<div class="stepcard"><h4>${t('st_fd_t')}</h4><p>${t('st_fd')}</p><div class="grid2"><div>${bars(pvpq.map(i => names[i]), st.dth, 'Δθ', sc)}</div><div>${bars(pq.map(i => names[i]), st.dv, 'ΔV', sc)}</div></div></div>`;
    } else h += `<div class="stepcard"><h4>✔ ${t('st_done')}</h4></div>`;
  } else {
    const prev = k > 0 ? tr[k - 1] : null;
    if (prev) {
      const dv = pvpq.map(i => st.vm[i] - prev.vm[i]), da = pvpq.map(i => (st.va[i] - prev.va[i]) * 180 / Math.PI);
      const sc = Math.max(1e-12, ...dv.map(Math.abs));
      const sa = Math.max(1e-12, ...da.map(Math.abs));
      h += `<div class="stepcard"><h4>${t('st_gs_t')}</h4><p>${t('st_gs')}</p>${st.iter - prev.iter > 1 ? `<p>${t('st_gs_skip', { n: st.iter - prev.iter })}</p>` : ''}<div class="grid2"><div>${bars(pvpq.map(i => names[i]), dv, 'ΔV', sc)}</div><div>${bars(pvpq.map(i => names[i]), da, 'Δθ°', sa)}</div></div></div>`;
    } else h += `<div class="stepcard"><h4>${t('st_gs_t')}</h4><p>${t('st_gs')}</p></div>`;
    if (k === N) h += `<div class="stepcard"><h4>✔ ${t('st_done')}</h4></div>`;
  }
  const pts = res.history.map((e, i) => [i, Math.max(e, 1e-16)]);
  h += `<div class="stepcard"><h4>${t('st_conv')}</h4><p>${t(me === 'newton' ? 'st_quad' : me === 'fast_decoupled' ? 'st_lin_fd' : 'st_lin_gs')}</p>${chart({ series: [{ pts, color: '#38bdf8', dots: N < 40 }], ylog: true, xlabel: t('iter'), ylabel: 'max |Δ| (pu)', vline: st.iter, w: 560, h: 240 })}</div>`;
  return h;
}

function methodsHTML() {
  const m = S.scn;
  const rows = [], series = [];
  const colors = { newton: '#38bdf8', fast_decoupled: '#a3e635', gauss_seidel: '#fbbf24' };
  let ref = null;
  S.meth = {};
  METHODS.forEach(me => {
    const t0 = performance.now();
    let r = null, err = null;
    try { r = solve(m, { method: me, qLimits: S.qLimits }); } catch (e) { err = e.message; }
    const dt = performance.now() - t0;
    if (me === 'newton') ref = r;
    S.meth[me] = r;
    if (r) {
      const dv = ref ? Math.max(...r.vm.map((v, i) => Math.abs(v - ref.vm[i]))) : 0;
      rows.push(`<tr><td class="l"><span style="color:${colors[me]}">●</span> ${t(me)}</td><td>${r.iterations}</td><td>${dt.toFixed(1)}</td><td>${r.history[r.history.length - 1].toExponential(1)}</td><td>${dv.toExponential(1)}</td></tr>`);
      series.push({ name: t(me), pts: r.history.map((e, i) => [i + 1, Math.max(e, 1e-16)]), color: colors[me] });
    } else rows.push(`<tr><td class="l"><span style="color:${colors[me]}">●</span> ${t(me)}</td><td colspan="4" class="l">${t('m_fail')}: ${esc(whyText(err))}</td></tr>`);
  });
  return `<p class="note">${t('m_intro')}</p><div class="grid2"><div>${mkTable([t('method'), t('m_iter'), t('m_time'), t('m_final'), t('m_dv')], rows)}</div><div><h3>${t('m_chart')}</h3>${series.length ? chart({ series, xlog: true, ylog: true, xlabel: t('m_x'), ylabel: t('m_y'), w: 560, h: 300 }) : ''}</div></div>`;
}

function n1HTML() {
  const m = S.model;
  const base = S.lam === 1 && !S.outage ? m : cloneModel(m);
  const data = nMinus1(scenarioBase(), { vmin: S.n1.vmin, vmax: S.n1.vmax, method: S.method, qLimits: S.qLimits });
  S.n1.data = data;
  const ok = data.filter(d => d.status === 'ok').length, bad = data.filter(d => d.status === 'violations').length, ng = data.length - ok - bad;
  const hasRate = m.branches.some(b => b.rate > 0);
  const nameOf = d => (d.kind === 'line' ? t('n1_line', { x: esc(d.element) }) : t('n1_gen', { x: esc(d.element) }));
  const rows = data.map((d, i) => `<tr class="click" data-n1="${i}"><td class="l">${nameOf(d)}</td><td class="l"><span class="chip ${d.status}">${t('n1_' + d.status)}</span></td><td>${d.vmin === null ? '-' : f(d.vmin, 4) + ' (' + esc(d.vminBus) + ')'}</td><td>${d.loss === null ? '-' : f(d.loss, 2)}</td><td class="l">${d.violations.map(v => esc(v.bus) + ' ' + f(v.v, 3)).concat(d.overloads.map(o => esc(o.line) + ' ' + o.pct.toFixed(0) + '%')).join(', ')}</td><td><button data-show="${i}">${t('n1_show')}</button></td></tr>`);
  return `<p class="note">${t('n1_intro', { rated: hasRate ? t('n1_rated') : '' })}</p>` +
    `<div class="steps"><label>${t('n1_vmin')} <input type="number" id="n1-vmin" step="0.01" value="${S.n1.vmin}" style="width:80px"></label><label>${t('n1_vmax')} <input type="number" id="n1-vmax" step="0.01" value="${S.n1.vmax}" style="width:80px"></label><b>${t('n1_summary', { ok, n: data.length, bad, ng })}</b></div>` +
    mkTable([t('n1_elem'), t('n1_status'), t('n1_lowest'), t('col_loss'), t('n1_viol'), ''], rows, { left: [0, 1, 4] });
}
function scResult() {
  const base = scenarioBase();
  let all;
  try { all = shortCircuit(base, { c: S.sc.c, std: S.sc.std }); } catch (e) { return { err: e.message }; }
  if (!Number.isInteger(S.sc.bus) || !base.buses[S.sc.bus]) { let w = 0; all.forEach((r, i) => { if (r.ik3 > all[w].ik3) w = i; }); S.sc.bus = w; }
  const four = {};
  try { FAULTS.forEach(tp => { four[tp] = faultAt(base, { c: S.sc.c, bus: S.sc.bus, type: tp, std: S.sc.std, rf: S.sc.rf, xf: S.sc.xf }); }); } catch (e) { return { err: e.message }; }
  return { all, four, F: four[S.sc.type] || four['3ph'] };
}
const FAULTS = ['3ph', '3phg', '1ph', '2ph', '2phg'];
const kpi = (label, value, unit, sub) => `<div class="kpi"><span>${label}</span><b>${value}<i>${unit}</i></b>${sub ? `<em>${sub}</em>` : ''}</div>`;
const deg = c => (Math.atan2(c[1], c[0]) * 180 / Math.PI);

// Sequence networks of the fault: Z1, Z2, Z0 seen from the bus and how the fault type connects them.
function seqSVG(F) {
  const zb = F.kv * F.kv / S.model.baseMVA;
  const col = { 1: '#38bdf8', 2: '#a3e635', 0: '#fbbf24' };
  const ohm = z => f(Math.hypot(...z) * zb, 3) + ' Ω';
  const box = (x, y, m) => `<rect x="${x}" y="${y}" width="140" height="64" rx="9" fill="#0e1730" stroke="${col[m]}" stroke-width="2.2"/>` +
    `<text x="${x + 70}" y="${y + 27}" text-anchor="middle" font-size="18" font-weight="700" fill="${col[m]}">Z${m}</text>` +
    `<text x="${x + 70}" y="${y + 49}" text-anchor="middle" font-size="13.5" fill="#cbd5e1" font-family="ui-monospace,monospace">${ohm(F['z' + m])}</text>`;
  const w = (x1, y1, x2, y2, c = '#94a3b8', wd = 2.2) => `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${c}" stroke-width="${wd}"/>`;
  const src = (x, y) => `<circle cx="${x}" cy="${y}" r="18" fill="#0b1220" stroke="#e2e8f0" stroke-width="2.2"/><text x="${x}" y="${y + 6}" text-anchor="middle" font-size="14" fill="#e2e8f0">E</text>`;
  const gnd = (x, y) => w(x, y, x, y + 22, '#f87171', 2.4) + `<path d="M${x - 13} ${y + 22} L${x + 13} ${y + 22} M${x - 8} ${y + 29} L${x + 8} ${y + 29} M${x - 3} ${y + 36} L${x + 3} ${y + 36}" stroke="#f87171" stroke-width="2.4" fill="none"/>`;
  const lab = (x, y, txt, c = '#e2e8f0', size = 15) => `<text x="${x}" y="${y}" text-anchor="middle" font-size="${size}" fill="${c}" font-weight="600">${txt}</text>`;
  const iLbl = (x, y, txt, c) => `<text x="${x}" y="${y}" text-anchor="middle" font-size="14" fill="${c}" font-family="ui-monospace,monospace">${txt}</text>`;
  let g = '';
  if (S.sc.type === '3ph' || S.sc.type === '3phg') {
    g += src(60, 120) + w(78, 120, 150, 120) + box(150, 88, 1) + w(290, 120, 700, 120) + gnd(700, 120);
    g += iLbl(470, 108, 'I1 = ' + f(F.seq.i1, 2) + ' kA', col[1]) + lab(470, 200, 'I2 = I0 = 0', '#64748b');
  } else if (S.sc.type === '1ph') {
    g += src(50, 120) + w(68, 120, 110, 120) + box(110, 88, 1) + w(250, 120, 285, 120) + box(285, 88, 2) + w(425, 120, 460, 120) + box(460, 88, 0) + w(600, 120, 720, 120) + gnd(720, 120);
    g += iLbl(205, 76, 'I1 = ' + f(F.seq.i1, 2) + ' kA', col[1]) + iLbl(385, 76, 'I2 = ' + f(F.seq.i2, 2) + ' kA', col[2]) + iLbl(565, 76, 'I0 = ' + f(F.seq.i0, 2) + ' kA', col[0]);
    g += lab(400, 200, 'les trois réseaux en série', '#94a3b8', 14);
  } else if (S.sc.type === '2ph') {
    g += src(50, 120) + w(68, 120, 110, 120) + box(110, 88, 1) + w(250, 120, 400, 120) + gnd(400, 120) + w(400, 120, 520, 120) + box(520, 88, 2) + w(660, 120, 720, 120) + w(720, 120, 720, 240) + w(720, 240, 50, 240) + w(50, 240, 50, 138);
    g += iLbl(325, 108, 'I1 = ' + f(F.seq.i1, 2) + ' kA', col[1]) + iLbl(590, 108, 'I2 = ' + f(F.seq.i2, 2) + ' kA', col[2]) + lab(400, 290, 'réseaux 1 et 2 en série, I0 = 0', '#94a3b8', 14);
  } else {
    g += src(60, 60) + w(78, 60, 150, 60) + w(150, 60, 150, 260) + w(150, 60, 300, 60) + box(300, 28, 1) + w(440, 60, 700, 60);
    g += w(150, 160, 300, 160) + box(300, 128, 2) + w(440, 160, 700, 160);
    g += w(150, 260, 300, 260) + box(300, 228, 0) + w(440, 260, 700, 260);
    g += w(700, 60, 700, 260) + w(700, 160, 760, 160) + gnd(760, 160);
    g += iLbl(590, 48, 'I1 = ' + f(F.seq.i1, 2) + ' kA', col[1]) + iLbl(590, 148, 'I2 = ' + f(F.seq.i2, 2) + ' kA', col[2]) + iLbl(590, 248, 'I0 = ' + f(F.seq.i0, 2) + ' kA', col[0]);
  }
  const hh = (S.sc.type === '2ph' || S.sc.type === '2phg') ? 310 : 235;
  return `<div class="seqscroll"><svg viewBox="0 0 880 ${hh}" class="seq" role="img" aria-label="sequence networks">${g}</svg></div>`;
}

function seqEqs(F) {
  const zf = (S.sc.rf || 0) + (S.sc.xf || 0) > 0;
  const e = {
    '3ph': [`I1 = c / (Z1${zf ? ' + Zf' : ''})`, 'I2 = I0 = 0'],
    '3phg': [`I1 = c / (Z1${zf ? ' + Zf' : ''})`, 'I2 = I0 = 0 : courants équilibrés, le chemin de terre ne porte rien'],
    '2ph': [`I1 = −I2 = c / (Z1 + Z2${zf ? ' + Zf' : ''})`, 'I0 = 0'],
    '1ph': [zf ? 'I1 = I2 = I0 = c / (Z1 + Z2 + Z0 + 3Zf)' : 'I1 = I2 = I0 = c / (Z1 + Z2 + Z0)'],
    '2phg': zf ? ['I1 = c / (Z1 + Z2·(Z0+3Zf) / (Z2+Z0+3Zf))', 'I2 = −I1 · (Z0+3Zf) / (Z2+Z0+3Zf)', 'I0 = −I1 · Z2 / (Z2+Z0+3Zf)']
      : ['I1 = c / (Z1 + Z2·Z0 / (Z2 + Z0))', 'I2 = −I1 · Z0 / (Z2 + Z0)', 'I0 = −I1 · Z2 / (Z2 + Z0)'],
  }[S.sc.type] || [];
  return e.map(x => `<div class="formula">${x}</div>`).join('') +
    `<div class="formula">I1 = ${f(F.seq.i1, 3)} kA · I2 = ${f(F.seq.i2, 3)} kA · I0 = ${f(F.seq.i0, 3)} kA</div>` +
    `<div class="formula">Ia = I0 + I1 + I2 = ${f(F.phase[0], 3)} kA · Ib = ${f(F.phase[1], 3)} kA · Ic = ${f(F.phase[2], 3)} kA</div>`;
}

function scReport() {
  const m = S.model, R = scResult();
  if (R.err) { toast(t('sc_nosrc')); return; }
  const { four, F } = R, std = S.sc.std === 'ansi' ? t('std_ansi') : t('std_iec');
  const rep = $('#report'), holder = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  holder.setAttribute('viewBox', '0 0 1000 620'); renderDiagram(holder, 'light', false);
  const rows = FAULTS.map(tp => { const f4 = four[tp]; return `<tr><td>${t('sc_' + tp)}</td><td>${f(f4.phase[0], 3)}</td><td>${f(f4.phase[1], 3)}</td><td>${f(f4.phase[2], 3)}</td><td>${f(f4.ik, 3)}</td><td>${f(f4.ip, 3)}</td></tr>`; }).join('');
  let h = `<h1>${t('rep_title')}</h1><p>${t('rep_case')}: <b>${esc(m.name || S.caseName)}</b> · ${t('rep_date')}: ${new Date().toISOString().slice(0, 10)}</p>`;
  h += `<table class="fill"><tr><td>${t('rep_name')}</td><td></td><td>${t('rep_group')}</td><td></td></tr></table>`;
  h += `<h2>${t('rep_case_params')}</h2><table><tr><td>${t('rep_std')}</td><td>${std}</td><td>${t('sc_c')}</td><td>${S.sc.std === 'ansi' ? '1,00' : f(S.sc.c, 2)}</td></tr>` +
    `<tr><td>${t('base_mva')}</td><td>${f(m.baseMVA, 0)}</td><td>${t('base_kv')}</td><td>${f(m.baseKV, 0)}</td></tr>` +
    `<tr><td>${t('sc_pick')}</td><td>${esc(F.bus)}</td><td>${t('rep_method')}</td><td>${S.sc.std === 'ansi' ? t('rep_ansi_method') : t('rep_iec_method')}</td></tr></table>`;
  h += `<h2>${t('rep_net')}</h2><div class="netmap"><svg viewBox="0 0 1000 620">${holder.innerHTML}</svg></div>`;
  h += `<h2>${t('rep_faults')}</h2><table><tr><th>${t('sc_type')}</th><th>Ia (kA)</th><th>Ib (kA)</th><th>Ic (kA)</th><th>Ik'' (kA)</th><th>ip (kA)</th></tr>${rows}</table>`;
  h += `<h2>${t('sc_ztitle')}</h2><table><tr><td>Z1</td><td>${f(F.z1[0], 4)} + j${f(F.z1[1], 4)} pu</td><td>${f(Math.hypot(...F.z1) * F.kv ** 2 / m.baseMVA, 3)} ohm</td></tr>` +
    `<tr><td>Z2</td><td>${f(F.z2[0], 4)} + j${f(F.z2[1], 4)} pu</td><td>${f(Math.hypot(...F.z2) * F.kv ** 2 / m.baseMVA, 3)} ohm</td></tr>` +
    `<tr><td>Z0</td><td>${f(F.z0[0], 4)} + j${f(F.z0[1], 4)} pu</td><td>${f(Math.hypot(...F.z0) * F.kv ** 2 / m.baseMVA, 3)} ohm</td></tr></table>`;
  h += `<h2>${t('sc_contrib')} — ${t('sc_' + S.sc.type)}</h2><table><tr><th>${t('pal_gen')}</th><th>${t('bus')}</th><th>kA</th><th>%</th></tr>` +
    F.contributions.map(c => `<tr><td>${esc(c.name)}</td><td>${esc(c.bus)}</td><td>${f(c.max, 3)}</td><td>${f(100 * c.max / F.ik, 1)}</td></tr>`).join('') + `</table>`;
  h += `<h2>${t('sc_all')}</h2><table><tr><th>${t('bus')}</th><th>kV</th><th>Ik3''</th><th>ip</th><th>Sk'' (MVA)</th><th>Ik2''</th><th>Ik1''</th><th>Ik2E''</th><th>R/X</th></tr>` +
    R.all.map(r => `<tr><td>${esc(r.bus)}</td><td>${f(r.kv, 0)}</td><td>${f(r.ik3, 3)}</td><td>${f(r.ip3, 3)}</td><td>${f(r.sk3, 0)}</td><td>${f(r.ik2, 3)}</td><td>${f(r.ik1, 3)}</td><td>${f(r.ik2e, 3)}</td><td>${f(r.rx, 3)}</td></tr>`).join('') + `</table>`;
  h += `<p>${t('rep_footer')} — github.com/iliasskjaja/newton-raphson-load-flow</p>`;
  rep.innerHTML = h;
  setTimeout(() => window.print(), 60);
}

function scHTML() {
  const m = S.model, R = scResult();
  if (R.err) return `<p class="note">${t('sc_nosrc')}</p>`;
  const { all, four, F } = R, zb = F.kv * F.kv / m.baseMVA;
  const busOpts = m.buses.map((b, i) => `<option value="${i}" ${i === S.sc.bus ? 'selected' : ''}>${esc(b.name)}${/\d\s*kV/i.test(b.name) ? '' : ' (' + f(b.kv || m.baseKV, 0) + ' kV)'}</option>`).join('');
  const typeBtn = FAULTS.map(tp => `<button data-type="${tp}" class="${S.sc.type === tp ? 'on' : ''}">${t('sc_' + tp)}</button>`).join('');
  const kA = x => f(x, 3);
  let h = `<p class="note">${t('sc_intro')}${S.sc.std === 'ansi' ? ' ' + t('sc_ansi_note') : ''}</p>
    <div class="steps">
      <label>${t('sc_pick')} <select id="sc-bus">${busOpts}</select></label>
      <label>${t('sc_type')} <span class="seg" id="sc-type">${typeBtn}</span></label>
      <label>${t('sc_std')} <select id="sc-std"><option value="iec" ${S.sc.std !== 'ansi' ? 'selected' : ''}>${t('std_iec')}</option><option value="ansi" ${S.sc.std === 'ansi' ? 'selected' : ''}>${t('std_ansi')}</option></select></label>
      ${S.sc.std === 'ansi' ? '' : `<label>${t('sc_c')} <select id="sc-c"><option value="1.1" ${S.sc.c === 1.1 ? 'selected' : ''}>1.10 (${t('sc_max')})</option><option value="1" ${S.sc.c === 1 ? 'selected' : ''}>1.00 (${t('sc_min')})</option></select></label>`}
      <label>Rf (ohm) <input type="number" id="sc-rf" step="0.01" min="0" value="${S.sc.rf || 0}" style="width:78px"></label>
      <label>Xf (ohm) <input type="number" id="sc-xf" step="0.01" min="0" value="${S.sc.xf || 0}" style="width:78px"></label>
      <button id="sc-csv" class="ghost">${t('sc_csv')}</button>
      <button id="sc-report" class="ghost">${t('sc_report')}</button>
    </div>
    <div class="kpis">
      ${kpi(t('sc_ik'), kA(F.ik), 'kA', `${t('sc_type')}: ${t('sc_' + S.sc.type)}`)}
      ${kpi(t('sc_ip'), kA(F.ip), 'kA', S.sc.std === 'ansi' ? '1,6 × Ik (ANSI)' : `kappa = ${f(F.kappa, 3)}`)}
      ${kpi(t('sc_skk'), f(F.sk, 0), 'MVA', `Un = ${f(F.kv, 0)} kV`)}
      ${kpi(t('sc_z1'), f(Math.hypot(...F.z1) * zb, 3), 'ohm', `R/X = ${f(F.rx, 3)}`)}
    </div>
    <h3>${t('sc_seq_title')}</h3>
    <div class="seqwrap">${seqSVG(F)}<div class="seqeq">${seqEqs(F)}</div></div>
    <div class="grid2">
      <div><h3>${t('sc_ztitle')}</h3>${mkTable([t('bus'), 'pu', 'ohm'], [
        `<tr><td class="l">${t('sc_z1')}</td><td>${f(F.z1[0], 4)} + j${f(F.z1[1], 4)}</td><td>${f(Math.hypot(...F.z1) * zb, 3)}</td></tr>`,
        `<tr><td class="l">${t('sc_z2')}</td><td>${f(F.z2[0], 4)} + j${f(F.z2[1], 4)}</td><td>${f(Math.hypot(...F.z2) * zb, 3)}</td></tr>`,
        `<tr><td class="l">${t('sc_z0')}</td><td>${f(F.z0[0], 4)} + j${f(F.z0[1], 4)}</td><td>${f(Math.hypot(...F.z0) * zb, 3)}</td></tr>`,
      ])}</div>
      <div><h3>${t('sc_phase')}</h3>${mkTable(['', 'kA', t('sc_angle'), t('sc_share')], ['a', 'b', 'c'].map((ph, i) =>
        `<tr><td class="l">I${ph}</td><td>${kA(F.phase[i])}</td><td>${f(deg(F.pu[i]), 1)}&deg;</td><td>${f(100 * F.phase[i] / Math.max(...F.phase), 0)} %</td></tr>`))}</div>
    </div>
    <h3>${t('sc_contrib')}</h3>${mkTable([t('pal_gen'), t('bus'), 'kA', t('sc_share')], F.contributions.map(c =>
      `<tr><td class="l">${esc(c.name)}</td><td class="l">${esc(c.bus)}</td><td><b>${kA(c.max)}</b></td><td>${f(100 * c.max / F.ik, 1)} %</td></tr>`))}
    ${scCompare(four)}
    <h3>${t('sc_all')}</h3>${mkTable([t('bus'), 'kV', "Ik3'' (kA)", 'ip (kA)', "Sk'' (MVA)", "Ik2'' (kA)", "Ik1'' (kA)", "Ik2E'' (kA)", 'R/X'],
      all.map((r, i) => `<tr class="click" data-scbus="${i}" style="${i === S.sc.bus ? 'outline:1px solid #f87171;outline-offset:-1px' : ''}"><td class="l">${esc(r.bus)}</td><td>${f(r.kv, 0)}</td><td>${kA(r.ik3)}</td><td>${kA(r.ip3)}</td><td>${f(r.sk3, 1)}</td><td>${kA(r.ik2)}</td><td>${kA(r.ik1)}</td><td>${kA(r.ik2e)}</td><td>${f(r.rx, 3)}</td></tr>`))}
    <p class="note">${t('sc_note2')} ${t('sc_click')}</p>`;
  return h;
}

function scCompare(four) {
  const ref = (S.cases[S.caseName] || {}).etap_reference;
  if (!ref || S.sc.std === 'ansi') return '';
  const rows = FAULTS.map(tp => {
    const r = ref[tp]; if (!r) return '';
    const d = 100 * (four[tp].ik - r) / r;
    const col = Math.abs(d) < 2 ? '#86efac' : Math.abs(d) < 10 ? '#fde68a' : '#fca5a5';
    return `<tr><td class="l">${t('sc_' + tp)}</td><td>${f(four[tp].ik, 3)}</td><td>${f(r, 3)}</td><td style="color:${col}">${d > 0 ? '+' : ''}${f(d, 1)} %</td></tr>`;
  }).join('');
  const big = Math.abs(100 * (four['1ph'].ik - (ref['1ph'] || 1)) / (ref['1ph'] || 1)) > 20;
  return `<h3>${t('sc_cmp')}</h3>` + mkTable([t('sc_type'), `${t('sc_studio')} (kA)`, `${t('sc_etap')} (kA)`, t('sc_cmp_delta')], [rows]) +
    `<p class="note">${t('sc_cmp_note')}${big ? ' ' + t('sc_neutral_note') : ''}</p>`;
}
function scCSV() {
  const R = scResult(); if (R.err) { toast(t('sc_nosrc')); return; }
  const { all, four, F } = R, m = S.model, q = x => '"' + String(x).replace(/"/g, '""') + '"';
  const lines = [];
  lines.push([t('sc_csv_head'), m.name || S.caseName, S.sc.std === 'ansi' ? 'ANSI' : 'IEC 60909', 'c=' + (S.sc.std === 'ansi' ? 1 : S.sc.c)].map(q).join(','));
  lines.push('');
  lines.push([t('sc_all')].map(q).join(','));
  lines.push(['Bus', 'kV', "Ik3'' (kA)", 'ip (kA)', "Sk'' (MVA)", "Ik2'' (kA)", "Ik1'' (kA)", "Ik2E'' (kA)", 'R/X'].map(q).join(','));
  all.forEach(r => lines.push([r.bus, r.kv, r.ik3.toFixed(4), r.ip3.toFixed(4), r.sk3.toFixed(1), r.ik2.toFixed(4), r.ik1.toFixed(4), r.ik2e.toFixed(4), r.rx.toFixed(4)].map(q).join(',')));
  lines.push('');
  lines.push([t('sc_phase') + ' - ' + F.bus + ' - ' + t('sc_' + S.sc.type)].map(q).join(','));
  lines.push(['Phase', 'I (kA)', 'angle (deg)'].map(q).join(','));
  ['a', 'b', 'c'].forEach((ph, i) => lines.push(['I' + ph, F.phase[i].toFixed(4), (Math.atan2(F.pu[i][1], F.pu[i][0]) * 180 / Math.PI).toFixed(2)].map(q).join(',')));
  lines.push('');
  lines.push([t('sc_contrib')].map(q).join(','));
  lines.push([t('pal_gen'), t('bus'), 'kA', '%'].map(q).join(','));
  F.contributions.forEach(c => lines.push([c.name, c.bus, c.max.toFixed(4), (100 * c.max / F.ik).toFixed(2)].map(q).join(',')));
  lines.push('');
  lines.push([t('rep_case_params')].map(q).join(','));
  FAULTS.forEach(tp => lines.push([t('sc_' + tp), four[tp].ik.toFixed(4), four[tp].ip.toFixed(4)].map(q).join(',')));
  download('court-circuit_' + (m.name || S.caseName).replace(/[^\w-]+/g, '_') + '.csv', 'text/csv;charset=utf-8', '\ufeff' + lines.join('\r\n'));
}

function bindSc() {
  const sel = $('#sc-bus'); if (sel) sel.onchange = () => { S.sc.bus = +sel.value; renderTab(); renderDiagram($('#diagram')); };
  const c = $('#sc-c'); if (c) c.onchange = () => { S.sc.c = +c.value; renderTab(); };
  const sd = $('#sc-std'); if (sd) sd.onchange = () => { S.sc.std = sd.value; renderTab(); };
  const rf = $('#sc-rf'); if (rf) rf.onchange = () => { S.sc.rf = Math.max(0, +rf.value || 0); renderTab(); };
  const xf = $('#sc-xf'); if (xf) xf.onchange = () => { S.sc.xf = Math.max(0, +xf.value || 0); renderTab(); };
  const rp = $('#sc-report'); if (rp) rp.onclick = () => scReport();
  const cs = $('#sc-csv'); if (cs) cs.onclick = () => scCSV();
  document.querySelectorAll('#sc-type button').forEach(b => { b.onclick = () => { S.sc.type = b.dataset.type; renderTab(); }; });
  document.querySelectorAll('[data-scbus]').forEach(r => { r.onclick = () => { S.sc.bus = +r.dataset.scbus; renderTab(); renderDiagram($('#diagram')); }; });
}
function protResult() {
  const m = S.model;
  if (!m.branches.some(b => b.prot && b.prot.in > 0)) return { none: true };
  try {
    const flows = S.res ? S.res.flows.map(f2 => f2.s) : null;
    return coordination(m, { c: S.sc.c, std: S.sc.std, flows });
  } catch (e) { return { err: e.message }; }
}

function tcChart(rows, imax) {
  const W = 720, H = 360, L = 62, R = 14, T = 14, B = 42;
  const x0 = 10, x1 = Math.max(1e4, imax * 2), y0 = 0.01, y1 = 1e4;
  const X = i => L + (Math.log10(i) - Math.log10(x0)) / (Math.log10(x1) - Math.log10(x0)) * (W - L - R);
  const Y = t => H - B - (Math.log10(Math.max(t, y0)) - Math.log10(y0)) / (Math.log10(y1) - Math.log10(y0)) * (H - T - B);
  const cols = ['#38bdf8', '#a3e635', '#fbbf24', '#f472b6', '#c084fc', '#22d3ee'];
  let g = '';
  for (let d = Math.log10(x0); d <= Math.log10(x1) + 1e-9; d++) { const x = X(Math.pow(10, d)); g += `<line x1="${x}" y1="${T}" x2="${x}" y2="${H - B}" stroke="#1e2a45"/><text x="${x}" y="${H - B + 14}" text-anchor="middle" font-size="10" fill="#93a1ba">${Math.pow(10, d) >= 1000 ? (Math.pow(10, d) / 1000) + 'k' : Math.pow(10, d)}</text>`; }
  for (let d = Math.log10(y0); d <= Math.log10(y1) + 1e-9; d++) { const y = Y(Math.pow(10, d)); g += `<line x1="${L}" y1="${y}" x2="${W - R}" y2="${y}" stroke="#1e2a45"/><text x="${L - 6}" y="${y + 3}" text-anchor="end" font-size="10" fill="#93a1ba">${Math.pow(10, d)}</text>`; }
  g += `<text x="${(L + W - R) / 2}" y="${H - 6}" text-anchor="middle" font-size="11" fill="#93a1ba">${t('prot_x')}</text><text x="14" y="${(T + H - B) / 2}" text-anchor="middle" font-size="11" fill="#93a1ba" transform="rotate(-90 14 ${(T + H - B) / 2})">${t('prot_y')}</text>`;
  rows.forEach((d, n) => {
    const col = cols[n % cols.length], pts = curvePoints(d.br.prot, x1).map(([i, tt]) => `${X(i).toFixed(1)},${Y(tt).toFixed(1)}`).join(' ');
    g += `<polyline points="${pts}" fill="none" stroke="${col}" stroke-width="2.2"/>`;
    const fx = X(d.ifault), ty = d.t === null ? null : Y(d.t);
    g += `<line x1="${fx}" y1="${T}" x2="${fx}" y2="${H - B}" stroke="${col}" stroke-dasharray="4 4" stroke-opacity=".7"/>`;
    if (ty !== null) g += `<circle cx="${fx}" cy="${ty}" r="4.5" fill="${col}"/>`;
    g += `<text x="${Math.min(fx + 4, W - 150)}" y="${T + 12 + 13 * n}" font-size="10.5" fill="${col}" font-family="ui-monospace,monospace">${esc(d.name)}</text>`;
  });
  return `<svg viewBox="0 0 ${W} ${H}" class="tcc">${g}</svg>`;
}

function protHTML() {
  const R = protResult();
  if (R.none) return `<p class="note">${t('prot_intro')}</p><p class="note"><b>${t('prot_empty')}</b></p>`;
  if (R.err) return `<p class="note">${t('fail', { why: esc(whyText(R.err)) })}</p>`;
  const rows = R.rows, imax = Math.max(...rows.map(d => d.ifault), 1000);
  const body = rows.map(d => `<tr><td class="l">${esc(d.name)}</td><td>${f(d.br.prot.in, 0)}</td><td class="l">${t('curve_' + (d.br.prot.curve || 'SI'))}</td><td>${d.iload === null ? '-' : f(d.iload, 0)}</td><td>${f(d.ifault / 1000, 3)}</td><td>${d.t === null ? '-' : (d.t < 0.1 ? f(d.t * 1000, 0) + ' ms' : f(d.t, 2) + ' s')}</td><td>${d.upDev ? esc(d.upDev.name) : '-'}</td><td>${d.upT === null ? '-' : f(d.upT, 2) + ' s'}</td><td class="l"><span class="chip ${d.status === 'ok' ? 'ok' : 'violations'}">${t('prot_' + d.status)}</span></td></tr>`);
  return `<p class="note">${t('prot_intro')}</p>` +
    `<div class="tccwrap">${tcChart(rows, imax)}</div>` + mkTable([t('prot_dev'), 'In (A)', t('prot_curve'), t('prot_iload'), "Ik3'' (kA)", t('prot_t'), t('prot_up'), t('prot_upt'), t('prot_state')], body, { left: [0, 2, 8] }) +
    `<p class="note">${t('prot_note2')}</p>`;
}

function stabHTML() {
  const m = S.model;
  const gens = m.gens.filter(g => g.on);
  if (gens.length < 2) return `<p class="note">${t('stab_intro')}</p><p class="note"><b>${t('stab_need')}</b></p>`;
  if (!Number.isInteger(S.stab.bus) || !m.buses[S.stab.bus]) { const c0 = (S.cases[S.caseName] || {}).stab; const bi = c0 ? m.buses.findIndex(b => String(b.name) === String(c0.bus)) : -1; S.stab.bus = bi >= 0 ? bi : m.buses.length - 1; if (c0 && c0.tclear) S.stab.tclear = c0.tclear; }
  const busOpts = m.buses.map((b, i) => `<option value="${i}" ${i === S.stab.bus ? 'selected' : ''}>${esc(b.name)}</option>`).join('');
  let h = `<p class="note">${t('stab_intro')}</p><div class="steps"><label>${t('sc_pick')} <select id="stab-bus">${busOpts}</select></label>` +
    `<label>${t('stab_tc')} <input type="number" id="stab-tc" step="0.01" min="0.01" max="2" value="${S.stab.tclear}" style="width:90px"></label>` +
    `<button id="stab-run">${t('stab_run')}</button><button id="stab-cct" class="ghost">${t('stab_cct')}</button></div>`;
  const r = S.stab.res;
  if (S.stab.err) h += `<p class="note">${t('fail', { why: esc(whyText(S.stab.err)) })}</p>`;
  if (r) {
    const colors = ['#38bdf8', '#a3e635', '#fbbf24', '#f472b6'];
    const series = r.gens.map((g, k) => ({ name: m.gens.filter(x => x.on)[k].name, pts: r.trace.map(p => [p.t, p.d[k]]), color: colors[k % 4] }));
    h += chart({ series, xlabel: t('stab_x'), ylabel: t('stab_y'), w: 720, h: 340, marks: [{ x: r.tclear, y: 0, color: '#f87171', label: t('stab_clear') }] });
    h += `<p class="note"><b class="chip ${r.stable ? 'ok' : 'violations'}">${r.stable ? t('stab_stable') : t('stab_unstable')}</b> ${t('stab_slip')} ${f(r.maxSlip, 0)}&deg; · ${t('stab_tc')} ${f(r.tclear, 2)} s` +
      (S.stab.cct !== null ? ` · ${t('stab_cct_val')} <b>${f(S.stab.cct, 3)} s</b>` : '') + `</p>`;
    h += `<p class="note">${t('stab_model')}</p>`;
  }
  return h;
}
function bindStab() {
  const b = $('#stab-bus'); if (b) b.onchange = () => { S.stab.bus = +b.value; S.stab.res = null; S.stab.cct = null; renderTab(); };
  const tc = $('#stab-tc'); if (tc) tc.onchange = () => { S.stab.tclear = Math.max(0.01, +tc.value || 0.15); S.stab.res = null; S.stab.cct = null; renderTab(); };
  const run = $('#stab-run'); if (run) run.onclick = () => { S.stab.err = null; S.stab.cct = null; try { S.stab.res = swing(S.model, { bus: S.stab.bus, tclear: S.stab.tclear }); } catch (e) { S.stab.err = e.message; S.stab.res = null; } renderTab(); };
  const cct = $('#stab-cct'); if (cct) cct.onclick = () => { S.stab.err = null; try { S.stab.cct = criticalTime(S.model, { bus: S.stab.bus, hi: 3 }); S.stab.res = swing(S.model, { bus: S.stab.bus, tclear: S.stab.tclear }); } catch (e) { S.stab.err = e.message; } renderTab(); };
}

function startHTML() {
  const m = S.model, motors = m.gens.map((g, k) => [g, k]).filter(([g]) => g.on && g.im);
  let h = `<p class="note">${t('start_intro')}</p>`;
  if (!motors.length) return h + `<p class="note"><b>${t('start_none')}</b></p>`;
  if (S.start.gen === null || !motors.some(([, k]) => k === S.start.gen)) S.start.gen = motors[0][1];
  const opts = motors.map(([g, k]) => `<option value="${k}" ${k === S.start.gen ? 'selected' : ''}>${esc(g.name)}</option>`).join('');
  let r = null, err = null;
  try { r = motorStart(m, { gen: S.start.gen }); } catch (e) { err = e.message; }
  h += `<div class="steps"><label>${t('start_motor')} <select id="start-gen">${opts}</select></label><label>${t('start_vmin')} <input type="number" id="start-vmin" step="1" min="50" max="100" value="${f(S.start.vmin * 100, 0)}" style="width:80px"> %</label></div>`;
  if (err) return h + `<p class="note">${t('fail', { why: esc(whyText(err)) })}</p>`;
  const ok = r.v >= S.start.vmin;
  h += `<div class="kpis">` +
    `${kpi(t('start_istart'), f(r.istart, 0), 'A', t('start_ratio') + ' ' + f(r.ratio, 2) + ' ×')}` +
    `${kpi(t('start_v'), f(r.v, 4), 'pu', t('start_dip') + ' ' + f(100 * r.dip, 1) + ' %')}` +
    `${kpi(t('start_zlr'), f(r.zlr, 2), 'ohm', t('im_s') + ' ' + f(r.S, 2) + ' MVA')}` +
    `${kpi(t('start_torque'), r.torque === null ? '-' : f(100 * r.torque, 0), '%', r.torque === null ? t('start_no_slip') : t('start_of_rated'))}</div>`;
  h += `<p class="note"><b class="chip ${ok ? 'ok' : 'violations'}">${ok ? t('start_ok') : t('start_low')}</b> ${t('start_verdict', { v: f(r.v, 3), lim: f(S.start.vmin, 2) })}</p>`;
  h += mkTable([t('bus'), 'kV', t('start_before'), t('start_during'), t('start_dip')], r.dips.map(d => `<tr><td class="l">${esc(d.bus)}</td><td>${f(d.kv, 0)}</td><td>${f(1, 4)}</td><td>${f(d.v, 4)}</td><td>${f(100 * d.dip, 1)} %</td></tr>`));
  return h + `<p class="note">${t('start_note')}</p>`;
}

function earthHTML() {
  const E = S.earth;
  const r = earthing(E);
  const fldE = (label, key, step) => `<label class="fld"><span>${label}</span><input data-e="${key}" type="number" step="${step || 'any'}" value="${E[key]}"></label>`;
  let h = `<p class="note">${t('earth_intro')}</p><div class="grid2"><div>`;
  h += `<h3>${t('earth_soil')}</h3>` + selectFldE(t('earth_kind'), 'kind', [['rod', t('earth_rod')], ['wire', t('earth_wire')]], E.kind);
  h += fldE(t('earth_rho'), 'rho', 10) + fldE(t('earth_L'), 'L', 0.5) + fldE(t('earth_d'), 'd', 0.001) + fldE(t('earth_h'), 'h', 0.1);
  h += `<h3>${t('earth_fault')}</h3>` + fldE(t('earth_i'), 'i', 100) + fldE(t('earth_ts'), 'ts', 0.05);
  h += `<h3>${t('earth_surface')}</h3>` + fldE(t('earth_rhos'), 'rhoS', 100) + fldE(t('earth_cs'), 'cs', 0.05);
  h += `</div><div>`;
  if (r.err) h += `<p class="note">${t('earth_bad')}</p>`;
  else {
    h += `<h3>${t('earth_result')}</h3>` + kv([[t('earth_R'), f(r.R, 2) + ' ohm'], [t('earth_gpr'), f(r.gpr, 0) + ' V'],
      [t('earth_touch'), f(r.touch, 0) + ' V'], [t('earth_lim_touch'), f(r.limTouch, 0) + ' V'],
      [t('earth_step'), f(r.step, 0) + ' V'], [t('earth_lim_step'), f(r.limStep, 0) + ' V']]);
    h += `<p class="note"><b class="chip ${r.okTouch ? 'ok' : 'violations'}">${r.okTouch ? t('earth_ok_t') : t('earth_bad_t')}</b> <b class="chip ${r.okStep ? 'ok' : 'violations'}">${r.okStep ? t('earth_ok_s') : t('earth_bad_s')}</b></p>`;
    h += `<p class="note">${t('earth_note')}</p>`;
  }
  return h + `</div></div>`;
}
const selectFldE = (label, key, opts, cur) => `<label class="fld"><span>${label}</span><select data-e="${key}">${opts.map(([v, n]) => `<option value="${v}" ${String(v) === String(cur) ? 'selected' : ''}>${esc(n)}</option>`).join('')}</select></label>`;
function bindStart() {
  const g = $('#start-gen'); if (g) g.onchange = () => { S.start.gen = +g.value; renderTab(); };
  const v = $('#start-vmin'); if (v) v.onchange = () => { S.start.vmin = Math.max(0.5, Math.min(1, (+v.value || 80) / 100)); renderTab(); };
}
function bindEarth() {
  document.querySelectorAll('#tabbody [data-e]').forEach(el => { el.onchange = () => { const k = el.dataset.e; const val = el.tagName === 'SELECT' ? el.value : parseFloat(el.value); if (val === '' || Number.isNaN(val)) return; S.earth[k] = val; renderTab(); }; });
}

function relHTML() {
  const R = reliability(S.model);
  let h = `<p class="note">${t('rel_intro')}</p>`;
  if (R.err) return h + `<p class="note">${t('fail', { why: esc(whyText(R.err)) })}</p>`;
  if (!R.sumN) return h + `<p class="note"><b>${t('rel_empty')}</b></p>`;
  h += `<div class="kpis">${kpi('SAIFI', f(R.saifi, 3), t('rel_per_year'), t('rel_cust_n') + ' ' + f(R.sumN, 0))}${kpi('SAIDI', f(R.saidi, 2), t('rel_h_year'), 'CAIDI ' + f(R.caidi, 2) + ' h')}${kpi('ASAI', f(100 * R.asai, 3), '%', t('rel_avail'))}</div>`;
  h += mkTable([t('bus'), t('rel_cust_n'), t('rel_lambda'), t('rel_u'), t('rel_asai')], R.rows.map(r => `<tr><td class="l">${esc(r.bus)}</td><td>${f(r.cust, 0)}</td><td>${f(r.lam, 3)}</td><td>${f(r.U, 2)}</td><td>${f(100 * r.asai, 3)} %</td></tr>`));
  return h + `<p class="note">${t('rel_note')}</p>`;
}
function unbHTML() {
  const m = S.model;
  let h = `<p class="note">${t('unb_intro')}</p>`;
  let R;
  try { R = unbalanced(m); } catch (e) { return h + `<p class="note">${t('fail', { why: t('unb_noconv') })}</p>`; }
  if (!R.buses.length) return h + `<p class="note"><b>${t('unb_empty')}</b></p>`;
  const all = R.buses.flatMap(b => b.phases.map(p => p.vm));
  const worst = Math.max(...R.buses.map(b => b.vneg));
  h += `<div class="kpis">${kpi(t('unb_maxvuf'), f(worst, 2), '%', t('unb_vuf_lim'))}${kpi(t('unb_vmin'), f(Math.min(...all), 4), 'pu', '')}${kpi(t('unb_iter'), String(R.iterations), '', '')}</div>`;
  const rows = R.buses.map(b => {
    const v = b.phases.map(p => f(p.vm, 4)).join('</td><td>'), a = b.phases.map(p => f(p.va, 2)).join('</td><td>');
    const cls = b.vneg > 2 ? ' class="bad"' : (b.vneg > 1 ? ' class="warn"' : '');
    return `<tr><td class="l">${esc(b.bus)}</td><td>${v}</td><td>${a}</td><td${cls}><b>${f(b.vneg, 2)}</b></td></tr>`;
  });
  h += mkTable([t('unb_bus'), 'Va', 'Vb', 'Vc', '∠a (°)', '∠b (°)', '∠c (°)', t('unb_vuf')], rows);
  return h + `<p class="note">${t('unb_note')}</p><p class="note">${t('unb_trafo')}</p>`;
}
function bindRel() { document.querySelectorAll('#tabbody [data-rel]').forEach(el => { el.onchange = () => { const [kind, i, k] = el.dataset.rel.split(':'); const tgt = kind === 'bus' ? S.model.buses[+i] : S.model.branches[+i]; const v = parseFloat(el.value); if (Number.isNaN(v)) return; tgt[k] = v; pushHistory(); recompute(); }; }); }

function opfHTML() {
  const m = S.model, dv = m.gens.map((g, k) => k).filter(k => m.gens[k].on && m.gens[k].cost);
  let h = `<p class="note">${t('opf_intro')}</p>`;
  if (!dv.length) return h + `<p class="note">${t('opf_none')}</p>`;
  const r = S.opf;
  h += `<p class="acts"><button id="opf-run">${t('opf_run')}</button> ${r && r.ok ? `<button id="opf-apply">${t('opf_apply')}</button>` : ''}</p>`;
  if (r && !r.ok) h += `<p class="note">${t('opf_fail_' + r.why)}</p>`;
  const rows = dv.map(k => {
    const g = m.gens[k], c = g.cost, inc = r && r.ok ? (c.b || 0) + 2 * (c.c || 0) * r.p[k] : null;
    return `<tr><td class="l">${esc(g.name)}</td><td class="l">${g.mode === 'slack' ? t('mode_slack') : g.mode}</td><td>${Number.isFinite(g.pmin) ? f(g.pmin, 1) : '-'}</td><td>${Number.isFinite(g.pmax) ? f(g.pmax, 1) : '-'}</td><td>${f(g.mode === 'slack' && S.res ? S.res.pGen[g.bus] - m.gens.filter((o, q) => q !== k && o.on && o.bus === g.bus && o.mode !== 'slack').reduce((s, o) => s + o.p, 0) : g.p, 2)}</td>` +
      (r && r.ok ? `<td><b>${f(r.p[k], 2)}</b></td><td>${f(inc, 3)}</td><td class="l">${r.active[k] ? r.active[k] : (g.mode === 'slack' ? t('opf_balance') : '')}</td>` : '<td></td><td></td><td></td>') + '</tr>';
  });
  h += mkTable([t('pal_gen'), t('mode'), 'Pmin', 'Pmax', t('opf_now'), t('opf_opt'), t('opf_ic'), t('opf_status')], rows);
  if (r && r.ok) {
    h += `<p class="note"><b>${t('opf_cost_now')}: ${f(r.startCost, 2)} $/h · ${t('opf_cost_opt')}: ${f(r.cost, 2)} $/h · ${t('opf_saving')}: ${f(r.startCost - r.cost, 2)} $/h</b> · ${t('losses')} ${f(r.loss, 3)} MW · ${r.iterations} ${t('opf_iter')}</p>`;
    if (r.slack.violated) h += `<p class="note">${t('opf_slack_viol', { p: f(r.slack.p, 2) })}</p>`;
  }
  return h + `<p class="note">${t('opf_note')}</p>`;
}
function bindOpf() {
  const run = $('#opf-run'), ap = $('#opf-apply');
  if (run) run.onclick = () => { S.opf = economicDispatch(scenarioBase(), { qLimits: S.qLimits }); renderTab(); };
  if (ap) ap.onclick = () => { const r = S.opf; if (!r || !r.ok) return; r.dispatched.forEach(k => { S.model.gens[k].p = +r.p[k].toFixed(4); }); S.opf = null; commit(); renderTab(); };
}
function pvHTML() {
  const m0 = scenarioBase(), m = flatten(m0);
  withOutage(m0);
  let cur;
  try { cur = loadingMargin(m0, { method: S.method, scaleGeneration: S.lamGen }); } catch (e) { return `<p class="note">${t('fail', { why: esc(whyText(String(e.message))) })}</p>`; }
  S.pv = cur;
  const pqIdx = m.buses.map((b, i) => i).filter(i => m.buses[i].type === 'pq');
  if (S.pvBus === null || !m.buses[S.pvBus]) {
    let worst = pqIdx[0] || 0; const last = cur.points[cur.points.length - 1].vm;
    pqIdx.forEach(i => { if (last[i] < last[worst]) worst = i; });
    S.pvBus = worst;
  }
  const i = S.pvBus, pts = cur.points.map(p => [p.lambda * cur.baseLoad, p.vm[i]]);
  const nose = pts[pts.length - 1];
  const sel = m.buses.map((b, j) => `<option value="${j}" ${j === i ? 'selected' : ''}>${esc(b.name)}</option>`).join('');
  return `<p class="note">${t('pv_intro')}</p><div class="steps"><label>${t('pv_bus')} <select id="pv-bus">${sel}</select></label><b>${t('pv_margin', { lam: cur.maxLambda.toFixed(3), mw: (cur.maxLambda * cur.baseLoad).toFixed(1) })}</b></div>` +
    chart({ series: [{ pts, color: '#38bdf8', dots: true }], xlabel: t('pv_x'), ylabel: t('pv_y'), w: 720, h: 340, marks: [{ x: pts[0][0], y: pts[0][1], color: '#a3e635', label: t('pv_base') }, { x: nose[0], y: nose[1], color: '#f87171', label: 'λ = ' + cur.maxLambda.toFixed(3) }] }) + `<p class="note">${t('pv_note')}</p>`;
}

let tabTimer = null;
function renderTab() {
  const body = $('#tabbody');
  document.querySelectorAll('#tabs button').forEach(b => b.classList.toggle('on', b.dataset.tab === S.tab));
  if (S.tab !== 'step' && S.playing) stopPlay();
  const heavy = S.tab === 'n1' || S.tab === 'pv' || S.tab === 'methods' || S.tab === 'sc';
  const draw = () => {
    if (S.err && S.tab !== 'results' && S.tab !== 'sc') { body.innerHTML = `<p class="note">${t('fail', { why: esc(whyText(S.err)) })}</p>`; return; }
    const sc = body.scrollTop;
    if (S.tab === 'results') body.innerHTML = resultsHTML(S.res, S.scn, false);
    else if (S.tab === 'step') { body.innerHTML = stepHTML(); bindStep(); renderDiagram($('#diagram')); }
    else if (S.tab === 'methods') body.innerHTML = methodsHTML();
    else if (S.tab === 'n1') { body.innerHTML = n1HTML(); bindN1(); }
    else if (S.tab === 'sc') { body.innerHTML = scHTML(); bindSc(); renderDiagram($('#diagram')); }
    else if (S.tab === 'opf') { body.innerHTML = opfHTML(); bindOpf(); }
    else if (S.tab === 'prot') { body.innerHTML = protHTML(); }
    else if (S.tab === 'stab') { body.innerHTML = stabHTML(); bindStab(); }
    else if (S.tab === 'start') { body.innerHTML = startHTML(); bindStart(); }
    else if (S.tab === 'earth') { body.innerHTML = earthHTML(); bindEarth(); }
    else if (S.tab === 'rel') { body.innerHTML = relHTML(); bindRel(); }
    else if (S.tab === 'unb') { body.innerHTML = unbHTML(); }
    else if (S.tab === 'pv') { body.innerHTML = pvHTML(); const sel = $('#pv-bus'); if (sel) sel.onchange = () => { S.pvBus = +sel.value; renderTab(); }; }
    body.scrollTop = sc;
  };
  clearTimeout(tabTimer);
  if (heavy) tabTimer = setTimeout(draw, 120); else draw();
}
function bindStep() {
  const N = S.stepRes ? S.stepRes.trace.length - 1 : 0;
  const go = k => { S.stepIter = Math.max(0, Math.min(N, k)); renderTab(); };
  $('#st-prev').onclick = () => { stopPlay(); go(S.stepIter - 1); };
  $('#st-next').onclick = () => { stopPlay(); go(S.stepIter + 1); };
  $('#st-range').oninput = e => { stopPlay(); go(+e.target.value); };
  $('#st-play').onclick = () => { if (S.playing) { stopPlay(); renderTab(); return; } if (S.stepIter >= N) S.stepIter = 0; S.playing = setInterval(() => { if (S.stepIter >= N) { stopPlay(); renderTab(); return; } S.stepIter++; renderTab(); }, 900); renderTab(); };
}
function stopPlay() { if (S.playing) { clearInterval(S.playing); S.playing = null; } }
function bindN1() {
  const upd = () => { const a = parseFloat($('#n1-vmin').value), b = parseFloat($('#n1-vmax').value); if (a > 0 && b > a) { S.n1.vmin = a; S.n1.vmax = b; renderTab(); renderBanner(); renderDiagram($('#diagram')); } };
  $('#n1-vmin').onchange = upd; $('#n1-vmax').onchange = upd;
  document.querySelectorAll('[data-show]').forEach(bt => bt.onclick = e => {
    e.stopPropagation(); const d = S.n1.data[+bt.dataset.show];
    if (d.status === 'islanded' || d.status === 'no_convergence') { S.outage = { kind: d.kind, index: d.index }; recompute(); return; }
    S.outage = { kind: d.kind, index: d.index }; recompute();
  });
}

// ---------- import / export ----------
function download(name, mime, data) {
  const blob = data instanceof Blob ? data : new Blob([data], { type: mime });
  const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = name; document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}
function exportCSV() {
  const R = S.res, m = S.scn; if (!R) return;
  const q = s => '"' + String(s).replace(/"/g, '""') + '"';
  let c = 'bus,type,vm_pu,angle_deg,p_gen_mw,q_gen_mvar,p_load_mw,q_load_mvar\n';
  m.buses.forEach((b, i) => { c += [q(b.name), b.type, R.vm[i].toFixed(6), R.va[i].toFixed(5), R.pGen[i].toFixed(4), R.qGen[i].toFixed(4), b.pd, b.qd].join(',') + '\n'; });
  c += '\nfrom,to,in_service,p_from_mw,q_from_mvar,p_to_mw,q_to_mvar,loss_mw,s_mva\n';
  m.branches.forEach((br, k) => { const fl = R.flows[k]; c += [q(m.buses[br.from].name), q(m.buses[br.to].name), br.on ? 1 : 0, fl.pf.toFixed(4), fl.qf.toFixed(4), fl.pt.toFixed(4), fl.qt.toFixed(4), fl.loss.toFixed(5), fl.s.toFixed(3)].join(',') + '\n'; });
  download('loadflow_results.csv', 'text/csv', c);
}
function exportPNG() {
  const svg = $('#diagram').cloneNode(true);
  svg.setAttribute('xmlns', 'http://www.w3.org/2000/svg'); svg.setAttribute('width', 2000); svg.setAttribute('height', 1240);
  const bg = document.createElementNS('http://www.w3.org/2000/svg', 'rect'); bg.setAttribute('width', 1000); bg.setAttribute('height', 620); bg.setAttribute('fill', '#0a1122'); svg.insertBefore(bg, svg.firstChild);
  const url = URL.createObjectURL(new Blob([new XMLSerializer().serializeToString(svg)], { type: 'image/svg+xml' }));
  const img = new Image();
  img.onload = () => { const c = document.createElement('canvas'); c.width = 2000; c.height = 1240; c.getContext('2d').drawImage(img, 0, 0); c.toBlob(b => download('one_line_diagram.png', 'image/png', b)); URL.revokeObjectURL(url); };
  img.src = url;
}
function exportPDF() {
  const R = S.res; const rep = $('#report');
  const holder = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); holder.setAttribute('viewBox', '0 0 1000 620');
  renderDiagram(holder, 'light', false);
  let h = `<h1>${t('report_title')}</h1><p>${t('report_case')}: <b>${esc(S.model.name)}</b> · ${t('method')}: ${t(S.method)} · ${t('report_date')}: ${new Date().toISOString().slice(0, 10)}${S.lam !== 1 ? ' · ' + t('load_mult') + ' ' + S.lam.toFixed(2) + '×' : ''}</p>`;
  h += `<p>${S.err ? esc(t('fail', { why: whyText(S.err) })) : t('conv', { n: R.iterations, m: t(S.method), e: R.history[R.history.length - 1].toExponential(1) }) + ' · ' + t('losses') + ' ' + f(R.totalLoss, 3) + ' MW'}</p>`;
  h += `<svg viewBox="0 0 1000 620">${holder.innerHTML}</svg>`;
  h += resultsHTML(R, S.scn, true).replace(/<div class="grid2">|<\/div><\/div>/g, m => (m === '</div></div>' ? '</div>' : '')).replace(/<h3>/g, '<h2>');
  if (S.n1.data) h += `<h2>N-1</h2><p>${t('n1_summary', { ok: S.n1.data.filter(d => d.status === 'ok').length, n: S.n1.data.length, bad: S.n1.data.filter(d => d.status === 'violations').length, ng: S.n1.data.filter(d => d.status !== 'ok' && d.status !== 'violations').length })}</p>`;
  h += `<h2>${t('sources')}</h2><p>${t('source_text')}</p><p>github.com/iliasskjaja/newton-raphson-load-flow</p>`;
  rep.innerHTML = h;
  setTimeout(() => window.print(), 50);
}
async function importFile(file) {
  const text = await file.text();
  try {
    let m;
    if (file.name.toLowerCase().endsWith('.m')) m = parseMatpower(text, file.name.replace(/\.m$/i, ''));
    else m = modelFromCase(JSON.parse(text));
    layoutIfMissing(m);
    setModel(m, 'custom');
  } catch (e) { alert('Import failed: ' + e.message); }
}

// ---------- case loading ----------
async function loadCase(name) {
  if (!S.cases[name]) {
    const r = await fetch(`cases/${name}.json`); S.cases[name] = await r.json();
  }
  const m = modelFromCase(S.cases[name]);
  layoutIfMissing(m);
  setModel(m, name);
}
function setModel(m, name) {
  S.model = m; S.caseName = name; S.sel = []; S.outage = null; S.lam = 1; $('#lam').value = 1; $('#lam-val').textContent = '1.00';
  S.n1.vmin = m.vmin || 0.95; S.n1.vmax = m.vmax || 1.05;
  S.hist = [snapshot()]; S.histIdx = 0; S.pvBus = null; S.stepIter = 0; stopPlay();
  const sc0 = (S.cases[name] || {}).sc;
  S.sc = { c: sc0 && sc0.c ? sc0.c : 1.1, type: (sc0 && sc0.type) || '3ph', bus: null, std: (sc0 && sc0.std) || 'iec', rf: (sc0 && sc0.rf) || 0, xf: (sc0 && sc0.xf) || 0 };
  if (sc0 && sc0.bus) { const bi = m.buses.findIndex(b => String(b.name) === String(sc0.bus) || String(b.id) === String(sc0.bus)); if (bi >= 0) S.sc.bus = bi; }
  S.flows = m.buses.length <= 14; S.clip = null; $('#o-flows').checked = S.flows;
  if (![...$('#sel-case').options].some(o => o.value === name)) { const o = document.createElement('option'); o.value = name; o.textContent = m.name || name; $('#sel-case').appendChild(o); }
  $('#sel-case').value = name; updateUndo(); recompute();
}

// ---------- chrome ----------
function renderChrome() {
  document.documentElement.lang = S.lang;
  $('#h-title').textContent = t('title'); $('#h-sub').textContent = t('subtitle');
  $('#sel-case').previousSibling.textContent = t('case');
  $('#lbl-method').firstChild.textContent = t('method');
  $('#lbl-qlim').textContent = t('qlim'); $('#btn-lang').textContent = t('lang');
  $('#btn-import').textContent = t('import'); $('#btn-export').textContent = t('export_json').split(' ')[0] === 'Export' ? 'Export ▾' : 'Exporter ▾';
  const ex = { json: 'export_json', csv: 'export_csv', png: 'export_png', pdf: 'export_pdf' };
  document.querySelectorAll('[data-exp]').forEach(b => { b.textContent = t(ex[b.dataset.exp]); });
  const tl = { select: 'pal_select', bus: 'pal_bus', line: 'pal_line', trafo: 'pal_trafo', gen: 'pal_gen', load: 'pal_load', shunt: 'pal_shunt', del: 'tool_del', pan: 'tool_pan' };
  document.querySelectorAll('#tools button').forEach(b => { b.innerHTML = `<i class="ic ic-${b.dataset.tool}"></i><span>${t(tl[b.dataset.tool])}</span>`; b.title = t('tip_' + b.dataset.tool); });
  $('#btn-undo').textContent = '↶ ' + t('undo'); $('#btn-redo').textContent = '↷ ' + t('redo'); $('#btn-layout').textContent = t('layout');
  $('#lo-hb').textContent = t('heat_bus'); $('#lo-hl').textContent = t('heat_line');
  $('#o-hb').options[0].textContent = t('heat_v'); $('#o-hb').options[1].textContent = t('heat_a'); $('#o-hl').options[0].textContent = t('heat_load'); $('#o-hl').options[1].textContent = t('heat_loss');
  $('#lo-flows').textContent = t('show_flows'); $('#lo-angles').textContent = t('show_angles'); $('#lo-names').textContent = t('show_names');
  $('#lb-title').textContent = t('load_mult'); $('#lb-gen').textContent = t('scale_gen');
  const tabs = { results: 'tab_results', step: 'tab_step', methods: 'tab_methods', n1: 'tab_n1', sc: 'tab_sc', pv: 'tab_pv', prot: 'tab_prot', stab: 'tab_stab', start: 'tab_start', earth: 'tab_earth', rel: 'tab_rel', unb: 'tab_unb', opf: 'tab_opf' };
  document.querySelectorAll('#tabs button').forEach(b => { b.textContent = t(tabs[b.dataset.tab]); });
  $('#f-1').textContent = t('footer'); $('#f-2').textContent = t('footer2'); $('#f-3').textContent = t('source_text');
  const mo = $('#sel-method'); mo.innerHTML = METHODS.map(me => `<option value="${me}" ${me === S.method ? 'selected' : ''}>${t(me)}</option>`).join('');
}
function renderAll() {
  renderBanner(); renderDiagram($('#diagram')); renderLegend();
  const active = document.activeElement;
  const keep = active && active.dataset && active.dataset.f ? { f: active.dataset.f, pos: active.selectionStart } : null;
  renderInspector();
  if (keep) { const el = document.querySelector(`#inspector [data-f="${keep.f}"]`); if (el) { el.focus(); try { el.setSelectionRange(keep.pos, keep.pos); } catch (e) { /* number inputs */ } } }
  renderTab();
}

function init() {
  const sel = $('#sel-case');
  sel.innerHTML = CASES.map(([k, n]) => `<option value="${k}">${n}</option>`).join('');
  const blank = document.createElement('option'); blank.value = '__blank'; blank.textContent = ''; sel.appendChild(blank);
  renderChrome();
  sel.onchange = () => {
    if (sel.value === '__blank') { setModel(blankModel(t('new_case')), 'blank'); } else loadCase(sel.value);
  };
  blank.textContent = ''; blank.remove(); const nb = document.createElement('option'); nb.value = '__blank'; nb.id = 'opt-blank'; sel.appendChild(nb); nb.textContent = '+ ' + t('new_case');
  $('#sel-method').onchange = e => { S.method = e.target.value; recompute(); };
  $('#chk-qlim').onchange = e => { S.qLimits = e.target.checked; recompute(); };
  $('#btn-lang').onclick = () => { S.lang = S.lang === 'fr' ? 'en' : 'fr'; localStorage.setItem('nr-lang', S.lang); renderChrome(); $('#opt-blank').textContent = '+ ' + t('new_case'); renderAll(); };
  document.querySelectorAll('#tools button').forEach(b => b.onclick = () => { S.tool = b.dataset.tool; updateTools(); renderDiagram($('#diagram')); });
  $('#zoom-in').onclick = () => zoomBy(0.75);
  $('#zoom-out').onclick = () => zoomBy(1.34);
  $('#zoom-fit').onclick = () => { S.view = null; renderDiagram($('#diagram')); };
  $('#btn-undo').onclick = () => undoRedo(-1); $('#btn-redo').onclick = () => undoRedo(1);
  $('#btn-layout').onclick = () => { autoLayout(S.model, false); pushHistory(); recompute(); };
  $('#o-flows').onchange = e => { S.flows = e.target.checked; renderDiagram($('#diagram')); };
  $('#o-angles').onchange = e => { S.angles = e.target.checked; renderDiagram($('#diagram')); };
  $('#o-hb').onchange = e => { S.heatBus = e.target.value; renderDiagram($('#diagram')); renderLegend(); };
  $('#o-hl').onchange = e => { S.heatLine = e.target.value; renderDiagram($('#diagram')); renderLegend(); };
  $('#o-names').onchange = e => { S.names = e.target.checked; renderDiagram($('#diagram')); };
  $('#lam').oninput = e => { S.lam = +e.target.value; $('#lam-val').textContent = S.lam.toFixed(2); recompute(); };
  $('#lam-gen').onchange = e => { S.lamGen = e.target.checked; recompute(); };
  $('#lam-reset').onclick = () => { S.lam = 1; $('#lam').value = 1; $('#lam-val').textContent = '1.00'; recompute(); };
  $('#btn-import').onclick = () => $('#file-in').click();
  $('#file-in').onchange = e => { if (e.target.files[0]) importFile(e.target.files[0]); e.target.value = ''; };
  $('#btn-export').onclick = e => { e.stopPropagation(); const d = $('#dd-export'); d.hidden = !d.hidden; };
  document.addEventListener('click', () => { $('#dd-export').hidden = true; });
  document.querySelectorAll('[data-exp]').forEach(b => b.onclick = () => {
    const k = b.dataset.exp;
    if (k === 'json') download('network_case.json', 'application/json', JSON.stringify(modelToCase(S.model), null, 1));
    else if (k === 'csv') exportCSV(); else if (k === 'png') exportPNG(); else exportPDF();
  });
  $('#tabs').onclick = e => { const b = e.target.closest('button'); if (!b) return; S.tab = b.dataset.tab; renderTab(); renderDiagram($('#diagram')); };
  document.addEventListener('keydown', e => {
    if (/INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
    const ctl = e.ctrlKey || e.metaKey, k = e.key.toLowerCase();
    if (ctl && k === 'z') { e.preventDefault(); undoRedo(e.shiftKey ? 1 : -1); }
    else if (ctl && k === 'y') { e.preventDefault(); undoRedo(1); }
    else if (ctl && k === 'c') { copySel(); }
    else if (ctl && k === 'v') { e.preventDefault(); pasteSel(); }
    else if (ctl && k === 'd') { e.preventDefault(); copySel(); pasteSel(); }
    else if (ctl && k === 'a') { e.preventDefault(); S.sel = S.model.buses.map((_, i) => ({ type: 'bus', i })).concat(S.model.branches.map((_, i) => ({ type: 'br', i }))); renderAll(); }
    else if (e.key === 'Delete' || e.key === 'Backspace') deleteSel();
    else if (e.key === 'Escape') { S.tool = 'select'; S.pending = null; S.sel = []; updateTools(); renderAll(); }
  });
  initDiagram();
  const q = new URLSearchParams(location.search);
  if (q.get('lang')) { S.lang = q.get('lang') === 'fr' ? 'fr' : 'en'; renderChrome(); }
  if (q.get('tab')) S.tab = q.get('tab');
  if (q.get('hb')) { S.heatBus = q.get('hb'); $('#o-hb').value = S.heatBus; }
  if (q.get('hl')) { S.heatLine = q.get('hl'); $('#o-hl').value = S.heatLine; }
  if (q.get('method') && METHODS.includes(q.get('method'))) { S.method = q.get('method'); renderChrome(); }
  loadCase(q.get('case') || 'ieee14').then(() => {
    if (q.get('lam')) { S.lam = +q.get('lam'); $('#lam').value = S.lam; $('#lam-val').textContent = S.lam.toFixed(2); recompute(); }
  });
  window.__S = S; // for tests and debugging in the console
}
init();
