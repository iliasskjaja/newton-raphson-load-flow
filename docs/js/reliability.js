// Reliability of a radial supply: failure rate and outage time of every load point from the branch failure rates and
// repair times, then the SAIFI / SAIDI indices weighted by the number of customers.
//   load point i: lambda_i = sum of lambda_k over the branches whose failure isolates i (the path from the source)
//                 U_i = sum of lambda_k * r_k over the same branches
//   SAIFI = sum N_i lambda_i / sum N_i,  SAIDI = sum N_i U_i / sum N_i,  CAIDI = SAIDI / SAIFI,  ASAI = 1 - SAIDI/8760
// Meshed networks are handled with the same radial assumption: a branch failure interrupts everything downstream of it.
export function reliability(m) {
  const n = m.buses.length;
  const sw = m.buses.findIndex(b => b.type === 'swing');
  if (sw < 0) return { err: 'no_swing' };
  const depth = new Array(n).fill(-1), parent = new Array(n).fill(null);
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
  const rows = [];
  let sumN = 0, sumLN = 0, sumUN = 0;
  m.buses.forEach((b, i) => {
    if (i === sw || depth[i] < 0) return;
    const N = b.cust > 0 ? b.cust : 0;
    let lam = 0, U = 0, b2 = i, hops = 0;
    while (b2 !== sw && hops < 500) {
      const k = parent[b2]; if (k === null || k === undefined) break;
      const br = m.branches[k];
      lam += br.lam || 0; U += (br.lam || 0) * (br.rep || 0);
      b2 = br.from === b2 ? br.to : br.from; hops++;
    }
    rows.push({ bus: b.name, cust: N, lam, U, asai: 1 - U / 8760 });
    sumN += N; sumLN += N * lam; sumUN += N * U;
  });
  const saifi = sumN > 0 ? sumLN / sumN : 0, saidi = sumN > 0 ? sumUN / sumN : 0;
  return { rows, saifi, saidi, caidi: saifi > 0 ? saidi / saifi : 0, asai: saidi > 0 ? 1 - saidi / 8760 : 1, sumN };
}
