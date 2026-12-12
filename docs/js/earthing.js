// Earthing: resistance of a buried electrode (Dwight formulas), earth potential rise, touch and step voltages.
//   vertical rod:      R = rho / (2 pi L) * (ln(4 L / d) - 1)
//   horizontal wire:   R = rho / (pi L) * (ln(2 L / sqrt(2 h d)) - 1)
// The touch and step voltages come from the equivalent hemisphere of the electrode (radius a = rho / (2 pi R)), whose
// surface potential is V(r) = rho I / (2 pi r); that is the classical estimate. The permissible values are the
// IEEE 80-2000 body-current formulas for a 50 kg person, with a surface layer of resistivity rho_s and factor Cs:
//   E_touch = (1000 + 1.5 Cs rho_s) * 0.116 / sqrt(ts),  E_step = (1000 + 6 Cs rho_s) * 0.116 / sqrt(ts)
// A real substation grid needs the full IEEE 80 mesh voltage calculation, which is not done here.

export const K50 = 0.116;

export function electrodeR({ kind = 'rod', rho = 100, L = 3, d = 0.016, h = 0.7 }) {
  if (!(rho > 0) || !(L > 0)) return null;
  if (kind === 'rod') return rho / (2 * Math.PI * L) * (Math.log(4 * L / d) - 1);
  if (kind === 'wire') return rho / (Math.PI * L) * (Math.log(2 * L / Math.sqrt(2 * h * d)) - 1);
  return null;
}

export function earthing({ kind = 'rod', rho = 100, L = 3, d = 0.016, h = 0.7, i = 1000, ts = 0.5, rhoS = 3000, cs = 0.7 } = {}) {
  const R = electrodeR({ kind, rho, L, d, h });
  if (R === null) return { err: 'bad_input' };
  const gpr = i * R;
  const a = rho / (2 * Math.PI * R);                        // equivalent hemisphere radius
  const V = r => (rho * i) / (2 * Math.PI * Math.max(r, a));
  const touch = gpr - V(1);                                  // hand on the structure, feet at 1 m
  const step = V(1) - V(2);                                  // feet 1 m apart, 1 m from the electrode
  const limTouch = (1000 + 1.5 * cs * rhoS) * K50 / Math.sqrt(ts);
  const limStep = (1000 + 6 * cs * rhoS) * K50 / Math.sqrt(ts);
  return {
    R, gpr, a, touch, step, limTouch, limStep,
    okTouch: touch <= limTouch, okStep: step <= limStep, okGpr: true,
  };
}
