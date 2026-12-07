# Newton-Raphson Load Flow

[![CI](https://github.com/iliasskjaja/newton-raphson-load-flow/actions/workflows/ci.yml/badge.svg)](https://github.com/iliasskjaja/newton-raphson-load-flow/actions/workflows/ci.yml)
![License](https://img.shields.io/badge/license-MIT-blue)

An AC power flow solver written from scratch in Python and NumPy. It builds the bus admittance matrix, forms the power mismatch, assembles the analytic Jacobian in polar coordinates and iterates Newton-Raphson until the mismatch is below tolerance. Results are cross-checked against [pandapower](https://www.pandapower.org/) in the test suite.

![One-line diagram of the 3-bus network with voltages, angles, flows and losses](docs/figures/one_line_diagram.png)

[![Live demo](docs/figures/demo_screenshot.png)](https://iliasskjaja.github.io/newton-raphson-load-flow/)

**[Live demo in the browser](https://iliasskjaja.github.io/newton-raphson-load-flow/)**: move the load and generator sliders and watch the voltages, losses and iterations update.

## Features

- Swing, PV and PQ buses, pi-model lines with charging susceptance
- Physical inputs (kV, MVA, ohm, MW, Mvar) converted to per unit internally
- Analytic Jacobian, checked against finite differences
- Per-line losses, generator P and Q, mismatch history per iteration
- Clear errors for a missing swing bus and for non-convergence

## Quick start

```bash
pip install -e ".[test]"
python examples/three_bus.py
pytest
```

```python
from newton_loadflow import solve
from newton_loadflow.cases import three_bus_20kv

res = solve(three_bus_20kv())
print(res.vm, res.total_loss_mw)
```

## Example: 3-bus 20 kV network (100 MVA base)

| Bus | Type | Data |
|-----|------|------|
| JB1 | Swing | V = 1.02 pu |
| JB2 | PV | P = 40 MW, V = 1.01 pu |
| JB3 | PQ | load 120 MW + j60 Mvar |

Lines: L12 and L23 = 0.08 + j0.32 ohm, L13 = 0.12 + j0.48 ohm.

Result (3 Newton-Raphson iterations, final mismatch 1e-9 pu):

| Bus | V [pu] | Angle [deg] | Pgen [MW] | Qgen [Mvar] |
|-----|--------|-------------|-----------|-------------|
| JB1 | 1.0200 | 0.000 | 82.47 | 38.09 |
| JB2 | 1.0100 | -0.989 | 40.00 | 31.80 |
| JB3 | 0.9680 | -3.534 | 0 | 0 |

Total active loss: 2.473 MW (L12 0.120, L23 1.086, L13 1.267). pandapower gives the same voltages to 1e-6 pu.

## Figures

All figures are generated from the solver by `python scripts/make_figures.py` (needs `pip install -e ".[figures]"`) and written to `docs/figures/`.

### Voltage profile, nominal load and +30 % load

![Voltage profile](docs/figures/voltage_profile.png)

With the load raised by 30 % (156 MW + j78 Mvar) JB3 drops from 0.968 to 0.953 pu, still inside the 0.95 to 1.05 pu band but close to the lower limit, and the losses go from 2.47 to 4.47 MW.

### Convergence

![Convergence](docs/figures/convergence.png)

From a flat start the mismatch falls from about 1 pu to below 1e-8 pu in 3 iterations (4 at +30 % load), the quadratic behaviour expected from Newton-Raphson.

### Comparison with pandapower

![pandapower comparison](docs/figures/pandapower_comparison.png)

Voltage magnitudes differ by less than 1e-10 pu and angles by less than 1e-8 degrees.

## Method

Unknowns are the angles at PV and PQ buses and the magnitudes at PQ buses. With S = V conj(Y V), each iteration solves

```
J * [dtheta; dV] = [P_spec - P(V); Q_spec - Q(V)]
```

with J = [[dP/dtheta, dP/dV], [dQ/dtheta, dQ/dV]] built from the matrix derivatives of S. The mismatch drops roughly quadratically near the solution, which the tests check.

## Tests

16 tests, run in CI on Python 3.10 and 3.12:

- reference values for the 3-bus case (V3 = 0.968 pu, loss 2.47 MW)
- active power balance: generation minus load equals total line loss
- Jacobian against central finite differences
- flat start and warm start reach the same solution
- 8 random meshed networks (5 to 9 buses, with line charging and PV buses) against pandapower
- error handling for divergence and a missing swing bus

## Limits

Generator reactive limits and transformers with taps are not modelled. Dense linear algebra, so it targets networks up to a few hundred buses.

## License

MIT
