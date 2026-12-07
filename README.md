# Newton-Raphson Load Flow

[![CI](https://github.com/iliasskjaja/newton-raphson-load-flow/actions/workflows/ci.yml/badge.svg)](https://github.com/iliasskjaja/newton-raphson-load-flow/actions/workflows/ci.yml)
![License](https://img.shields.io/badge/license-MIT-blue)

An AC power flow solver written from scratch in Python and NumPy. It builds the bus admittance matrix, forms the power mismatch, assembles the analytic Jacobian in polar coordinates and iterates Newton-Raphson until the mismatch is below tolerance. Results are cross-checked against [pandapower](https://www.pandapower.org/) in the test suite.

![One-line diagram of the 3-bus network with voltages, angles, flows and losses](docs/figures/one_line_diagram.png)

[![Live demo](docs/figures/demo_screenshot.png)](https://iliasskjaja.github.io/newton-raphson-load-flow/)

**[Live demo in the browser](https://iliasskjaja.github.io/newton-raphson-load-flow/)**: move the load, generator and Qmax sliders (with the +30 % button) and watch the voltages, losses and iterations update.

## Features

- Swing, PV and PQ buses, pi-model lines with charging susceptance
- Physical inputs (kV, MVA, ohm, MW, Mvar) converted to per unit internally
- Analytic Jacobian, checked against finite differences
- Generator reactive limits with PV to PQ switching (`enforce_q_limits=True`)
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

### Reactive limits of Gen2 (PV to PQ switching)

Gen2 has limits Qmin = -30 Mvar and Qmax = +35 Mvar (`three_bus_20kv_qlim`). With `solve(net, enforce_q_limits=True)` a PV bus that leaves its limits becomes a PQ bus with Q fixed at the violated limit, and the flow is solved again until no PV bus violates its limits.

At nominal load Gen2 needs 31.8 Mvar and stays PV. With the load raised by 30 % (156 MW + j78 Mvar) Gen2 would need 52.3 Mvar, so it saturates at Qmax:

| Case | V2 [pu] | V3 [pu] | Gen2 Q [Mvar] | PG1 [MW] | Loss [MW] |
|------|---------|---------|---------------|----------|-----------|
| Nominal | 1.0100 | 0.9680 | 31.80 | 82.47 | 2.473 |
| +30 %, no limits | 1.0100 | 0.9526 | 52.31 | 120.47 | 4.468 |
| +30 %, Gen2 limited to 35 Mvar | 1.0001 | 0.9463 | 35.00 (Qmax) | 120.58 | 4.581 |

With the limit enforced JB3 ends at 0.946 pu, below the 0.95 pu lower bound.

![One-line diagram, load +30 %, Gen2 at Qmax](docs/figures/one_line_diagram_plus30.png)

### Voltage profile

![Voltage profile](docs/figures/voltage_profile.png)

### Convergence

![Convergence](docs/figures/convergence.png)

From a flat start the mismatch falls from about 1 pu to below 1e-8 pu in 3 iterations (4 at +30 % load), the quadratic behaviour expected from Newton-Raphson.

### Comparison with pandapower

![pandapower comparison](docs/figures/pandapower_comparison.png)

Run with `enforce_q_lims=True`. Nominal case: voltages differ by less than 1e-10 pu and angles by less than 1e-8 degrees. +30 % case with limits: the differences are below the 1e-12 floor of the plot.

## Method

Unknowns are the angles at PV and PQ buses and the magnitudes at PQ buses. With S = V conj(Y V), each iteration solves

```
J * [dtheta; dV] = [P_spec - P(V); Q_spec - Q(V)]
```

with J = [[dP/dtheta, dP/dV], [dQ/dtheta, dQ/dV]] built from the matrix derivatives of S. The mismatch drops roughly quadratically near the solution, which the tests check.

## Tests

20 tests, run in CI on Python 3.10 and 3.12:

- reference values for the 3-bus case (V3 = 0.968 pu, loss 2.47 MW)
- active power balance: generation minus load equals total line loss
- Jacobian against central finite differences
- flat start and warm start reach the same solution
- 8 random meshed networks (5 to 9 buses, with line charging and PV buses) against pandapower
- Gen2 reactive limit: reference values at +30 % load (V3 = 0.9463 pu, Qg2 = 35 Mvar, loss 4.581 MW) and comparison with pandapower `enforce_q_lims`
- error handling for divergence and a missing swing bus

## Limits

Transformers with taps are not modelled. A bus switched from PV to PQ is not switched back. Dense linear algebra, so it targets networks up to a few hundred buses.

## License

MIT
