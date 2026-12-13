# Newton-Raphson Load Flow Studio

[![CI](https://github.com/iliasskjaja/newton-raphson-load-flow/actions/workflows/ci.yml/badge.svg)](https://github.com/iliasskjaja/newton-raphson-load-flow/actions/workflows/ci.yml)
![License](https://img.shields.io/badge/license-MIT-blue)

An AC power flow tool written from scratch. Edit a network on the one-line diagram, solve it live, compare three methods, run an N-1 study, trace a PV curve and follow every Newton-Raphson iteration (Ybus, mismatch, Jacobian, update).

**[Open the live app](https://iliasskjaja.github.io/newton-raphson-load-flow/)** (English and French)

## Two scopes, which do not cover the same ground

**The Python package (`newton_loadflow/`)** is a balanced, positive-sequence load flow: Newton-Raphson, fast decoupled and Gauss-Seidel, Q-limit switching, N-1, loading margin, MATPOWER import, a command line and reports. That is the part checked against pandapower bus by bus (voltages to 1e-6 pu).

**The browser app (`docs/js/`)** runs that same balanced engine, and adds study modules that exist only in the browser: short circuit (IEC 60909 and ANSI first cycle), protection, transient stability, motor starting, earthing, reliability, unbalanced load flow in the phase domain and economic dispatch. Each has its own tests, and each is checked against something named in the table below: pandapower, a published operating point, a hand calculation, or the ETAP report of the course exercise.

So there is no single "the model" for this repository. Where a module is browser-only, it is written here.

[![IEEE 14-bus in the app](docs/figures/studio_ieee14.png)](https://iliasskjaja.github.io/newton-raphson-load-flow/)

## What it does

| | |
|---|---|
| **Network editor** | A toolbar of components (bus, line, transformer, generator, load, shunt): click the canvas or a bus, or drag a component from the toolbar onto the diagram. Generators, loads and shunts are elements of their own, any number on any bus, each with its own properties panel (P, Q, V set point, angle, Qmin / Qmax, control mode slack / PV / PQ, in service; line and transformer R, X, B, tap, phase shift, rating; base power). Select several with Shift-click or a drag box, move them together, copy and paste (Ctrl+C / Ctrl+V), delete, undo and redo (Ctrl+Z / Ctrl+Y). The solution updates while you type. |
| **Linked electrical fields** | Line impedance is editable as length and R, X per km, as R, X in ohm, as |Z| and angle (ohm or pu), as R, X in pu, with R0 and X0; changing any of them updates the others. Transformers take rated MVA, %Z, X/R, %R, %X. Loads take P, Q, S, PF (lagging or leading) or current; generators %V and, in PQ mode, S and %PF. |
| **Categories** | Generators and loads have categories you can edit. A generator category stores its own %V, angle, MW and Qmin/Qmax and loads them when selected; a load category sets the % loading (Design, Normal, Winter Load, and so on). Both are saved in the JSON. |
| **Power factor correction** | Select a bus with a load, set a target PF and the Studio sizes a capacitor bank (a shunt named PFC) so the net power factor at the bus hits the target at the solved voltage. On the 3-bus case, 0.894 to 0.95 lagging at JB3 needs 21.5 Mvar and cuts the losses from 2.47 to 2.17 MW. |
| **Tap regulation** | Select a transformer, pick the controlled bus and a target voltage. The Studio tries every tap position (1.25 % steps, plus or minus 10 %) and sets the one that lands closest to the target. Checked on the IEEE 14-bus case against full solves. |
| **Layout** | Everything moves with the mouse: buses, generators, loads, shunts (the symbol follows its stem), the voltage and flow labels, and line waypoints (double-click a line to add a bend, drag the handle, double-click it to remove). Positions are saved in the exported JSON. |
| **Load models and study case** | Each load is constant power, constant impedance, constant current or a ZIP mix (P and Q given at 1 pu voltage; the constant-current part is solved by repeating the load flow until the voltages settle). Study case settings: tolerance, maximum iterations, flat start, base power and base voltage, line data in per unit or in ohm and microsiemens. |
| **Alerts** | The Results tab starts with an alert table: critical and marginal voltages (limits editable), line and transformer loading against the rating, generators at a Q limit, plus generation, load and loss totals. |
| **Generator limits** | Each generator has optional Pmax and Pmin. The Results alerts flag a generator whose P is outside them (the swing machine's P comes from the solved balance) and one whose S exceeds its machine rating (single generator on the bus). Saved in the JSON. They are checks on the result, not constraints on the solution: the solver does not redispatch (no OPF). |
| **Dispatch (OPF)** | Fill a, b, c (cost = a + bP + cP², $/h) and Pmin/Pmax on the generators, then the Dispatch tab finds the active powers that minimise the total cost, with the losses from the AC load flow, and can apply them. Reduced problem: active power only, voltages fixed at their setpoints, no voltage or line constraints in the optimisation (they show in the alerts), the swing machine's own limits are reported but not enforced. Checked against the pandapower OPF on a 5-bus case (dispatch within 0.005 MW, cost within 0.05 $/h); the case is in the example list. |
| **Reference check on the 3-bus TP** | The 3-bus 20 kV TP case (JB1 swing 102 %, G2 40 MW at 101 % with Qmax 35 and Qmin -30, load 120 + j60) is a regression test: V3 = 0.968 pu and losses 2.47 MW, as obtained in ETAP 12.6 and in the MATLAB script, and V3 = 0.946 pu with the load raised 30 %. This is the only balanced case compared with the ETAP report (the TP2 fault currents are too, see below); every other network is checked against pandapower. |
| **Short circuit** | Pick a bus and a fault type (three-phase, phase to ground, phase to phase, two phases to ground): the tab gives the sequence impedances Z1, Z2 and Z0 seen from that bus, the phase currents Ia, Ib, Ic with their angles, the peak current, and the contribution of every source, with the faulted bus marked on the one-line and clickable, the three sequence networks drawn with their interconnection for that fault type and the equations, and a PDF report of the study with blank name and group fields. Two standards: IEC 60909 (voltage factor c, machine correction K_G from cos phi, transformer correction K_T) and ANSI first cycle (E = 1.0 pu, subtransient reactances, no correction, close and latch at 1.6 Ik). IEC 60909 details: voltage factor c (1.10 maximum or 1.00 minimum), machine correction K_G from cos phi, transformer correction K_T, sources as grid feeders (Sk'' and R/X) or machines (rating, X''d, X0/X1, neutral reactance Xn), lines with R0 and X0, transformers with their winding connection. A bus carries its own base voltage, so a network with several voltage levels (20/400 kV) is computed in one per-unit system. Loads, shunts and line charging are neglected as in the standard. Checked against pandapower at every bus of the 3-bus and TP2 cases (`scripts/make_sc_reference.py`, `scripts/make_sc_tp2_reference.py`). |
| **Cases** | Eleven example cases in the list, all in `docs/cases/`: an empty network to build from scratch, the 3-bus 20 kV TP, TP2 4-bus 20/400 kV with a fault at JB4, a 5 MW motor feeder, a protected feeder with a coordination case, a rural feeder for reliability, a 400 kVA 20 kV/400 V Dyn11 substation with single-phase loads, IEEE 14, 30 and 57 from the MATPOWER distribution, and a 5-bus dispatch case with costs. Import your own JSON case or MATPOWER `.m` file. |
| **Methods** | Newton-Raphson (polar, analytic Jacobian), fast decoupled (XB) and Gauss-Seidel, with Q-limit switching (PV to PQ) for all three. A comparison tab shows iterations, time and a convergence plot. |
| **Step by step** | For each method: Ybus as a matrix, the state at each iteration, the mismatch bars, then the Jacobian heat map and correction vector (Newton-Raphson), the constant B' and B'' matrices and the two corrections (fast decoupled) or the per-bus update (Gauss-Seidel), and the convergence plot. Scrub or play the iterations; the diagram shows the intermediate voltages and flows. |
| **Studies** | N-1 on every line and every non-swing generator (voltage limits, ratings, islanding, no solution). Loading margin and PV curve by stepping all loads up until the flow stops converging. A load multiplier slider on the diagram. |
| **Output** | Bus colour by voltage or angle, line colour by loading or by losses, animated direction of the flows on the lines. Export the case (JSON), the results (CSV), the diagram (PNG) and a printable report (PDF through the print dialog). |

## Study modules in the browser app

These run in `docs/js/` and not in the Python package. The last column is what each one is actually checked against, not a claim of equivalence with any commercial package.

| Module | Model | Checked against |
|---|---|---|
| **Short circuit** | IEC 60909 and ANSI first cycle, as described in the row above | pandapower at every bus of the 3-bus and TP2 cases (`scripts/make_sc_reference.py`, `scripts/make_sc_tp2_reference.py`); the ETAP report values are in the TP2 section |
| **Protection** | Inverse-time overcurrent devices on branches with the IEC 60255-151 curves (SI, VI, EI, LTI), a time multiplier, an instantaneous element, and a coordination check between two devices | The curve values by hand and a two-device coordination case, in the Node tests. No fuse: a melting curve is a manufacturer table, and inventing one would be wrong |
| **Transient stability** | Classical model: constant EMF behind X'd, constant mechanical power, RK4 on the swing equation, network reduced by Kron elimination, constant-impedance loads, fault cleared at tclear | A case with no fault stays stationary, and the critical clearing time behaves (a longer fault becomes unstable), in the Node tests |
| **Motor starting** | Locked-rotor impedance from the starting current ratio, network re-solved with it; starting torque from the single-cage model when the slip is known | Locked-rotor impedance, starting current and voltage dip, in the Node tests |
| **Earthing** | Dwight resistance of a vertical rod or a horizontal wire, earth potential rise, touch and step voltages from the equivalent hemisphere of the electrode, IEEE 80-2000 permissible values for a 50 kg person with a surface layer | The formula values and the verdict, in the Node tests. This is an electrode estimate, not a substation grid study: see the limits |
| **Reliability** | Failure rate and outage time of every load point from branch failure rates and repair times, then SAIFI, SAIDI, CAIDI and ASAI weighted by customers | SAIFI and SAIDI of a radial feeder computed by hand, in the Node tests |
| **Unbalanced load flow** | Phase domain (a-b-c) Newton: 3n x 3n Ybus from Z0, Z1 and Z2, per-phase loads, transformers with their vector group (YNyn, Dyn, YNd, Dd) including the zero-sequence path through a delta winding (Z0 = Z1, IEC 60909) and the group shift | pandapower `runpp_3ph`: 0.002 % on the phase voltages of a two-bus feeder, and 0.03 % on the voltages and 0.03 deg on the angles of a 20 kV / 0.4 kV 400 kVA Dyn11 substation |
| **Dispatch (OPF)** | Projected Newton on the active powers of the generators with the AC losses, voltages held at their setpoints | pandapower OPF on the 5-bus case: dispatch within 0.005 MW, cost within 0.05 $/h |

| Editor | Step by step |
|---|---|
| ![Editor](docs/figures/studio_editor.png) | ![Step by step](docs/figures/studio_step.png) |

| N-1 | Short circuit |
|---|---|
| ![N-1](docs/figures/studio_n1.png) | ![Short circuit](docs/figures/studio_sc.png) |

| IEEE 30-bus | Methods |
|---|---|
| ![IEEE 30](docs/figures/studio_ieee30.png) | ![Methods](docs/figures/studio_methods.png) |

## How the results are checked

Every module has its own reference, and the reference is named so it can be reproduced:

- Python solver against [pandapower](https://www.pandapower.org/): the 3-bus case, 8 random meshed networks, pandapower's own IEEE 14 and IEEE 30 cases (voltages to 1e-6 pu, angles to 1e-4 degree), and a modified IEEE 14 with an edited tap ratio, a phase shifter, an added capacitor and extra load.
- Fast decoupled and Gauss-Seidel agree with Newton-Raphson on all three cases. The analytic Jacobian is checked against finite differences, the power balance is checked after every solve, and N-1 voltages are checked against pandapower, with islanding detection, generator outage and a loading margin that stops converging just above the reported value.
- The browser engine (`docs/js/loadflow.js`) is tested in Node against results written by the Python solver (`tests/reference.json`): voltages, angles, iteration counts (flat start and stored start), line flows, Q limits, N-1 tables and loading margins for the three cases.
- The short-circuit, unbalanced, dispatch and protection modules are checked against the references listed in the table below, and the remaining study modules against hand calculations; the Node test names say which.

## What is validated, and against what

| What | Reference | Agreement |
|---|---|---|
| Balanced load flow, 3-bus, IEEE 14 and IEEE 30 | pandapower | voltages to 1e-6 pu, angles to 1e-4 degree, same iteration counts |
| IEEE 14 total active loss | MATPOWER published figure | 13.393 MW |
| IEEE 57-bus | published operating point | 27.864 MW of losses (published 27.86), Vmin 0.936 pu, 3 iterations |
| 3-bus 20 kV TP | ETAP 12.6 and the MATLAB script of the exercise | V3 = 0.968 pu, losses 2.47 MW; V3 = 0.946 pu with the load raised 30 % |
| Short circuit, every bus of the 3-bus and TP2 cases | pandapower | IEC 60909, per-bus base voltage |
| TP2, fault at JB4 | ETAP report | three-phase 32.949 kA against 32.683 kA (0.8 %), phase-to-phase 28.535 against 28.312 kA. The ground faults agree only with the motor neutral left open, see below |
| Unbalanced, two-bus 0.4 kV feeder | pandapower `runpp_3ph` | 1.5e-5 pu on the phase voltages (0.002 %) |
| Unbalanced, 20 kV / 0.4 kV Dyn11 substation | pandapower `runpp_3ph` | 3e-4 pu on the voltages (0.03 %), 0.03 deg on the angles |
| Economic dispatch, 5-bus | pandapower OPF | 0.005 MW on the dispatch, 0.05 $/h on the cost |
| Motor starting, earthing, protection, reliability, stability | hand calculation and closed-form checks | in the Node tests, as described in the module table |

```bash
node tests/engine.test.mjs    # 53 tests over the browser engine
pytest                        # Python package, against pandapower
```

## Python package

```bash
pip install -e ".[test]"
python -m newton_loadflow ieee14 --method fast_decoupled --n1 --margin
```

```python
from newton_loadflow import load_case, solve, n_minus_1, loading_margin

net = load_case("ieee14")                    # or "ieee30", "three_bus", or a path to a JSON case
res = solve(net, method="newton", flat_start=True, enforce_q_limits=True)
print(res.iterations, res.total_loss_mw, res.vm)
print(res.branch_p_from_mw, res.branch_s_mva)  # line flows

for c in n_minus_1(net):
    print(c.element, c.status, c.vm_min)

print(loading_margin(net).max_lambda)
```

Networks can also be built by hand with `Network`, `Bus` and `Line` (physical units, per unit conversion inside), or from a dict with `Network.from_dict`. The JSON case format is shared with the web app, see `docs/cases/`.

## Method

Unknowns are the angles at PV and PQ buses and the magnitudes at PQ buses. With S = V conj(Y V), each Newton-Raphson iteration solves

```
J * [dtheta; dV] = [P_spec - P(V); Q_spec - Q(V)]
```

with J = [[dP/dtheta, dP/dV], [dQ/dtheta, dQ/dV]]. Branches use the MATPOWER pi model with tap ratio and phase shift, buses can carry a shunt G + jB. The fast decoupled method (XB) iterates with two constant matrices B' (series reactance only) and B'' (-Im Ybus). Gauss-Seidel updates each bus voltage in turn and re-imposes the voltage magnitude on PV buses. Near the solution the Newton-Raphson mismatch drops roughly quadratically (IEEE 14 from a flat start: 4 iterations to 1e-8 pu).

The unbalanced module works in the phase domain instead. Each branch is written from its sequence impedances as Z_abc = A diag(Z0, Z1, Z2) A^-1 with A the Fortescue matrix, so the branch carries the same data as the short-circuit study; loads are per phase; the reference bus holds a balanced voltage. A transformer is built from its vector group: positive and negative sequence pass through the series impedance with the group shift (+theta and -theta), the zero sequence passes on a YNyn, is blocked by a delta winding, and on a Dyn or YNd the star side sees Z0 = Z1 to earth through the delta. Newton then solves the real and imaginary parts of every phase voltage together, with a numerical Jacobian.

N-1 removes one line or one non-swing generator at a time. Voltage limits are checked on buses whose voltage is not held by a generator; buses that already violate the limits in the intact network are not reported again. Ratings are checked only where the case data gives one. The loading margin scales all loads (and PV generator output) in steps of 0.05, then bisects to 0.001 around the first value that no longer converges. It does not trace the lower branch of the PV curve.

## Data

IEEE 14-bus and 30-bus data come from the [MATPOWER](https://github.com/MATPOWER/matpower) distribution (BSD license), which converted them from the IEEE Common Data Format archive of the University of Washington (https://labs.ece.uw.edu/pstca/). `scripts/import_matpower.py` converts a `.m` case to the JSON format. The diagram positions of the IEEE cases are generated by a graph layout, drag the buses to your liking. The IEEE 14 case has no line ratings; the IEEE 30 case has some, and its line 6-8 is above its rating in the base solution.

## Repository layout

```
newton_loadflow/   Python package (network model, solver, analysis, command line)
docs/              the web app (GitHub Pages): index.html, js/app.js (interface), js/i18n.js (English and French),
                   js/loadflow.js (balanced engine) and the study modules js/shortcircuit.js, unbalanced.js,
                   protection.js, stability.js, starting.js, earthing.js, reliability.js, opf.js, cases/
tests/             pytest suite and Node tests for the browser engine
scripts/           figure generation, MATPOWER import, reference results, screenshots
```

## The 3-bus 20 kV example (100 MVA base)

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

## The TP2 case (4 buses, fault at JB4)

The network of the second TP: JB1 at 20 kV with a 100 MVA generator (X''d = X2 = 12 %, X0 = 5 %, neutral grounded through Xn = 0.16 ohm), T1 and T2 of 100 MVA (X1 = X2 = X0 = 7 %, Yg/Yg, neutrals grounded), the line JB2-JB3 at 400 kV (X1 = X2 = 240 ohm, X0 = 800 ohm, 1 km) and a 100 MVA synchronous motor at JB4 (X''d = X2 = 12 %, X0 = 5 %, Xn = 0.16 ohm). Base 100 MVA, 50 Hz, voltage factor c = 1.10, fault at JB4. The case is `docs/cases/tp2_sc.json`, in the case list.

| Fault at JB4 | Studio | ETAP |
|--------------|--------|------|
| Three-phase | 32.949 kA | 32.683 kA |
| Phase to phase | 28.535 kA | 28.312 kA |
| Two phases to ground | 31.405 kA | 28.449 kA |
| Phase to ground | 28.452 kA | 9.470 kA |

Contribution to the three-phase fault: motor 25.315 kA, generator 7.638 kA (ETAP 25.007 and 7.676 kA).

The same network in the ANSI first-cycle method (E = 1.0 pu, X''d, no K_G and no K_T, close and latch at 1.6 Ik): 31.096 kA three-phase, 26.931 kA phase to phase, 49.753 kA close and latch. That is the plain E/X method of ANSI/IEEE C37; the interrupting duty, which depends on the breaker contact parting time, is not computed.

The three-phase and phase-to-phase currents are within 1 % of the ETAP report. The ground-fault currents match it only when the motor neutral is left ungrounded (9.477 and 28.769 kA against 9.470 and 28.449 kA): the ETAP case carries no zero-sequence path for the motor, while the exercise gives X0 = 5 % and Xn = 0.16 ohm. Untick "Neutral grounded" on Syn1 in the inspector to reproduce the ETAP values.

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

## Limits

**Scope of the models.** The Python package is a balanced positive-sequence load flow and nothing else. The unbalanced solver lives in the browser app: it covers lines and transformers with a vector group, ignores the transformer magnetizing branch, takes the transformer zero-sequence impedance equal to Z1 (there is no field to enter another value yet), and holds every generator except the reference one as a balanced three-phase injection split in thirds.

**Earthing.** The module gives the resistance of a rod or a wire, the earth potential rise, and touch and step voltages from the equivalent hemisphere of the electrode, compared with the IEEE 80-2000 permissible values. It does not compute the mesh and step voltages of a real substation grid, so it is not an IEEE 80 grid study and there is no IEEE 80 validation on a real site. Read the output as a first estimate of an electrode.

**Not computed at all.** Fuses (a melting curve is a manufacturer table), cable ampacity (a table per insulation, installation and ambient), and arc-flash incident energy (an empirical standard curve). Each needs a citable table, and inventing one would be worse than leaving it out.

**Partial models.** Protection is inverse-time overcurrent only, no distance and no differential. Stability is the classical model only: one machine model, constant-impedance loads, no excitation system and no governor. Reliability assumes a radial network: a branch failure interrupts everything downstream of it. Short circuit is the IEC 60909 symmetrical-component model, with no d.c. component and no thermal equivalent current, and the peak current uses kappa from the R/X at the fault (method B). The OPF is active power only, with voltages fixed and no voltage or line constraint in the optimisation.

**General.** A bus switched from PV to PQ is not switched back. In the Python package one generator per bus (several generators at the same bus are summed on import); the browser editor keeps them separate. Dense linear algebra, so the tool is meant for networks up to a few hundred buses.

## License

MIT
