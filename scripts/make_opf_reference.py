"""Write tests/data/opf_case.json and tests/opf_reference.json.
The reference is pandapower's OPF (runopp) on the same 5-bus network, with every generator bus voltage held at its
setpoint, wide reactive limits and load bus voltages between 0.9 and 1.1 pu. That is the same problem the browser
dispatch solves: minimise the total quadratic cost over the generator active powers, with losses from the AC load flow.
Run: python scripts/make_opf_reference.py   (needs pandapower)"""
import json
import os

import numpy as np
import pandapower as pp

root = os.path.join(os.path.dirname(__file__), "..")
BASE_MVA, BASE_KV = 100.0, 20.0
ZB = BASE_KV ** 2 / BASE_MVA
buses = [("A", "swing", 1.04, 0, 0), ("B", "pv", 1.02, 0, 0), ("C", "pv", 1.03, 0, 0), ("D", "pq", None, 90, 40), ("E", "pq", None, 70, 30)]
gens = [  # bus, p start, pmin, pmax, a, b, c
    (1, 0, 20, 160, 100.0, 22.0, 0.030),
    (2, 60, 10, 90, 80.0, 20.0, 0.045),
    (3, 50, 10, 80, 60.0, 25.0, 0.020),
]
lines = [(1, 2, 0.04, 0.16), (1, 4, 0.06, 0.24), (2, 3, 0.05, 0.20), (2, 4, 0.05, 0.20), (3, 5, 0.06, 0.24), (4, 5, 0.04, 0.16), (1, 5, 0.10, 0.40)]

case = {"name": "OPF test 5-bus", "base_mva": BASE_MVA, "base_kv": BASE_KV, "unit": "pu", "vmin": 0.95, "vmax": 1.05,
        "buses": [], "gens": [], "branches": []}
for i, (n, t, v, pd, qd) in enumerate(buses, 1):
    b = {"id": i, "name": n, "type": t, "x": 100 + 150 * i, "y": 150 + 60 * (i % 2)}
    if v:
        b["vm"] = v
    if pd:
        b["pd"], b["qd"] = pd, qd
    case["buses"].append(b)
for bus, p0, pmin, pmax, a, b, c in gens:
    g = {"bus": bus, "pg": p0, "vg": buses[bus - 1][2], "qmax": 200, "qmin": -200, "pmin": pmin, "pmax": pmax, "cost": {"a": a, "b": b, "c": c}}
    case["gens"].append(g)
for f, t, r, x in lines:
    case["branches"].append({"from": f, "to": t, "r": r, "x": x})
os.makedirs(os.path.join(root, "tests", "data"), exist_ok=True)
json.dump(case, open(os.path.join(root, "tests", "data", "opf_case.json"), "w"), indent=1)

net = pp.create_empty_network(sn_mva=BASE_MVA)
idx = []
for i, (n, t, v, pd, qd) in enumerate(buses):
    lo, hi = (v, v) if v else (0.9, 1.1)
    idx.append(pp.create_bus(net, BASE_KV, min_vm_pu=lo - 1e-6 if v else lo, max_vm_pu=hi + 1e-6 if v else hi))
    if pd:
        pp.create_load(net, idx[-1], p_mw=pd, q_mvar=qd, controllable=False)
for k, (bus, p0, pmin, pmax, a, b, c) in enumerate(gens):
    v = buses[bus - 1][2]
    if k == 0:
        pp.create_ext_grid(net, idx[bus - 1], vm_pu=v, max_p_mw=pmax, min_p_mw=pmin, max_q_mvar=200, min_q_mvar=-200)
        pp.create_poly_cost(net, 0, "ext_grid", cp0_eur=a, cp1_eur_per_mw=b, cp2_eur_per_mw2=c)
    else:
        g = pp.create_gen(net, idx[bus - 1], p_mw=p0, vm_pu=v, max_p_mw=pmax, min_p_mw=pmin, max_q_mvar=200, min_q_mvar=-200, controllable=True)
        pp.create_poly_cost(net, g, "gen", cp0_eur=a, cp1_eur_per_mw=b, cp2_eur_per_mw2=c)
for f, t, r, x in lines:
    pp.create_line_from_parameters(net, idx[f - 1], idx[t - 1], 1.0, r * ZB, x * ZB, c_nf_per_km=0, max_i_ka=100.0)
pp.runopp(net, verbose=False, numba=False)
P = [float(net.res_ext_grid.p_mw.iloc[0])] + [float(v) for v in net.res_gen.p_mw.values]
out = {"p": P, "cost": float(net.res_cost), "vm": [float(v) for v in net.res_bus.vm_pu.values], "loss": float(net.res_line.pl_mw.sum())}
json.dump(out, open(os.path.join(root, "tests", "opf_reference.json"), "w"))
print(out)
