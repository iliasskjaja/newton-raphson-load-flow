"""Write tests/reference.json: results of the Python solver (itself checked against pandapower in the test suite)
that the browser engine must reproduce. Run: python scripts/make_reference.py"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from newton_loadflow import load_case, solve, n_minus_1, loading_margin  # noqa: E402

out = {}
for case in ("three_bus", "ieee14", "ieee30"):
    net = load_case(case)
    entry = {}
    for method in ("newton", "fast_decoupled", "gauss_seidel"):
        r = solve(net, method=method)
        entry[method] = {"vm": r.vm.tolist(), "va": r.va_deg.tolist(), "loss": r.total_loss_mw, "iterations": r.iterations}
    r = solve(net, flat_start=True)
    entry["flat"] = {"vm": r.vm.tolist(), "iterations": r.iterations, "history": r.mismatch_history}
    r = solve(net, enforce_q_limits=True)
    entry["qlim"] = {"vm": r.vm.tolist(), "limited": sorted(r.q_limited.items())}
    entry["flows_p_from"] = solve(net).branch_p_from_mw.tolist()
    entry["n1"] = [[c.element, c.status, c.vm_min, len(c.voltage_violations)] for c in n_minus_1(net)]
    entry["margin"] = loading_margin(net).max_lambda
    out[case] = entry
json.dump(out, open(os.path.join(os.path.dirname(__file__), "..", "tests", "reference.json"), "w"))
