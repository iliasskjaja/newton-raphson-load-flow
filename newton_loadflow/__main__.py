"""Command line: python -m newton_loadflow ieee14 --method newton --n1"""
import argparse
import json
import sys

from . import ConvergenceError, METHODS, available_cases, load_case, loading_margin, n_minus_1, solve
from .report import format_report


def main(argv=None):
    ap = argparse.ArgumentParser(prog="newton_loadflow", description="AC load flow on a bundled case or a JSON file")
    ap.add_argument("case", help="bundled case (%s) or path to a JSON case" % ", ".join(available_cases()))
    ap.add_argument("--method", choices=METHODS, default="newton")
    ap.add_argument("--q-limits", action="store_true", help="enforce generator reactive limits")
    ap.add_argument("--n1", action="store_true", help="run the N-1 contingency table")
    ap.add_argument("--margin", action="store_true", help="find the loading margin")
    ap.add_argument("--json", action="store_true", help="print the result as JSON")
    a = ap.parse_args(argv)
    net = load_case(a.case)
    try:
        res = solve(net, method=a.method, enforce_q_limits=a.q_limits)
    except ConvergenceError as exc:
        print("no convergence:", exc, file=sys.stderr)
        return 1
    if a.json:
        print(json.dumps({"vm": res.vm.tolist(), "va_deg": res.va_deg.tolist(), "iterations": res.iterations,
                          "total_loss_mw": res.total_loss_mw}))
    else:
        print(format_report(net, res))
    if a.n1:
        print("\nN-1 contingencies")
        for c in n_minus_1(net, method=a.method):
            extra = "; ".join(c.voltage_violations + c.overloads)
            print("  %-22s %-14s %s" % (c.element, c.status, extra))
    if a.margin:
        cur = loading_margin(net, method=a.method)
        print("\nLoading margin: load can grow to x%.3f (%.1f MW) before the flow stops converging"
              % (cur.max_lambda, cur.max_lambda * cur.base_load_mw))
    return 0


if __name__ == "__main__":
    sys.exit(main())
