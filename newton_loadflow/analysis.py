"""Network studies built on the solver: N-1 contingencies and loading margin."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from .network import BusType, Network
from .solver import ConvergenceError, LoadFlowResult, solve


@dataclass
class Contingency:
    kind: str                  # "line" or "generator"
    element: str               # description of what was removed
    index: int
    status: str                # "ok", "violations", "islanded" or "no convergence"
    vm_min: Optional[float] = None
    vm_min_bus: Optional[str] = None
    vm_max: Optional[float] = None
    voltage_violations: List[str] = field(default_factory=list)
    overloads: List[str] = field(default_factory=list)
    total_loss_mw: Optional[float] = None


def _line_name(net: Network, k: int) -> str:
    ln = net.lines[k]
    return "%s-%s" % (net.buses[ln.from_bus].name, net.buses[ln.to_bus].name)


def n_minus_1(net: Network, vmin: Optional[float] = None, vmax: Optional[float] = None, method: str = "newton",
              include_generators: bool = True, enforce_q_limits: bool = False) -> List[Contingency]:
    """Remove each in-service line (and each non-swing generator) one at a time and re-solve.

    Voltage limits default to the case limits (``net.vmin``, ``net.vmax``, 0.95 to 1.05 pu unless the case says otherwise) and are checked on buses whose voltage is not held by a
    generator (PQ buses, and PV buses that hit a reactive limit). Buses that already violate the limits
    in the intact network are not reported again. Line overloads are only checked for lines that have a
    thermal rating (``rate_mva`` > 0).
    """
    vmin = net.vmin if vmin is None else vmin
    vmax = net.vmax if vmax is None else vmax
    # buses that already violate the limits in the intact network are not counted again in each outage
    pre = set()
    try:
        r0 = solve(net, method=method, enforce_q_limits=enforce_q_limits)
        for i, b in enumerate(net.buses):
            reg = b.kind is not BusType.PQ and b.name not in r0.q_limited and (b.kind is BusType.SWING or b.gen_in_service)
            if not reg and (r0.vm[i] < vmin or r0.vm[i] > vmax):
                pre.add(i)
    except ConvergenceError:
        pass
    out: List[Contingency] = []
    cases = [("line", k) for k, ln in enumerate(net.lines) if ln.in_service]
    if include_generators:
        cases += [("generator", i) for i, b in enumerate(net.buses)
                  if b.gen_in_service and b.kind is BusType.PV and b.p_gen_mw > 0]
    for kind, idx in cases:
        n2 = net.copy()
        if kind == "line":
            n2.lines[idx].in_service = False
            name = _line_name(net, idx)
        else:
            n2.buses[idx].gen_in_service = False
            name = "generator at " + net.buses[idx].name
        c = Contingency(kind, name, idx, "ok")
        if len(n2.islands()) > 1:
            c.status = "islanded"
            out.append(c)
            continue
        try:
            r = solve(n2, method=method, enforce_q_limits=enforce_q_limits)
        except ConvergenceError:
            c.status = "no convergence"
            out.append(c)
            continue
        c.total_loss_mw = r.total_loss_mw
        i_min, i_max = int(np.argmin(r.vm)), int(np.argmax(r.vm))
        c.vm_min, c.vm_min_bus, c.vm_max = float(r.vm[i_min]), net.buses[i_min].name, float(r.vm[i_max])
        for i, b in enumerate(net.buses):
            regulated = b.kind is not BusType.PQ and b.name not in r.q_limited and (b.kind is BusType.SWING or b.gen_in_service)
            if regulated or i in pre:  # voltage held by a generator, or already outside the limits before the outage
                continue
            if r.vm[i] < vmin or r.vm[i] > vmax:
                c.voltage_violations.append("%s %.4f pu" % (b.name, r.vm[i]))
        for k, ln in enumerate(n2.lines):
            if ln.in_service and ln.rate_mva > 0 and r.branch_s_mva[k] > ln.rate_mva:
                c.overloads.append("%s %.0f%%" % (_line_name(net, k), 100 * r.branch_s_mva[k] / ln.rate_mva))
        if c.voltage_violations or c.overloads:
            c.status = "violations"
        out.append(c)
    return out


@dataclass
class LoadingCurve:
    lambdas: List[float]
    vm_min: List[float]        # lowest bus voltage at each step [pu]
    vm_min_bus: List[str]
    max_lambda: float          # largest load multiplier that still solved
    base_load_mw: float


def loading_margin(net: Network, method: str = "newton", step: float = 0.05, tol_lambda: float = 1e-3,
                   max_lambda: float = 20.0, scale_generation: bool = True) -> LoadingCurve:
    """Scale every load (and PV generator P when ``scale_generation``) by lambda until the flow no longer solves.

    The load multiplier is raised in steps, then bisected between the last solved and the first failed
    value. This finds the point where Newton-Raphson stops converging, close to the nose of the PV curve;
    it does not trace the lower (unstable) branch.
    """
    base = net.copy()

    def run(lam: float) -> Optional[LoadFlowResult]:
        n2 = base.copy()
        for b in n2.buses:
            b.p_load_mw *= lam
            b.q_load_mvar *= lam
            if scale_generation and b.kind is BusType.PV:
                b.p_gen_mw *= lam
        try:
            return solve(n2, method=method)
        except ConvergenceError:
            return None

    lams, vmins, names = [], [], []

    def record(lam, r):
        i = int(np.argmin(r.vm))
        lams.append(lam); vmins.append(float(r.vm[i])); names.append(net.buses[i].name)

    r0 = run(1.0)
    if r0 is None:
        raise ConvergenceError("the base case does not converge")
    lam, last_ok = 1.0, 1.0
    record(1.0, r0)
    while lam < max_lambda:
        lam += step
        r = run(lam)
        if r is None:
            break
        last_ok = lam
        record(lam, r)
    lo, hi = last_ok, lam
    while hi - lo > tol_lambda and hi < max_lambda:
        mid = (lo + hi) / 2
        r = run(mid)
        if r is None:
            hi = mid
        else:
            lo = mid
            record(mid, r)
    order = np.argsort(lams)
    lams = [lams[i] for i in order]
    return LoadingCurve(lams, [vmins[i] for i in order], [names[i] for i in order], lo,
                        sum(b.p_load_mw for b in base.buses))
