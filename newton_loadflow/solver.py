"""Newton-Raphson solver in polar coordinates with an analytic Jacobian."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List

import numpy as np

from .network import BusType, Network


class ConvergenceError(RuntimeError):
    pass


@dataclass
class LoadFlowResult:
    vm: np.ndarray             # voltage magnitudes [pu]
    va_deg: np.ndarray         # voltage angles [deg]
    p_inj_mw: np.ndarray       # net injection at each bus [MW]
    q_inj_mvar: np.ndarray     # net injection at each bus [Mvar]
    p_gen_mw: np.ndarray       # generation needed at each bus [MW]
    q_gen_mvar: np.ndarray     # reactive generation at each bus [Mvar]
    line_loss_mw: np.ndarray   # active loss per line [MW]
    total_loss_mw: float
    iterations: int
    mismatch_history: List[float]
    converged: bool = True
    method: str = "newton"
    branch_p_from_mw: np.ndarray = None   # active power entering each line at the from end [MW]
    branch_q_from_mvar: np.ndarray = None
    branch_p_to_mw: np.ndarray = None
    branch_q_to_mvar: np.ndarray = None
    branch_s_mva: np.ndarray = None       # max(|S_from|, |S_to|) per line [MVA]
    q_limited: Dict[str, str] = field(default_factory=dict)  # bus name -> 'Qmax' or 'Qmin' when a PV bus was switched to PQ


def _power_injections(y: np.ndarray, v: np.ndarray) -> np.ndarray:
    return v * np.conj(y @ v)


def jacobian(y: np.ndarray, vm: np.ndarray, va: np.ndarray, pvpq: np.ndarray, pq: np.ndarray) -> np.ndarray:
    """Analytic Jacobian [[dP/dtheta, dP/dV], [dQ/dtheta, dQ/dV]] for the unknown set."""
    v = vm * np.exp(1j * va)
    i_bus = y @ v
    # Matrix forms of the partial derivatives of S = V conj(Y V)
    diag_v = np.diag(v)
    diag_i = np.diag(i_bus)
    diag_vn = np.diag(v / vm)
    ds_dva = 1j * diag_v @ np.conj(diag_i - y @ diag_v)
    ds_dvm = diag_v @ np.conj(y @ diag_vn) + np.conj(diag_i) @ diag_vn
    j11 = ds_dva[np.ix_(pvpq, pvpq)].real
    j12 = ds_dvm[np.ix_(pvpq, pq)].real
    j21 = ds_dva[np.ix_(pq, pvpq)].imag
    j22 = ds_dvm[np.ix_(pq, pq)].imag
    return np.block([[j11, j12], [j21, j22]])


METHODS = ("newton", "fast_decoupled", "gauss_seidel")


def _solve_once(net: Network, kinds: List[BusType], q_fixed: Dict[int, float], tol: float, max_iter: int,
                flat_start: bool, method: str = "newton") -> LoadFlowResult:
    n = len(net.buses)
    y = net.ybus()
    pv = np.array([i for i, k in enumerate(kinds) if k is BusType.PV], dtype=int)
    pq = np.array([i for i, k in enumerate(kinds) if k is BusType.PQ], dtype=int)
    pvpq = np.concatenate([pv, pq]).astype(int)

    vm = np.array([b.vm for b in net.buses], dtype=float)
    va = np.deg2rad([b.va_deg for b in net.buses])
    if flat_start:
        vm[pq] = 1.0
        va[pvpq] = 0.0

    p_spec = net.p_spec_pu()
    q_spec = net.q_spec_pu()
    for i, q in q_fixed.items():  # PV buses switched to PQ at a reactive limit
        q_spec[i] = (q - net.buses[i].q_load_mvar) / net.base_mva

    history: List[float] = []
    converged = False
    it = 0

    def mismatch(vm_, va_):
        s_ = _power_injections(y, vm_ * np.exp(1j * va_))
        return np.concatenate([(p_spec - s_.real)[pvpq], (q_spec - s_.imag)[pq]]), s_

    if method == "newton":
        for it in range(max_iter + 1):
            mis, _ = mismatch(vm, va)
            err = float(np.max(np.abs(mis))) if mis.size else 0.0
            history.append(err)
            if err < tol:
                converged = True
                break
            if it == max_iter:
                break
            jac = jacobian(y, vm, va, pvpq, pq)
            try:
                dx = np.linalg.solve(jac, mis)
            except np.linalg.LinAlgError as exc:
                raise ConvergenceError("singular Jacobian") from exc
            va[pvpq] += dx[: len(pvpq)]
            vm[pq] += dx[len(pvpq):]
    elif method == "fast_decoupled":
        bp = -net.ybus("xb").imag[np.ix_(pvpq, pvpq)]
        bpp = -y.imag[np.ix_(pq, pq)]
        try:
            bp_inv = np.linalg.inv(bp) if len(pvpq) else bp
            bpp_inv = np.linalg.inv(bpp) if len(pq) else bpp
        except np.linalg.LinAlgError as exc:
            raise ConvergenceError("singular B matrix") from exc
        for it in range(max_iter + 1):
            mis, _ = mismatch(vm, va)
            err = float(np.max(np.abs(mis))) if mis.size else 0.0
            history.append(err)
            if err < tol:
                converged = True
                break
            if it == max_iter:
                break
            mp, _ = mismatch(vm, va)
            va[pvpq] += bp_inv @ (mp[: len(pvpq)] / vm[pvpq])
            mq, _ = mismatch(vm, va)
            if len(pq):
                vm[pq] += bpp_inv @ (mq[len(pvpq):] / vm[pq])
            if not np.all(np.isfinite(vm)):
                raise ConvergenceError("diverged")
    elif method == "gauss_seidel":
        v = vm * np.exp(1j * va)
        sw = [i for i, k in enumerate(kinds) if k is BusType.SWING]
        for it in range(max_iter + 1):
            mis, _ = mismatch(np.abs(v), np.angle(v))
            err = float(np.max(np.abs(mis))) if mis.size else 0.0
            history.append(err)
            if err < tol:
                converged = True
                break
            if it == max_iter:
                break
            for i in pvpq:
                yi = y[i]
                sigma = yi @ v - yi[i] * v[i]
                if kinds[i] is BusType.PV:
                    q_i = -(np.conj(v[i]) * (yi @ v)).imag
                    s_i = complex(p_spec[i], q_i)
                else:
                    s_i = complex(p_spec[i], q_spec[i])
                vn = (np.conj(s_i) / np.conj(v[i]) - sigma) / yi[i]
                if kinds[i] is BusType.PV:
                    vn = vm[i] * vn / abs(vn)
                v[i] = vn
            if not np.all(np.isfinite(v)):
                raise ConvergenceError("diverged")
        vm, va = np.abs(v), np.angle(v)
    else:
        raise ValueError("unknown method %r, choose from %s" % (method, ", ".join(METHODS)))

    if not converged:
        raise ConvergenceError("no convergence after %d iterations (mismatch %.3e pu)" % (max_iter, history[-1]))

    v = vm * np.exp(1j * va)
    s = _power_injections(y, v)
    base = net.base_mva
    p_load = np.array([b.p_load_mw for b in net.buses])
    q_load = np.array([b.q_load_mvar for b in net.buses])
    p_gen = s.real * base + p_load
    q_gen = s.imag * base + q_load

    sf, st = net.branch_flows(v)
    losses_arr = (sf + st).real
    s_mva = np.maximum(np.abs(sf), np.abs(st))

    return LoadFlowResult(
        vm=vm, va_deg=np.rad2deg(va), p_inj_mw=s.real * base, q_inj_mvar=s.imag * base,
        p_gen_mw=p_gen, q_gen_mvar=q_gen, line_loss_mw=losses_arr,
        total_loss_mw=float(losses_arr.sum()), iterations=it, mismatch_history=history, method=method,
        branch_p_from_mw=sf.real, branch_q_from_mvar=sf.imag, branch_p_to_mw=st.real, branch_q_to_mvar=st.imag,
        branch_s_mva=s_mva,
    )


def solve(net: Network, tol: float = 1e-8, max_iter: int = None, flat_start: bool = False,
          enforce_q_limits: bool = False, max_outer: int = 20, method: str = "newton") -> LoadFlowResult:
    """Solve the AC power flow of ``net``.

    ``method`` is ``"newton"`` (full Newton-Raphson), ``"fast_decoupled"`` (XB fast decoupled) or
    ``"gauss_seidel"``.

    Convergence is declared when the largest power mismatch is below ``tol`` pu.

    With ``enforce_q_limits=True`` a PV bus whose reactive generation leaves
    [q_min_mvar, q_max_mvar] is switched to PQ with Q fixed at the violated limit
    and the flow is solved again, until no PV bus violates its limits.
    """
    net.validate()
    if max_iter is None:
        max_iter = {"newton": 30, "fast_decoupled": 100, "gauss_seidel": 20000}.get(method, 30)
    kinds = [b.kind if b.gen_in_service or b.kind is BusType.SWING else BusType.PQ for b in net.buses]
    q_fixed: Dict[int, float] = {}
    limited: Dict[str, str] = {}
    res = _solve_once(net, kinds, q_fixed, tol, max_iter, flat_start, method)
    if not enforce_q_limits:
        return res
    for _ in range(max_outer):
        changed = False
        for i, b in enumerate(net.buses):
            if kinds[i] is not BusType.PV:
                continue
            q = res.q_gen_mvar[i]
            if b.q_max_mvar is not None and q > b.q_max_mvar + 1e-9:
                kinds[i], q_fixed[i], limited[b.name], changed = BusType.PQ, b.q_max_mvar, "Qmax", True
            elif b.q_min_mvar is not None and q < b.q_min_mvar - 1e-9:
                kinds[i], q_fixed[i], limited[b.name], changed = BusType.PQ, b.q_min_mvar, "Qmin", True
        if not changed:
            res.q_limited = dict(limited)
            return res
        res = _solve_once(net, kinds, q_fixed, tol, max_iter, flat_start, method)
    raise ConvergenceError("reactive limit switching did not settle")
