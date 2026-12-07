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


def _solve_once(net: Network, kinds: List[BusType], q_fixed: Dict[int, float], tol: float, max_iter: int,
                flat_start: bool) -> LoadFlowResult:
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
    for it in range(max_iter + 1):
        v = vm * np.exp(1j * va)
        s = _power_injections(y, v)
        mis = np.concatenate([(p_spec - s.real)[pvpq], (q_spec - s.imag)[pq]])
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

    if not converged:
        raise ConvergenceError("no convergence after %d iterations (mismatch %.3e pu)" % (max_iter, history[-1]))

    v = vm * np.exp(1j * va)
    s = _power_injections(y, v)
    base = net.base_mva
    p_load = np.array([b.p_load_mw for b in net.buses])
    q_load = np.array([b.q_load_mvar for b in net.buses])
    p_gen = s.real * base + p_load
    q_gen = s.imag * base + q_load

    zb = net.z_base
    losses = []
    for ln in net.lines:
        i, j = ln.from_bus, ln.to_bus
        z = complex(ln.r_ohm, ln.x_ohm) / zb
        ysh = 1j * ln.b_siemens * zb / 2.0
        i_series = (v[i] - v[j]) / z
        s_loss = (v[i] * np.conj(i_series + ysh * v[i]) + v[j] * np.conj(-i_series + ysh * v[j]))
        losses.append(s_loss.real * base)
    losses_arr = np.array(losses)

    return LoadFlowResult(
        vm=vm, va_deg=np.rad2deg(va), p_inj_mw=s.real * base, q_inj_mvar=s.imag * base,
        p_gen_mw=p_gen, q_gen_mvar=q_gen, line_loss_mw=losses_arr,
        total_loss_mw=float(losses_arr.sum()), iterations=it, mismatch_history=history,
    )


def solve(net: Network, tol: float = 1e-8, max_iter: int = 30, flat_start: bool = False,
          enforce_q_limits: bool = False, max_outer: int = 20) -> LoadFlowResult:
    """Solve the AC power flow of ``net``.

    Convergence is declared when the largest power mismatch is below ``tol`` pu.

    With ``enforce_q_limits=True`` a PV bus whose reactive generation leaves
    [q_min_mvar, q_max_mvar] is switched to PQ with Q fixed at the violated limit
    and the flow is solved again, until no PV bus violates its limits.
    """
    net.validate()
    kinds = [b.kind for b in net.buses]
    q_fixed: Dict[int, float] = {}
    limited: Dict[str, str] = {}
    res = _solve_once(net, kinds, q_fixed, tol, max_iter, flat_start)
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
        res = _solve_once(net, kinds, q_fixed, tol, max_iter, flat_start)
    raise ConvergenceError("reactive limit switching did not settle")
