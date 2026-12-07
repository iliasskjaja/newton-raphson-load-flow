"""IEEE cases (taps, shunts, several generators), all three methods, N-1 and a modified network against pandapower."""
import numpy as np
import pytest

pp = pytest.importorskip("pandapower")
import pandapower.networks as ppn

from newton_loadflow import solve, load_case, n_minus_1, loading_margin, Network, BusType, ConvergenceError
from newton_loadflow.cases import three_bus_20kv


def ppc_of(net: Network):
    """Build a MATPOWER-style ppc dict from one of our networks (independent of the JSON loader)."""
    zb = net.z_base
    kinds = {BusType.PQ: 1, BusType.PV: 2, BusType.SWING: 3}
    bus = [[i + 1, kinds[b.kind] if (b.gen_in_service or b.kind is BusType.SWING) else 1, b.p_load_mw, b.q_load_mvar,
            b.gs_mw, b.bs_mvar, 1, b.vm, 0, 1.0, 1, 1.1, 0.9] for i, b in enumerate(net.buses)]
    gen = [[i + 1, b.p_gen_mw if b.kind is BusType.PV else 0, 0, 9999, -9999, b.vm, net.base_mva, 1, 9999, 0]
           + [0] * 11 for i, b in enumerate(net.buses) if b.kind is not BusType.PQ and (b.gen_in_service or b.kind is BusType.SWING)]
    br = [[l.from_bus + 1, l.to_bus + 1, l.r_ohm / zb, l.x_ohm / zb, l.b_siemens * zb, 0, 0, 0,
           0 if l.tap == 1 and l.shift_deg == 0 else l.tap, l.shift_deg, int(l.in_service), -360, 360] for l in net.lines]
    return {"version": "2", "baseMVA": net.base_mva, "bus": np.array(bus, float), "gen": np.array(gen, float),
            "branch": np.array(br, float)}


def reference(net):
    from pandapower.converter.pypower.from_ppc import from_ppc
    p = from_ppc(ppc_of(net), f_hz=50)
    pp.runpp(p, algorithm="nr", tolerance_mva=1e-10, numba=False, init="flat")
    return p


def check(net, res, ref, vtol=1e-6, atol=1e-4):
    assert np.allclose(res.vm, ref.res_bus.vm_pu.values, atol=vtol)
    assert np.allclose(res.va_deg, ref.res_bus.va_degree.values, atol=atol)
    assert res.total_loss_mw == pytest.approx(ref.res_line.pl_mw.sum() + ref.res_trafo.pl_mw.sum(), abs=1e-4) \
        if len(ref.res_trafo) else True


@pytest.mark.parametrize("case,builtin", [("ieee14", ppn.case14), ("ieee30", ppn.case30)])
def test_ieee_cases_match_pandapower_builtin(case, builtin):
    """Our JSON data and solver against pandapower's own copy of the MATPOWER case."""
    res = solve(load_case(case))
    ref = builtin()
    pp.runpp(ref, algorithm="nr", tolerance_mva=1e-10, numba=False)
    assert np.allclose(res.vm, ref.res_bus.vm_pu.values, atol=1e-6)
    assert np.allclose(res.va_deg, ref.res_bus.va_degree.values, atol=1e-4)


def test_ieee14_known_losses():
    # Published MATPOWER result for case14: 13.393 MW total active loss.
    assert solve(load_case("ieee14")).total_loss_mw == pytest.approx(13.393, abs=1e-3)


@pytest.mark.parametrize("case", ["three_bus", "ieee14", "ieee30"])
@pytest.mark.parametrize("method", ["newton", "fast_decoupled", "gauss_seidel"])
def test_methods_agree(case, method):
    net = load_case(case)
    ref = solve(net)
    res = solve(net, method=method, tol=1e-9 if method != "gauss_seidel" else 1e-8)
    assert np.allclose(res.vm, ref.vm, atol=1e-5)
    assert np.allclose(res.va_deg, ref.va_deg, atol=1e-3)


def test_newton_converges_quadratically():
    h = solve(load_case("ieee14")).mismatch_history
    assert len(h) <= 8 and h[-1] < 1e-8 and h[1] < h[0] * 0.2


def test_branch_flows_balance():
    net = load_case("ieee14")
    r = solve(net)
    assert r.branch_p_from_mw.sum() + r.branch_p_to_mw.sum() == pytest.approx(r.total_loss_mw, abs=1e-9)
    # power leaving the swing bus through its lines equals its injection
    ln = [k for k, l in enumerate(net.lines) if l.from_bus == 0]
    assert r.branch_p_from_mw[ln].sum() == pytest.approx(r.p_inj_mw[0], abs=1e-6)


def test_modified_network_with_tap_shift_and_shunt_matches_pandapower():
    net = load_case("ieee14")
    net.lines[7].tap = 1.04          # edit the 4-7 transformer tap
    net.lines[8].shift_deg = 2.0     # 4-9 transformer (no line charging, so the pi-model conventions agree)
    net.buses[13].bs_mvar = 6.0      # add a capacitor at bus 14
    net.buses[2].p_load_mw += 15
    check(net, solve(net), reference(net))


def test_n_minus_1_line_outage_matches_pandapower():
    net = load_case("ieee14")
    table = n_minus_1(net, include_generators=False)
    k = [i for i, l in enumerate(net.lines) if (l.from_bus, l.to_bus) == (1, 3)][0]  # line 2-4
    n2 = net.copy()
    n2.lines[k].in_service = False
    ref = reference(n2)
    c = [t for t in table if t.index == k][0]
    assert c.vm_min == pytest.approx(ref.res_bus.vm_pu.min(), abs=1e-6)
    assert [t.status for t in table if t.element == "7-8"] == ["islanded"]


def test_generator_outage_moves_power_to_swing():
    net = load_case("ieee14")
    base = solve(net)
    n2 = net.copy()
    n2.buses[1].gen_in_service = False
    r = solve(n2)
    assert r.p_gen_mw[0] == pytest.approx(base.p_gen_mw[0] + 40.0 + (r.total_loss_mw - base.total_loss_mw), abs=0.5)


def test_loading_margin_three_bus():
    cur = loading_margin(three_bus_20kv())
    assert 4.0 < cur.max_lambda < 5.5
    # just above the margin the solver reports non-convergence
    net = three_bus_20kv()
    for b in net.buses:
        b.p_load_mw *= cur.max_lambda + 0.05
        b.q_load_mvar *= cur.max_lambda + 0.05
        if b.kind is BusType.PV:
            b.p_gen_mw *= cur.max_lambda + 0.05
    with pytest.raises(ConvergenceError):
        solve(net)


def test_json_roundtrip():
    net = load_case("ieee30")
    again = Network.from_dict(net.to_dict())
    a, b = solve(net), solve(again)
    assert np.allclose(a.vm, b.vm, atol=1e-12) and a.total_loss_mw == pytest.approx(b.total_loss_mw)


def test_islanded_network_is_rejected():
    net = load_case("ieee14")
    net.lines[13].in_service = False  # 7-8, bus 8 only has this line
    with pytest.raises(ValueError, match="islands"):
        solve(net)
