import numpy as np
import pytest

from newton_loadflow import solve
from newton_loadflow.cases import three_bus_20kv_qlim


def test_nominal_case_stays_pv():
    res = solve(three_bus_20kv_qlim(1.0), enforce_q_limits=True)
    assert res.q_limited == {}
    assert res.vm[1] == pytest.approx(1.01)
    assert res.q_gen_mvar[1] == pytest.approx(31.80, abs=0.01)


def test_plus_30_percent_hits_qmax():
    res = solve(three_bus_20kv_qlim(1.3), enforce_q_limits=True, flat_start=True)
    assert res.q_limited == {"JB2": "Qmax"}
    assert res.q_gen_mvar[1] == pytest.approx(35.0, abs=1e-6)
    assert res.vm[1] == pytest.approx(1.000, abs=5e-4)
    assert res.vm[2] == pytest.approx(0.9463, abs=1e-4)
    assert res.p_gen_mw[0] == pytest.approx(120.58, abs=0.01)
    assert res.total_loss_mw == pytest.approx(4.581, abs=1e-3)
    assert res.vm[2] < 0.95


def test_limits_ignored_when_not_enforced():
    res = solve(three_bus_20kv_qlim(1.3))
    assert res.q_gen_mvar[1] > 35.0
    assert res.vm[2] == pytest.approx(0.9526, abs=1e-4)


def test_matches_pandapower_with_enforce_q_lims():
    pp = pytest.importorskip("pandapower")
    net = three_bus_20kv_qlim(1.3)
    pn = pp.create_empty_network(sn_mva=net.base_mva)
    idx = [pp.create_bus(pn, vn_kv=net.base_kv) for _ in net.buses]
    pp.create_ext_grid(pn, idx[0], vm_pu=1.02)
    pp.create_gen(pn, idx[1], p_mw=40.0, vm_pu=1.01, min_q_mvar=-30.0, max_q_mvar=35.0)
    pp.create_load(pn, idx[2], p_mw=net.buses[2].p_load_mw, q_mvar=net.buses[2].q_load_mvar)
    for ln in net.lines:
        pp.create_line_from_parameters(pn, idx[ln.from_bus], idx[ln.to_bus], length_km=1.0,
                                       r_ohm_per_km=ln.r_ohm, x_ohm_per_km=ln.x_ohm, c_nf_per_km=0.0, max_i_ka=10.0)
    pp.runpp(pn, enforce_q_lims=True, tolerance_mva=1e-10)
    res = solve(net, enforce_q_limits=True)
    assert np.allclose(res.vm, pn.res_bus.vm_pu.values, atol=1e-6)
    assert np.allclose(res.va_deg, pn.res_bus.va_degree.values, atol=1e-5)
    assert res.q_gen_mvar[1] == pytest.approx(pn.res_gen.q_mvar.values[0], abs=1e-3)
