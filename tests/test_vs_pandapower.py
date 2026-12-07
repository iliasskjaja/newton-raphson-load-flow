"""Cross-check against pandapower on the 3-bus case and on random meshed networks."""
import numpy as np
import pytest

pp = pytest.importorskip("pandapower")

from newton_loadflow import solve, Network, Bus, BusType, Line
from newton_loadflow.cases import three_bus_20kv


def to_pandapower(net: Network):
    p = pp.create_empty_network(sn_mva=net.base_mva)
    idx = [pp.create_bus(p, net.base_kv) for _ in net.buses]
    for i, b in enumerate(net.buses):
        if b.kind is BusType.SWING:
            pp.create_ext_grid(p, idx[i], vm_pu=b.vm, va_degree=b.va_deg)
        elif b.kind is BusType.PV:
            pp.create_gen(p, idx[i], p_mw=b.p_gen_mw, vm_pu=b.vm)
        if b.p_load_mw or b.q_load_mvar:
            pp.create_load(p, idx[i], p_mw=b.p_load_mw, q_mvar=b.q_load_mvar)
    for ln in net.lines:
        pp.create_line_from_parameters(
            p, idx[ln.from_bus], idx[ln.to_bus], 1.0, ln.r_ohm, ln.x_ohm,
            c_nf_per_km=ln.b_siemens / (2 * np.pi * 50) * 1e9, max_i_ka=10.0)
    pp.runpp(p, algorithm="nr", tolerance_mva=1e-10, numba=False)
    return p


def compare(net):
    ours = solve(net)
    ref = to_pandapower(net)
    assert np.allclose(ours.vm, ref.res_bus.vm_pu.values, atol=1e-6)
    assert np.allclose(ours.va_deg, ref.res_bus.va_degree.values, atol=1e-4)
    assert ours.total_loss_mw == pytest.approx(ref.res_line.pl_mw.sum(), abs=1e-5)


def test_three_bus_matches_pandapower():
    compare(three_bus_20kv())


@pytest.mark.parametrize("seed", range(8))
def test_random_networks_match_pandapower(seed):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(5, 10))
    net = Network(20.0, 100.0)
    net.add_bus(Bus("s", BusType.SWING, vm=1.03))
    for i in range(1, n):
        if i % 4 == 0:
            net.add_bus(Bus("g%d" % i, BusType.PV, vm=float(rng.uniform(1.0, 1.03)), p_gen_mw=float(rng.uniform(5, 20))))
        else:
            net.add_bus(Bus("l%d" % i, BusType.PQ, p_load_mw=float(rng.uniform(2, 12)), q_load_mvar=float(rng.uniform(0.5, 6))))
    for i in range(1, n):  # spanning chain plus extra meshes
        net.add_line(Line(int(rng.integers(0, i)), i, float(rng.uniform(0.1, 0.6)), float(rng.uniform(0.3, 1.5)), b_siemens=float(rng.uniform(0, 2e-4))))
    for _ in range(3):
        a, b = rng.choice(n, 2, replace=False)
        net.add_line(Line(int(a), int(b), float(rng.uniform(0.1, 0.6)), float(rng.uniform(0.3, 1.5))))
    compare(net)
