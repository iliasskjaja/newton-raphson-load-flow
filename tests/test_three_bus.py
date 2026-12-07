import numpy as np
import pytest

from newton_loadflow import solve, ConvergenceError, Network, Bus, BusType, Line
from newton_loadflow.cases import three_bus_20kv


def test_reference_values():
    res = solve(three_bus_20kv())
    assert res.vm[2] == pytest.approx(0.968, abs=5e-4)
    assert res.total_loss_mw == pytest.approx(2.47, abs=5e-3)
    assert res.vm[0] == 1.02 and res.vm[1] == 1.01


def test_power_balance():
    net = three_bus_20kv()
    res = solve(net)
    generated = res.p_gen_mw.sum()
    consumed = sum(b.p_load_mw for b in net.buses)
    assert generated - consumed == pytest.approx(res.total_loss_mw, abs=1e-6)


def test_quadratic_convergence():
    res = solve(three_bus_20kv())
    h = res.mismatch_history
    assert res.iterations <= 5
    assert h[-1] < 1e-8
    assert h[3] < h[2] ** 1.5  # roughly quadratic once close to the solution


def test_flat_start_gives_same_answer():
    a = solve(three_bus_20kv())
    b = solve(three_bus_20kv(), flat_start=True)
    assert np.allclose(a.vm, b.vm, atol=1e-8)
    assert np.allclose(a.va_deg, b.va_deg, atol=1e-6)


def test_divergence_is_reported():
    net = three_bus_20kv()
    net.buses[2].p_load_mw = 900.0  # far beyond the loadability limit
    with pytest.raises(ConvergenceError):
        solve(net)


def test_needs_one_swing_bus():
    net = Network(20, 100)
    net.add_bus(Bus("a", BusType.PQ))
    net.add_bus(Bus("b", BusType.PQ))
    net.add_line(Line(0, 1, 0.1, 0.3))
    with pytest.raises(ValueError):
        solve(net)
