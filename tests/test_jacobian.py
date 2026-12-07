import numpy as np

from newton_loadflow.cases import three_bus_20kv
from newton_loadflow.solver import jacobian


def test_analytic_jacobian_matches_finite_differences():
    net = three_bus_20kv()
    y = net.ybus()
    vm = np.array([1.02, 1.01, 0.97])
    va = np.array([0.0, -0.02, -0.05])
    pv, pq = np.array([1]), np.array([2])
    pvpq = np.array([1, 2])

    def f(x):
        a = va.copy(); m = vm.copy()
        a[pvpq] = x[:2]; m[pq] = x[2:]
        v = m * np.exp(1j * a)
        s = v * np.conj(y @ v)
        return np.concatenate([s.real[pvpq], s.imag[pq]])

    x0 = np.concatenate([va[pvpq], vm[pq]])
    num = np.zeros((3, 3))
    h = 1e-7
    for k in range(3):
        d = np.zeros(3); d[k] = h
        num[:, k] = (f(x0 + d) - f(x0 - d)) / (2 * h)
    assert np.allclose(jacobian(y, vm, va, pvpq, pq), num, atol=1e-5)
