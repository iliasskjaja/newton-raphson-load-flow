"""Ready-made test networks."""
from .network import Bus, BusType, Line, Network


def three_bus_20kv() -> Network:
    """3-bus 20 kV / 100 MVA network: swing, PV generator and a PQ load."""
    net = Network(base_kv=20.0, base_mva=100.0)
    net.add_bus(Bus("JB1", BusType.SWING, vm=1.02))
    net.add_bus(Bus("JB2", BusType.PV, vm=1.01, p_gen_mw=40.0))
    net.add_bus(Bus("JB3", BusType.PQ, p_load_mw=120.0, q_load_mvar=60.0))
    net.add_line(Line(0, 1, 0.08, 0.32))
    net.add_line(Line(1, 2, 0.08, 0.32))
    net.add_line(Line(0, 2, 0.12, 0.48))
    return net
