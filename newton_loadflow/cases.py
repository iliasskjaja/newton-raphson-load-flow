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


def three_bus_20kv_qlim(load_factor: float = 1.0) -> Network:
    """Same network with reactive limits on the JB2 generator (-30 / +35 Mvar).

    ``load_factor`` scales the JB3 load (1.3 is the +30 % case).
    """
    net = three_bus_20kv()
    net.buses[1].q_min_mvar, net.buses[1].q_max_mvar = -30.0, 35.0
    net.buses[2].p_load_mw *= load_factor
    net.buses[2].q_load_mvar *= load_factor
    return net


# ---- JSON cases (shared with the web tool in docs/cases) ----
import json as _json
import os as _os

_CASE_DIR = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))), "docs", "cases")


def available_cases():
    """Names of the JSON cases shipped in docs/cases."""
    if not _os.path.isdir(_CASE_DIR):
        return []
    return sorted(f[:-5] for f in _os.listdir(_CASE_DIR) if f.endswith(".json") and f != "index.json")


def load_case(name_or_path: str) -> Network:
    """Load a bundled case ('ieee14', 'ieee30', 'three_bus') or any JSON file in the same format."""
    path = name_or_path if name_or_path.endswith(".json") else _os.path.join(_CASE_DIR, name_or_path + ".json")
    with open(path) as fh:
        return Network.from_dict(_json.load(fh))
