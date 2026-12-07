"""Convert a MATPOWER case file (.m) into the JSON case format used by the library and the web tool.

    python scripts/import_matpower.py case14.m docs/cases/ieee14.json "IEEE 14-bus"
"""
import json
import re
import sys


def _matrix(text, name):
    m = re.search(r"mpc\.%s\s*=\s*\[(.*?)\];" % name, text, re.S)
    rows = []
    for line in m.group(1).split(";"):
        line = line.split("%")[0].strip()
        if line:
            rows.append([float(v) for v in line.split()])
    return rows


def convert(path, title, source, layout=True):
    text = open(path).read()
    base = float(re.search(r"mpc\.baseMVA\s*=\s*([\d.]+)", text).group(1))
    kinds = {1: "pq", 2: "pv", 3: "swing"}
    buses = []
    for r in _matrix(text, "bus"):
        buses.append({"id": int(r[0]), "type": kinds[int(r[1])], "pd": r[2], "qd": r[3], "gs": r[4], "bs": r[5],
                      "vm": r[7], "va": r[8], "base_kv": r[9]})
    gens = []
    for r in _matrix(text, "gen"):
        if r[7] <= 0:
            continue
        gens.append({"bus": int(r[0]), "pg": r[1], "qg": r[2], "qmax": r[3], "qmin": r[4], "vg": r[5]})
    branches = []
    for r in _matrix(text, "branch"):
        branches.append({"from": int(r[0]), "to": int(r[1]), "r": r[2], "x": r[3], "b": r[4], "rate": r[5],
                         "tap": r[8] if r[8] else 1.0, "shift": r[9], "status": int(r[10])})
    rows = _matrix(text, "bus")
    case = {"vmax": rows[0][11], "vmin": rows[0][12], "name": title, "source": source, "base_mva": base, "base_kv": 1.0, "unit": "pu",
            "buses": buses, "gens": gens, "branches": branches}
    if layout:
        import networkx as nx
        g = nx.Graph()
        g.add_nodes_from(b["id"] for b in buses)
        g.add_edges_from((b["from"], b["to"]) for b in branches)
        pos = nx.kamada_kawai_layout(g)
        xs = [p[0] for p in pos.values()]; ys = [p[1] for p in pos.values()]
        for b in buses:
            x, y = pos[b["id"]]
            b["x"] = round(60 + (x - min(xs)) / (max(xs) - min(xs)) * 880, 1)
            b["y"] = round(50 + (y - min(ys)) / (max(ys) - min(ys)) * 500, 1)
    return case


if __name__ == "__main__":
    src = ("MATPOWER case data (https://github.com/MATPOWER/matpower), converted from the IEEE Common Data Format "
           "archive of the University of Washington (https://labs.ece.uw.edu/pstca/)")
    json.dump(convert(sys.argv[1], sys.argv[3], src), open(sys.argv[2], "w"), indent=1)
