"""Short-circuit reference values from pandapower (IEC 60909) for tests/sc_reference.json."""
import json
import warnings
import pandapower as pp
import pandapower.shortcircuit as sc

warnings.filterwarnings("ignore")
case = json.load(open("docs/cases/three_bus.json"))
net = pp.create_empty_network(sn_mva=case["base_mva"])
kv = case["base_kv"]
for b in case["buses"]:
    pp.create_bus(net, vn_kv=kv, name=b["name"])
pp.create_ext_grid(net, 0, s_sc_max_mva=1000, s_sc_min_mva=1000, rx_max=0.1, rx_min=0.1, x0x_max=1.0, r0x0_max=0.1)
for br in case["branches"]:
    pp.create_line_from_parameters(net, br["from"] - 1, br["to"] - 1, 1.0, r_ohm_per_km=br["r"], x_ohm_per_km=br["x"], c_nf_per_km=0, max_i_ka=1,
                                   r0_ohm_per_km=3 * br["r"], x0_ohm_per_km=3 * br["x"], c0_nf_per_km=0)
out = {}
for f in ["3ph", "2ph", "1ph"]:
    sc.calc_sc(net, fault=f, case="max", ip=False, ith=False)
    out[f] = [round(v, 9) for v in net.res_bus_sc["ikss_ka"].tolist()]
json.dump(out, open("tests/sc_reference.json", "w"), indent=1)
print(out)
