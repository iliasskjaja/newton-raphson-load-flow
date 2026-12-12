"""Short-circuit reference values from pandapower (IEC 60909) for the TP2 case (docs/cases/tp2_sc.json).

The two machines are entered as generators with X''d and a subtransient resistance, the transformers as YNyn with
vk0 = vk, the line with its zero-sequence reactance. pandapower applies the IEC 60909 correction factors K_G and K_T,
which is what the studio does too, so the three-phase and two-phase currents agree to about 0.1 %.

The single-phase case is not taken from pandapower: pandapower has no zero-sequence model for a generator or a motor,
so its ground-fault current is not comparable. The studio computes it from the machine X0 and the neutral reactance
given in the exercise.
"""
import json
import warnings

import pandapower as pp
import pandapower.shortcircuit as sc

warnings.filterwarnings("ignore")

case = json.load(open("docs/cases/tp2_sc.json"))
net = pp.create_empty_network(sn_mva=case["base_mva"], f_hz=50)
idx = {}
for b in case["buses"]:
    idx[b["id"]] = pp.create_bus(net, vn_kv=b["kv"], name=b["name"])

for g in case["gens"]:
    zb = net.bus.at[idx[g["bus"]], "vn_kv"] ** 2 / case["base_mva"]
    x = g["xdpp"] * case["base_mva"] / g["mva"]
    pp.create_gen(net, idx[g["bus"]], p_mw=0, vm_pu=1.0, sn_mva=g["mva"], vn_kv=net.bus.at[idx[g["bus"]], "vn_kv"],
                  xdss_pu=g["xdpp"], rdss_ohm=(g["rx"] * x * zb) / (1 + g["rx"] ** 2) ** 0.5, cos_phi=g.get("cosphi", 0.9))

for br in case["branches"]:
    a, b = idx[br["from"]], idx[br["to"]]
    kv_a, kv_b = net.bus.at[a, "vn_kv"], net.bus.at[b, "vn_kv"]
    if br.get("kind") == "trafo":
        pp.create_transformer_from_parameters(
            net, a, b, sn_mva=br["mva"], vn_hv_kv=kv_a, vn_lv_kv=kv_b, vk_percent=100 * br["x"], vkr_percent=0,
            pfe_kw=0, i0_percent=0, vector_group=br.get("group", "YNyn"), vk0_percent=100 * br.get("x0", br["x"]),
            vkr0_percent=0, mag0_percent=100, mag0_rx=0, si0_hv_partial=0.9)
    else:
        pp.create_line_from_parameters(net, a, b, length_km=1, r_ohm_per_km=br["r"] * kv_a ** 2 / case["base_mva"],
                                       x_ohm_per_km=br["x"] * kv_a ** 2 / case["base_mva"], c_nf_per_km=0, max_i_ka=10)
        net.line.loc[net.line.index[-1], ["r0_ohm_per_km", "x0_ohm_per_km", "c0_nf_per_km"]] = [
            br.get("r0", 0) * kv_a ** 2 / case["base_mva"], br.get("x0", 3 * br["x"]) * kv_a ** 2 / case["base_mva"], 0]

out = {}
for f in ["3ph", "2ph"]:
    sc.calc_sc(net, fault=f, case="max", ip=False, ith=False)
    out[f] = [round(v, 4) for v in net.res_bus_sc["ikss_ka"].tolist()]
sc.calc_sc(net, fault="3ph", case="max", ip=True, ith=False)
out["ip3"] = [round(v, 4) for v in net.res_bus_sc["ip_ka"].tolist()]
json.dump(out, open("tests/sc_tp2_reference.json", "w"), indent=1)
print(out)
