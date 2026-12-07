"""Generate the figures used in the README.

Run from the repository root:  python scripts/make_figures.py
Needs matplotlib; the pandapower comparison is drawn when pandapower is installed.
"""
import copy
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from newton_loadflow import solve  # noqa: E402
from newton_loadflow.cases import three_bus_20kv  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "figures")
os.makedirs(OUT, exist_ok=True)
BLUE, RED, GREEN, GREY = "#1f5fa8", "#c0392b", "#2e8b57", "#555555"


def line_flows(net, res):
    """Complex power leaving each end of every line, in MW / Mvar."""
    v = res.vm * np.exp(1j * np.deg2rad(res.va_deg))
    zb, base = net.z_base, net.base_mva
    out = []
    for ln in net.lines:
        i, j = ln.from_bus, ln.to_bus
        z = complex(ln.r_ohm, ln.x_ohm) / zb
        ysh = 1j * ln.b_siemens * zb / 2.0
        i_s = (v[i] - v[j]) / z
        s_i = v[i] * np.conj(i_s + ysh * v[i]) * base
        s_j = v[j] * np.conj(-i_s + ysh * v[j]) * base
        out.append((s_i, s_j))
    return out


def scaled(factor):
    net = three_bus_20kv()
    for b in net.buses:
        b.p_load_mw *= factor
        b.q_load_mvar *= factor
    return net


def fig_oneline():
    net = three_bus_20kv()
    res = solve(net)
    fl = line_flows(net, res)
    fig, ax = plt.subplots(figsize=(10, 7))
    ax.set_xlim(0, 10); ax.set_ylim(-0.8, 6.9); ax.axis("off")
    pos = {0: (1.8, 4.4), 1: (8.2, 4.4), 2: (5.0, 1.2)}
    for k, (x, y) in pos.items():
        ax.add_patch(Rectangle((x - 0.9, y - 0.06), 1.8, 0.12, color="black"))
        b = net.buses[k]
        if k == 2:
            ax.text(x - 1.1, y + 0.1, b.name, ha="right", va="center", fontsize=13, fontweight="bold")
            ax.text(x - 1.1, y - 0.25, "V = %.4f pu (%.2f kV)\n\u03b8 = %.3f\u00b0" % (res.vm[k], res.vm[k] * net.base_kv, res.va_deg[k]),
                    ha="right", va="top", fontsize=10, color=BLUE)
            continue
        ax.text(x, y - 0.3, b.name, ha="center", va="top", fontsize=13, fontweight="bold")
        ax.text(x, y - 0.65, "V = %.4f pu (%.2f kV)\n\u03b8 = %.3f\u00b0" % (res.vm[k], res.vm[k] * net.base_kv, res.va_deg[k]),
                ha="center", va="top", fontsize=10, color=BLUE)
    ends = {0: ((pos[0][0] + 0.9, 4.4), (pos[1][0] - 0.9, 4.4)),
            1: ((pos[1][0] - 0.3, 4.34), (pos[2][0] + 0.3, 1.26)),
            2: ((pos[0][0] + 0.3, 4.34), (pos[2][0] - 0.3, 1.26))}
    names = ["L12", "L23", "L13"]
    for k, ln in enumerate(net.lines):
        a_, b_ = ends[k]
        ax.plot([a_[0], b_[0]], [a_[1], b_[1]], color="black", lw=2)
        s_i = fl[k][0]
        mx, my = (a_[0] + b_[0]) / 2, (a_[1] + b_[1]) / 2
        txt = "%s\nP = %.1f MW, Q = %.1f Mvar\n(sent from %s)\nloss %.3f MW" % (
            names[k], s_i.real, s_i.imag, net.buses[ln.from_bus].name, res.line_loss_mw[k])
        off = {0: (0, 0.5), 1: (1.7, 0.0), 2: (-1.7, 0.0)}[k]
        ax.text(mx + off[0], my + off[1], txt, ha="center", va="center", fontsize=9.5,
                bbox=dict(boxstyle="round", fc="#f4f4f4", ec=GREY))
    for k in (0, 1):
        x, y = pos[k]
        ax.plot([x, x], [y + 0.06, y + 0.75], color="black", lw=2)
        ax.add_patch(Circle((x, y + 1.05), 0.3, fill=False, lw=2))
        ax.text(x, y + 1.05, "G", ha="center", va="center", fontsize=13, fontweight="bold")
        ax.text(x + (-0.5 if k == 0 else 0.5), y + 1.05, "Pg = %.2f MW\nQg = %.2f Mvar" % (res.p_gen_mw[k], res.q_gen_mvar[k]),
                ha="right" if k == 0 else "left", va="center", fontsize=10, color=GREEN)
    x, y = pos[2]
    ax.plot([x, x], [y - 0.06, y - 0.45], color="black", lw=2)
    ax.add_patch(FancyArrowPatch((x, y - 0.45), (x, y - 0.95), arrowstyle="-|>", mutation_scale=20, color=RED, lw=2))
    ax.text(x + 0.3, y - 0.7, "Load %.0f MW + j%.0f Mvar" % (net.buses[2].p_load_mw, net.buses[2].q_load_mvar),
            fontsize=10, color=RED, va="center")
    ax.text(5, 6.6, "3-bus 20 kV network, Newton-Raphson solution (base 100 MVA)", ha="center", fontsize=13, fontweight="bold")
    ax.text(5, -0.6, "Total active loss %.3f MW  |  %d iterations" % (res.total_loss_mw, res.iterations),
            ha="center", fontsize=11)
    fig.savefig(os.path.join(OUT, "one_line_diagram.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


def fig_voltage():
    cases = [("Nominal load", 1.0, BLUE), ("Load +30 %", 1.3, RED)]
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    names = [b.name for b in three_bus_20kv().buses]
    x = np.arange(3); w = 0.36
    for n, (label, f, c) in enumerate(cases):
        net = scaled(f)
        res = solve(net)
        bars = ax.bar(x + (n - 0.5) * w, res.vm, w, label="%s (loss %.2f MW)" % (label, res.total_loss_mw), color=c)
        for r, v in zip(bars, res.vm):
            ax.text(r.get_x() + r.get_width() / 2, v + 0.002, "%.3f" % v, ha="center", fontsize=9)
    ax.axhline(1.05, color=GREY, ls="--", lw=1.2, label="Limits 0.95 / 1.05 pu"); ax.axhline(0.95, color=GREY, ls="--", lw=1.2)
    ax.axhspan(0.95, 1.05, color="#e8f3e8", alpha=0.5, zorder=0)
    ax.set_ylim(0.93, 1.09); ax.set_xticks(x); ax.set_xticklabels(names)
    ax.set_ylabel("Voltage magnitude [pu]"); ax.set_title("Voltage profile: nominal load vs +30 % load")
    ax.legend(loc="upper right", fontsize=9, framealpha=0.95); ax.grid(axis="y", alpha=0.3)
    fig.savefig(os.path.join(OUT, "voltage_profile.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


def fig_convergence():
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    runs = [("Nominal load, flat start", scaled(1.0), BLUE, "o"), ("Load +30 %, flat start", scaled(1.3), RED, "s")]
    for label, net, c, m in runs:
        res = solve(net, flat_start=True)
        h = res.mismatch_history
        ax.semilogy(range(len(h)), h, marker=m, color=c, label="%s (%d iterations)" % (label, res.iterations))
        dy = 6 if c == RED else -13
        for i, e in enumerate(h):
            if i == 0:
                continue
            ax.annotate("%.0e" % e, (i, e), textcoords="offset points", xytext=(6, dy), fontsize=8, color=c)
    ax.axhline(1e-8, color=GREY, ls="--", lw=1); ax.text(0.05, 1.5e-8, "tolerance 1e-8 pu", fontsize=9, color=GREY)
    ax.set_xlabel("Iteration"); ax.set_ylabel("Max power mismatch [pu]")
    ax.set_title("Newton-Raphson convergence (3-bus case)"); ax.grid(alpha=0.3, which="both"); ax.legend()
    ax.xaxis.get_major_locator().set_params(integer=True)
    fig.savefig(os.path.join(OUT, "convergence.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


def pandapower_vm(net):
    import pandapower as pp
    pn = pp.create_empty_network(sn_mva=net.base_mva)
    idx = [pp.create_bus(pn, vn_kv=net.base_kv, name=b.name) for b in net.buses]
    for i, b in enumerate(net.buses):
        if b.kind.value == "swing":
            pp.create_ext_grid(pn, idx[i], vm_pu=b.vm, va_degree=b.va_deg)
        elif b.kind.value == "pv":
            pp.create_gen(pn, idx[i], p_mw=b.p_gen_mw, vm_pu=b.vm)
        if b.p_load_mw or b.q_load_mvar:
            pp.create_load(pn, idx[i], p_mw=b.p_load_mw, q_mvar=b.q_load_mvar)
    for ln in net.lines:
        z = net.z_base
        pp.create_line_from_parameters(pn, idx[ln.from_bus], idx[ln.to_bus], length_km=1.0, r_ohm_per_km=ln.r_ohm,
                                       x_ohm_per_km=ln.x_ohm, c_nf_per_km=0.0, max_i_ka=10.0)
    pp.runpp(pn, tolerance_mva=1e-10)
    return pn.res_bus.vm_pu.values, pn.res_bus.va_degree.values


def fig_pandapower():
    try:
        vm_pp, va_pp = pandapower_vm(three_bus_20kv())
    except ImportError:
        print("pandapower not installed, skipping comparison figure")
        return
    res = solve(three_bus_20kv())
    names = [b.name for b in three_bus_20kv().buses]
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.6))
    x = np.arange(3); w = 0.36
    axs[0].bar(x - w / 2, res.vm, w, color=BLUE, label="This solver")
    axs[0].bar(x + w / 2, vm_pp, w, color=GREEN, label="pandapower")
    axs[0].set_ylim(0.94, 1.04); axs[0].set_xticks(x); axs[0].set_xticklabels(names)
    axs[0].set_ylabel("Voltage magnitude [pu]"); axs[0].set_title("Voltages"); axs[0].legend(loc="upper right"); axs[0].grid(axis="y", alpha=0.3)
    dv = np.abs(res.vm - vm_pp); da = np.abs(res.va_deg - va_pp)
    axs[1].bar(x - w / 2, dv, w, color=BLUE, label="|\u0394V| [pu]")
    axs[1].bar(x + w / 2, da, w, color=RED, label="|\u0394\u03b8| [deg]")
    axs[1].set_yscale("log"); axs[1].set_ylim(1e-12, 1e-3)
    axs[1].set_xticks(x); axs[1].set_xticklabels(names); axs[1].set_title("Absolute difference"); axs[1].legend(); axs[1].grid(axis="y", alpha=0.3)
    for i in range(3):
        axs[1].text(i - w / 2, max(dv[i], 1e-12) * 1.5, "%.0e" % dv[i], ha="center", fontsize=8)
        axs[1].text(i + w / 2, max(da[i], 1e-12) * 1.5, "%.0e" % da[i], ha="center", fontsize=8)
    fig.suptitle("Comparison with pandapower (3-bus case)")
    fig.savefig(os.path.join(OUT, "pandapower_comparison.png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    fig_oneline(); fig_voltage(); fig_convergence(); fig_pandapower()
    print("figures written to", os.path.normpath(OUT))
