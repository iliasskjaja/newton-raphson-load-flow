"""Network description and admittance matrix assembly."""
from __future__ import annotations

import enum
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np


class BusType(enum.Enum):
    SWING = "swing"  # voltage magnitude and angle fixed
    PV = "pv"        # active power and voltage magnitude fixed
    PQ = "pq"        # active and reactive power fixed


@dataclass
class Bus:
    name: str
    kind: BusType
    vm: float = 1.0          # voltage magnitude set point or initial guess [pu]
    va_deg: float = 0.0      # voltage angle set point or initial guess [deg]
    p_gen_mw: float = 0.0
    p_load_mw: float = 0.0
    q_load_mvar: float = 0.0
    q_gen_mvar: float = 0.0  # fixed reactive generation (PQ buses only)
    q_min_mvar: Optional[float] = None  # reactive limits of a PV generator
    q_max_mvar: Optional[float] = None
    gs_mw: float = 0.0       # shunt conductance, MW consumed at 1.0 pu voltage
    bs_mvar: float = 0.0     # shunt susceptance, Mvar injected at 1.0 pu voltage (capacitor > 0)
    gen_in_service: bool = True
    id: Optional[int] = None  # external bus number (cases imported from MATPOWER / JSON)
    x: Optional[float] = None  # diagram position, used by the web editor
    y: Optional[float] = None


@dataclass
class Line:
    from_bus: int
    to_bus: int
    r_ohm: float
    x_ohm: float
    b_siemens: float = 0.0   # total line charging susceptance
    tap: float = 1.0         # off-nominal tap ratio on the from side (transformer)
    shift_deg: float = 0.0   # phase shift [deg]
    in_service: bool = True
    rate_mva: float = 0.0    # thermal rating, 0 = not specified


@dataclass
class Network:
    """A balanced three-phase network given in physical units.

    ``base_kv`` is the line-to-line base voltage and ``base_mva`` the three-phase
    base power. Impedances are converted to per unit with Z_base = kV^2 / MVA.
    """

    base_kv: float
    base_mva: float
    buses: List[Bus] = field(default_factory=list)
    lines: List[Line] = field(default_factory=list)
    name: str = ""
    vmin: float = 0.95   # voltage limits used by the N-1 check [pu]
    vmax: float = 1.05

    @property
    def z_base(self) -> float:
        return self.base_kv ** 2 / self.base_mva

    def add_bus(self, bus: Bus) -> int:
        self.buses.append(bus)
        return len(self.buses) - 1

    def add_line(self, line: Line) -> None:
        self.lines.append(line)

    def branch_admittances(self, ln: "Line"):
        """(Yff, Yft, Ytf, Ytt) of one branch in per unit, MATPOWER pi-model with tap and shift."""
        zb = self.z_base
        i, j = ln.from_bus, ln.to_bus
        z = complex(ln.r_ohm, ln.x_ohm) / zb
        if z == 0:
            raise ValueError("zero impedance line between buses %d and %d" % (i, j))
        ys = 1.0 / z
        bc = ln.b_siemens * zb
        tap = (ln.tap if ln.tap else 1.0) * np.exp(1j * np.deg2rad(ln.shift_deg))
        ytt = ys + 1j * bc / 2.0
        yff = ytt / (tap * np.conj(tap))
        yft = -ys / np.conj(tap)
        ytf = -ys / tap
        return yff, yft, ytf, ytt

    def ybus(self, variant: str = "full") -> np.ndarray:
        """Bus admittance matrix in per unit (pi-model lines, taps, shunts).

        ``variant="xb"`` gives the matrix used for the B' matrix of the fast decoupled method
        (resistance, charging, taps and shunts neglected).
        """
        n = len(self.buses)
        y = np.zeros((n, n), dtype=complex)
        for ln in self.lines:
            if not ln.in_service:
                continue
            i, j = ln.from_bus, ln.to_bus
            if variant == "xb":
                ys = 1.0 / complex(0.0, ln.x_ohm / self.z_base)
                yff = ytt = ys
                yft = ytf = -ys
            else:
                yff, yft, ytf, ytt = self.branch_admittances(ln)
            y[i, i] += yff
            y[j, j] += ytt
            y[i, j] += yft
            y[j, i] += ytf
        if variant != "xb":
            for i, b in enumerate(self.buses):
                y[i, i] += complex(b.gs_mw, b.bs_mvar) / self.base_mva
        return y

    def branch_flows(self, v: np.ndarray):
        """Complex power entering each branch at both ends [MVA]. Out-of-service branches give 0."""
        sf = np.zeros(len(self.lines), dtype=complex)
        st = np.zeros(len(self.lines), dtype=complex)
        for k, ln in enumerate(self.lines):
            if not ln.in_service:
                continue
            yff, yft, ytf, ytt = self.branch_admittances(ln)
            i, j = ln.from_bus, ln.to_bus
            sf[k] = v[i] * np.conj(yff * v[i] + yft * v[j]) * self.base_mva
            st[k] = v[j] * np.conj(ytf * v[i] + ytt * v[j]) * self.base_mva
        return sf, st

    def p_spec_pu(self) -> np.ndarray:
        return np.array([((b.p_gen_mw if b.gen_in_service else 0.0) - b.p_load_mw) / self.base_mva for b in self.buses])

    def q_spec_pu(self) -> np.ndarray:
        return np.array([((b.q_gen_mvar if b.gen_in_service else 0.0) - b.q_load_mvar) / self.base_mva for b in self.buses])

    def validate(self) -> None:
        swings = [i for i, b in enumerate(self.buses) if b.kind is BusType.SWING]
        if len(swings) != 1:
            raise ValueError("exactly one swing bus is required, found %d" % len(swings))
        n = len(self.buses)
        for ln in self.lines:
            if not (0 <= ln.from_bus < n and 0 <= ln.to_bus < n):
                raise ValueError("line references a bus that does not exist")
            if ln.from_bus == ln.to_bus:
                raise ValueError("line connects a bus to itself")
        if n > 1 and len(self.islands()) > 1:
            raise ValueError("the network is split into %d islands" % len(self.islands()))

    def islands(self):
        """Connected groups of buses (list of sorted index lists) using in-service branches."""
        n = len(self.buses)
        adj = {i: set() for i in range(n)}
        for ln in self.lines:
            if ln.in_service:
                adj[ln.from_bus].add(ln.to_bus)
                adj[ln.to_bus].add(ln.from_bus)
        seen, groups = set(), []
        for s0 in range(n):
            if s0 in seen:
                continue
            stack, comp = [s0], []
            seen.add(s0)
            while stack:
                u = stack.pop()
                comp.append(u)
                for w in adj[u]:
                    if w not in seen:
                        seen.add(w)
                        stack.append(w)
            groups.append(sorted(comp))
        return groups

    def copy(self) -> "Network":
        import copy as _copy
        return _copy.deepcopy(self)

    # ---- JSON case format (shared with the web tool) ----
    @classmethod
    def from_dict(cls, d: dict) -> "Network":
        unit = d.get("unit", "pu")
        base_kv = float(d.get("base_kv", 1.0))
        net = cls(base_kv=base_kv, base_mva=float(d.get("base_mva", 100.0)))
        zb = net.z_base
        index = {}
        gens = {}
        for g in d.get("gens", []):
            gens.setdefault(g["bus"], []).append(g)
        for k, bd in enumerate(d["buses"]):
            kind = BusType(bd.get("type", "pq"))
            b = Bus(name=str(bd.get("name", bd["id"])), kind=kind, vm=float(bd.get("vm", 1.0)), va_deg=float(bd.get("va", 0.0)),
                    p_load_mw=float(bd.get("pd", 0.0)), q_load_mvar=float(bd.get("qd", 0.0)),
                    gs_mw=float(bd.get("gs", 0.0)), bs_mvar=float(bd.get("bs", 0.0)), id=bd["id"], x=bd.get("x"), y=bd.get("y"))
            gl = gens.get(bd["id"], [])
            if gl:
                b.p_gen_mw = sum(g.get("pg", 0.0) for g in gl)
                b.gen_in_service = any(g.get("status", 1) for g in gl)
                if kind is BusType.PQ:
                    b.q_gen_mvar = sum(g.get("qg", 0.0) for g in gl)
                else:
                    b.vm = float(gl[0].get("vg", b.vm))
                    if all("qmax" in g for g in gl):
                        b.q_max_mvar = sum(g["qmax"] for g in gl)
                        b.q_min_mvar = sum(g["qmin"] for g in gl)
            elif kind is BusType.PV:
                b.gen_in_service = False
            index[bd["id"]] = net.add_bus(b)
        for br in d["branches"]:
            if unit == "ohm":
                r, x, bb = br["r"], br["x"], br.get("b", 0.0)
            else:
                r, x, bb = br["r"] * zb, br["x"] * zb, br.get("b", 0.0) / zb
            net.add_line(Line(index[br["from"]], index[br["to"]], r, x, bb, tap=br.get("tap", 1.0) or 1.0,
                              shift_deg=br.get("shift", 0.0), in_service=bool(br.get("status", 1)),
                              rate_mva=br.get("rate", 0.0)))
        net.name = d.get("name", "")
        net.vmin, net.vmax = float(d.get("vmin", 0.95)), float(d.get("vmax", 1.05))
        return net

    def to_dict(self, unit: str = "pu") -> dict:
        zb = self.z_base
        ids = [b.id if b.id is not None else i + 1 for i, b in enumerate(self.buses)]
        buses, gens = [], []
        for i, b in enumerate(self.buses):
            bd = {"id": ids[i], "type": b.kind.value, "pd": b.p_load_mw, "qd": b.q_load_mvar, "gs": b.gs_mw,
                  "bs": b.bs_mvar, "vm": b.vm, "va": b.va_deg, "name": b.name}
            if b.x is not None:
                bd["x"], bd["y"] = b.x, b.y
            buses.append(bd)
            if b.kind is not BusType.PQ or b.p_gen_mw or b.q_gen_mvar:
                g = {"bus": ids[i], "pg": b.p_gen_mw, "qg": b.q_gen_mvar, "vg": b.vm, "status": int(b.gen_in_service)}
                if b.q_max_mvar is not None:
                    g["qmax"], g["qmin"] = b.q_max_mvar, b.q_min_mvar
                gens.append(g)
        scale = (1 / zb, 1 / zb, zb) if unit == "pu" else (1, 1, 1)
        branches = [{"from": ids[l.from_bus], "to": ids[l.to_bus], "r": l.r_ohm * scale[0], "x": l.x_ohm * scale[1],
                     "b": l.b_siemens * scale[2], "tap": l.tap, "shift": l.shift_deg, "rate": l.rate_mva,
                     "status": int(l.in_service)} for l in self.lines]
        return {"name": self.name, "base_mva": self.base_mva, "base_kv": self.base_kv, "unit": unit,
                "vmin": self.vmin, "vmax": self.vmax, "buses": buses, "gens": gens, "branches": branches}
