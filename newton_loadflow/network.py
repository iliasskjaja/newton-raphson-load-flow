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


@dataclass
class Line:
    from_bus: int
    to_bus: int
    r_ohm: float
    x_ohm: float
    b_siemens: float = 0.0   # total line charging susceptance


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

    @property
    def z_base(self) -> float:
        return self.base_kv ** 2 / self.base_mva

    def add_bus(self, bus: Bus) -> int:
        self.buses.append(bus)
        return len(self.buses) - 1

    def add_line(self, line: Line) -> None:
        self.lines.append(line)

    def ybus(self) -> np.ndarray:
        """Bus admittance matrix in per unit (pi-model lines)."""
        n = len(self.buses)
        y = np.zeros((n, n), dtype=complex)
        zb = self.z_base
        for ln in self.lines:
            i, j = ln.from_bus, ln.to_bus
            z = complex(ln.r_ohm, ln.x_ohm) / zb
            if z == 0:
                raise ValueError("zero impedance line between buses %d and %d" % (i, j))
            ys = 1.0 / z
            ysh = 1j * ln.b_siemens * zb / 2.0
            y[i, i] += ys + ysh
            y[j, j] += ys + ysh
            y[i, j] -= ys
            y[j, i] -= ys
        return y

    def p_spec_pu(self) -> np.ndarray:
        return np.array([(b.p_gen_mw - b.p_load_mw) / self.base_mva for b in self.buses])

    def q_spec_pu(self) -> np.ndarray:
        return np.array([(b.q_gen_mvar - b.q_load_mvar) / self.base_mva for b in self.buses])

    def validate(self) -> None:
        swings = [i for i, b in enumerate(self.buses) if b.kind is BusType.SWING]
        if len(swings) != 1:
            raise ValueError("exactly one swing bus is required, found %d" % len(swings))
        n = len(self.buses)
        for ln in self.lines:
            if not (0 <= ln.from_bus < n and 0 <= ln.to_bus < n):
                raise ValueError("line references a bus that does not exist")
