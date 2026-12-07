"""Plain-text result table."""
from .network import Network
from .solver import LoadFlowResult


def format_report(net: Network, res: LoadFlowResult) -> str:
    rows = ["%-6s %8s %9s %10s %10s %10s %10s" % ("Bus", "V [pu]", "Angle [deg]", "Pgen [MW]", "Qgen [Mvar]", "Pload [MW]", "Qload [Mvar]")]
    for i, b in enumerate(net.buses):
        rows.append("%-6s %8.4f %9.3f %10.2f %10.2f %10.2f %10.2f" % (
            b.name, res.vm[i], res.va_deg[i], res.p_gen_mw[i], res.q_gen_mvar[i], b.p_load_mw, b.q_load_mvar))
    rows.append("")
    for k, ln in enumerate(net.lines):
        rows.append("Line %s-%s loss: %.3f MW" % (net.buses[ln.from_bus].name, net.buses[ln.to_bus].name, res.line_loss_mw[k]))
    rows.append("Total loss: %.3f MW   (%d iterations)" % (res.total_loss_mw, res.iterations))
    return "\n".join(rows)
