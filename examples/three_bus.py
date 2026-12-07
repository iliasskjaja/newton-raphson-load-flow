from newton_loadflow import solve
from newton_loadflow.cases import three_bus_20kv
from newton_loadflow.report import format_report

net = three_bus_20kv()
res = solve(net)
print(format_report(net, res))
print("mismatch per iteration:", ["%.2e" % m for m in res.mismatch_history])
