"""Share of walking time each thermal rule vetoes (battery gate off), split by sessions
with and without a real thermal shutdown. Writes thermal_walk_cost.json."""
import sys, json; sys.argv = ['x']
from thermal_replay import load, run
data = load(); out = {}
nob = dict(battery_cutoff_pct=-1.0, battery_warn_pct=-1.0)
rules = {"static_85_only": dict(thermal_predict_horizon_s=0.0),
         "static_74_only": dict(thermal_predict_horizon_s=0.0, thermal_warn_c=69.0, thermal_cutoff_c=74.0),
         "default_rate_aware": {}}
for name, cfg in rules.items():
    agg = {}
    for grp in ("shutdown", "completed"):
        n = v = 0
        for s, sess in data.items():
            if (sess["shutdown_s"] is not None) != (grp == "shutdown"): continue
            _, wn, wv, _ = run(sess, **cfg, **nob); n += wn; v += wv
        agg[grp] = dict(walk_rows=n, vetoed=v, pct=round(100 * v / n, 1))
    out[name] = agg; print(name, agg)
json.dump(out, open("thermal_walk_cost.json", "w"), indent=1)
