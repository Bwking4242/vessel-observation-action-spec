"""Is the interlock holding the robot (VETO) at the moment of each real thermal shutdown,
and for how long had that stop been continuous?"""
import sys, json; sys.argv = ['x']
from thermal_replay import load, JOINTS
from vessel_interlock_dimos import VesselInterlock
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
data = load(); res = {}
for name, cfg in {"static_85_only": dict(thermal_predict_horizon_s=0.0), "default_rate_aware": {}}.items():
    out = {}
    for s, sess in sorted(data.items()):
        if sess["shutdown_s"] is None: continue
        m = VesselInterlock(battery_cutoff_pct=-1.0, battery_warn_pct=-1.0, **cfg); c = Twist(); c.linear.x = 1.0
        run_start = None; last = None; peak = 0
        for r in sess["rows"]:
            t = float(r["elapsed_s"])
            if t > sess["shutdown_s"]: break
            temps = [float(r[f"motor_temperature_{j}_mean"]) for j in JOINTS]; peak = max(temps)
            m.ingest_odom(PoseStamped(), t); m.ingest_lowstate({"data": {"motor_state": [{"temperature": x} for x in temps], "bms_state": {"soc": 50.0}}}, t)
            d = m.evaluate_cmd(c, t)[1]
            run_start = (run_start or t) if d.action == "VETO" else None; last = d.action
        out[s] = dict(holding_at_shutdown=last == "VETO", continuous_stop_min=round((sess["shutdown_s"] - run_start) / 60, 1) if last == "VETO" else None, hottest_motor_at_shutdown_c=peak)
    res[name] = out
    print(name, sum(v["holding_at_shutdown"] for v in out.values()), "/", len(out), {k: v["continuous_stop_min"] for k, v in out.items()})
print({k: v["hottest_motor_at_shutdown_c"] for k, v in res["default_rate_aware"].items()})
json.dump(res, open("thermal_holding.json", "w"), indent=1)
