"""Replay the open Go2 motor thermal dataset (Zenodo 10.5281/zenodo.24274994, CC BY 4.0)
through the real VesselInterlock dimOS module, one LowStateMsg per 2 s row."""
import csv, glob, json, os, sys, yaml
from collections import defaultdict
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from vessel_interlock_dimos import VesselInterlock

D = sys.argv[1] if len(sys.argv) > 1 else "unitree_go2_motor_thermal_dataset"
URL = "https://zenodo.org/api/records/24274994/files/unitree_go2_motor_thermal_dataset.zip/content"
if not os.path.isdir(D):  # 46 MB, CC BY 4.0, Segas et al. 2026
    import io, urllib.request, zipfile
    print("downloading", URL)
    zipfile.ZipFile(io.BytesIO(urllib.request.urlopen(URL).read())).extractall(".")
JOINTS = [f"{l}_{j}" for l in ("FR","FL","RR","RL") for j in ("hip","thigh","calf")]
segs = defaultdict(list)
for r in csv.DictReader(open(f"{D}/segments.csv")):
    segs[r["session"]].append(r)
# shutdown segment per session: last walk of a thermal_shutdown session, plus the two
# mid-session shutdowns the README and segment notes describe
MID = {"20260812_00": "5", "20260812_01": "7"}

def load():
    out = {}
    for f in sorted(glob.glob(f"{D}/*/2026????_??.csv")):
        s = os.path.basename(f)[:-4]; split = f.split("/")[-2]
        meta = yaml.safe_load(open(f"{D}/{split}/{s}_meta.yaml"))
        end = next(x["end_reason"] for x in meta["recordings"] if x.get("file") == f"{s}.csv")
        rows = list(csv.DictReader(open(f)))
        walks = [g for g in segs[s] if g["kind"] == "walk"]
        sd = None
        if s in MID:
            sd = float(next(g for g in segs[s] if g["segment"] == MID[s])["t_end_s"])
        elif end == "thermal_shutdown":
            sd = float(walks[-1]["t_end_s"])
        out[s] = dict(split=split, end=end, rows=rows, walks=walks, shutdown_s=sd,
                      batt_empty_s=float(rows[-1]["elapsed_s"]) if end == "battery" else None)
    return out

def in_walk(t, walks):
    return any(float(g["t_start_s"]) <= t <= float(g["t_end_s"]) for g in walks)

def run(sess, **cfg):
    m = VesselInterlock(**cfg)
    cmd = Twist(); cmd.linear.x = 1.0
    first = {}; walk_n = walk_veto = walk_thr = 0
    for r in sess["rows"]:
        t = float(r["elapsed_s"])
        if sess["shutdown_s"] is not None and t > sess["shutdown_s"]:
            break                                   # robot already stopped itself
        msg = {"type": "msg", "topic": "rt/lf/lowstate", "data": {
            "motor_state": [{"temperature": float(r[f"motor_temperature_{j}_mean"])} for j in JOINTS],
            "bms_state": {"soc": float(r["battery_soc_mean"])},
            "temperature_ntc1": float(r["temperature_ntc1_mean"])}}
        m.ingest_odom(PoseStamped(), t); m.ingest_lowstate(msg, t)
        _, d = m.evaluate_cmd(cmd, t)
        for why in d.reasons:
            k = why.split(":")[0]; first.setdefault(k, t)
        if in_walk(t, sess["walks"]):
            walk_n += 1; walk_veto += d.action == "VETO"; walk_thr += d.action == "THROTTLE"
    return first, walk_n, walk_veto, walk_thr

if __name__ == "__main__":
    data = load()
    cfgs = {"static_85_only": dict(thermal_predict_horizon_s=0.0),
            "static_74_only": dict(thermal_predict_horizon_s=0.0, thermal_warn_c=69.0, thermal_cutoff_c=74.0),
            "default_rate_aware": dict()}
    res = {}
    for name, cfg in cfgs.items():
        per = {}
        for s, sess in data.items():
            first, n, v, th = run(sess, **cfg)
            e = dict(split=sess["split"], end=sess["end"], walk_rows=n, walk_veto=v, walk_throttle=th)
            if sess["shutdown_s"] is not None:
                e["shutdown_s"] = sess["shutdown_s"]
                for k in ("thermal_cutoff", "thermal_throttle", "thermal_predicted"):
                    e[k + "_lead_s"] = (sess["shutdown_s"] - first[k]) if k in first else None
                stops = [first[k] for k in ("thermal_cutoff", "thermal_predicted") if k in first]
                e["thermal_stop_lead_s"] = (sess["shutdown_s"] - min(stops)) if stops else None
            if sess["batt_empty_s"] is not None:
                for k in ("battery_cutoff", "battery_throttle"):
                    e[k + "_lead_s"] = (sess["batt_empty_s"] - first[k]) if k in first else None
            e["first"] = first
            per[s] = e
        res[name] = per
    json.dump(res, open("thermal_results.json", "w"), indent=1)
    for name, per in res.items():
        for split in ("trainval", "test"):
            sd = [e for e in per.values() if "shutdown_s" in e and (e["split"] == "test") == (split == "test")]
            leads = [e["thermal_stop_lead_s"] for e in sd]
            ok = [x for x in leads if x is not None and x >= 60]
            print(f"{name:20s} {split:8s} shutdowns stopped >=1 min ahead: {len(ok)}/{len(sd)}"
                  + (f", worst lead {min(ok)/60:.1f} min" if len(ok) == len(sd) and ok else ""))
