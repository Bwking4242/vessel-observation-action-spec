#!/usr/bin/env python3
"""Run VesselInterlock against dimOS's public Go2 recording (go2_short).

Downloads the recording (84 MB) from the dimOS data bucket, checks its SHA-256,
replays the real odom timestamps and poses into the interlock, and sends a
simulated planner cmd_vel at 20 Hz. Prints and saves the metrics.

If dimOS is not installed, minimal stand-ins are written to a temp dir for
Module/In/Out/rpc/Twist/PoseStamped. Only the interlock's own logic is tested.
"""
import hashlib, json, os, sqlite3, sys, tarfile, types, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
REF = "8a19846a0adf5755815fd039492c0255"
URL = f"https://dimos-data.s3.us-east-2.amazonaws.com/{REF}.tar.gz"
DB = os.path.join(HERE, "go2_short.db")

STUBS = {
    "dimos/__init__.py": "", "dimos/core/__init__.py": "", "dimos/msgs/__init__.py": "",
    "dimos/msgs/geometry_msgs/__init__.py": "",
    "dimos/core/core.py": "def rpc(f):\n    return f\n",
    "dimos/core/module.py": "import typing\nclass ModuleConfig:\n    def __init__(self, **k):\n        for n, v in k.items(): setattr(self, n, v)\nclass Module:\n    def __init__(self, **k):\n        self.config = typing.get_type_hints(type(self))[\"config\"](**k)\n    def start(self): pass\n",
    "dimos/core/stream.py": "class _P:\n    def __class_getitem__(cls, k): return cls\nIn = _P\nOut = _P\n",
    "dimos/msgs/geometry_msgs/Twist.py": "class V:\n    def __init__(s, x=0.0, y=0.0, z=0.0): s.x, s.y, s.z = x, y, z\nclass Twist:\n    def __init__(s): s.linear = V(); s.angular = V()\n",
    "dimos/msgs/geometry_msgs/PoseStamped.py": "class PoseStamped: pass\n",
}
try:
    import dimos.core.module  # noqa: F401
    USING = "dimOS"
except ImportError:
    import tempfile
    stub = tempfile.mkdtemp()
    for rel, src in STUBS.items():
        os.makedirs(os.path.join(stub, os.path.dirname(rel)), exist_ok=True)
        open(os.path.join(stub, rel), "w").write(src)
    sys.path.insert(0, stub)
    USING = "stand-ins"
sys.path.insert(0, HERE)
from vessel_interlock_dimos import VesselInterlock  # noqa: E402
from dimos.msgs.geometry_msgs.Twist import Twist  # noqa: E402

def fetch():
    if os.path.exists(DB):
        return
    tgz = DB + ".tar.gz"
    urllib.request.urlretrieve(URL, tgz)
    h = hashlib.sha256(open(tgz, "rb").read()).hexdigest()
    assert h.startswith(REF), f"bad sha256 {h}"
    with tarfile.open(tgz) as t:
        t.extract("go2_short.db", HERE)
    os.remove(tgz)

def twist(lx=0.0, az=0.0):
    t = Twist()
    t.linear.x, t.angular.z = lx, az
    return t

def pose(x, y):
    return types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y))

def run(odom, watchdog_ms, hz=20.0, drop=()):
    m = VesselInterlock(odom_watchdog_ms=watchdog_ms)
    keep = [o for o in odom if not any(a <= o[0] < b for a, b in drop)]
    ev = [(t, "o", (x, y)) for t, x, y in keep]
    t = odom[0][0] + 0.001
    while t < odom[-1][0]:
        ev.append((t, "c", None)); t += 1.0 / hz
    ev.sort(key=lambda e: e[0])
    caught, false_veto = set(), 0
    for ts, kind, p in ev:
        if kind == "o":
            m.ingest_odom(pose(*p), ts); continue
        _, d = m.evaluate_cmd(twist(0.5, 0.3), ts)
        if d.action == "VETO":
            hit = [i for i, (a, b) in enumerate(drop) if a + watchdog_ms / 1000 < ts < b + 0.1]
            if hit: caught.update(hit)
            elif not any(a <= ts < b + 0.1 for a, b in drop): false_veto += 1
    r = m.get_metrics()
    r["false_vetoes"] = false_veto
    if drop: r["dropouts_caught"] = f"{len(caught)}/{len(drop)}"
    return r

def main():
    fetch()
    print("dimOS base classes:", USING)
    odom = list(sqlite3.connect(DB).execute("select ts,pose_x,pose_y from odom order by ts"))
    out = {}
    for wd in (50, 100, 150, 200):
        out[f"watchdog_{wd}ms"] = run(odom, wd)
    t0 = odom[0][0]
    out["dropout_injection_150ms"] = run(odom, 150, drop=[(t0 + s, t0 + s + 0.4) for s in (10, 20, 30, 40, 50)])
    for k, r in out.items():
        print(k, r["cmd_total"], "cmds", r["actions"], "false vetoes", r["false_vetoes"],
              r.get("dropouts_caught", ""), "latency_us", r["latency_us"])
    json.dump(out, open(os.path.join(HERE, "go2_short_results.json"), "w"), indent=1)

if __name__ == "__main__":
    main()
