"""Thermal and battery gate tests for VesselInterlock with dimOS-shaped LowStateMsg dicts."""
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from vessel_interlock_dimos import VesselInterlock, _extract_lowstate_telemetry

def low(temp, soc, n=12):
    return {"type": "msg", "topic": "rt/lf/lowstate", "data": {
        "motor_state": [{"temperature": temp}] * n + [{"temperature": 0}] * 8,
        "bms_state": {"soc": soc}, "temperature_ntc1": 95}}

def step(m, t, temp, soc):
    m.ingest_odom(PoseStamped(), t); m.ingest_lowstate(low(temp, soc), t)
    c = Twist(); c.linear.x = 1.0
    return m.evaluate_cmd(c, t)[1]

def test_reads_dimos_dict():
    assert _extract_lowstate_telemetry(low(50, 55)) == (50.0, 55.0)   # was (None, None)

def test_mainboard_sensor_not_a_motor():
    assert _extract_lowstate_telemetry(low(40, 90))[0] == 40.0        # ntc1=95 ignored

def test_static_cutoff():
    assert step(VesselInterlock(), 0.0, 85, 90).action == "VETO"

def test_steady_warm_motor_allowed():
    m = VesselInterlock(); d = None
    for i in range(200): d = step(m, 2.0 * i, 70, 90)
    assert d.action == "ALLOW"

def test_fast_heating_vetoed_before_85():
    m = VesselInterlock(); d = None
    for i in range(60): d = step(m, 2.0 * i, 70 + i * 0.05, 90)        # 1.5 C/min, ends ~73 C
    assert d.action == "VETO" and any(r.startswith("thermal_predicted") for r in d.reasons)

def test_prediction_can_be_disabled():
    m = VesselInterlock(thermal_predict_horizon_s=0.0); d = None
    for i in range(60): d = step(m, 2.0 * i, 70 + i * 0.05, 90)
    assert d.action == "ALLOW"

def test_battery_cutoff_and_warn():
    assert step(VesselInterlock(), 0.0, 40, 15).action == "VETO"
    assert step(VesselInterlock(), 0.0, 40, 20).action == "THROTTLE"

if __name__ == "__main__":
    fs = [v for k, v in dict(globals()).items() if k.startswith("test_")]
    for f in fs: f()
    print(f"All {len(fs)} low-state gate tests passed.")
