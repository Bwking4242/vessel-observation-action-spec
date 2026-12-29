"""Software tests for the Python bridge's safety paths. Run: python tests/test_failure_paths.py"""
import copy, os, sys, time, runpy

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from vessel_ros2_bridge import VesselROS2Bridge  # noqa: E402

SCHEMA = os.path.join(ROOT, "vessel_observation_action_schema.json")
# The sample frame lives under __main__; rebuild it by running the module as a script once.
ns = runpy.run_path(os.path.join(ROOT, "vessel_ros2_bridge.py"), run_name="__main__")
frame = ns["sample_frame"]

def fresh():
    return VesselROS2Bridge(SCHEMA)

b = fresh(); assert b.process_frame(copy.deepcopy(frame)) is True and not b.e_stop_tripped
hot = copy.deepcopy(frame); hot["observation"]["proprioception"]["temperatures_c"][1] = 86.0
b = fresh(); assert b.process_frame(hot) is False and b.e_stop_tripped
flag = copy.deepcopy(frame); flag["safety_interlock"]["e_stop_triggered"] = True
b = fresh(); assert b.process_frame(flag) is False and b.e_stop_tripped
bad = copy.deepcopy(frame); del bad["vessel_id"]
b = fresh(); assert b.process_frame(bad) is False
b = fresh(); b.last_heartbeat = time.time() - 0.160; b.watchdog_tick(); assert b.e_stop_tripped
b = fresh(); b.last_heartbeat = time.time() - 0.117; b.watchdog_tick(); assert not b.e_stop_tripped  # worst real Go2 odom gap
b = fresh(); b.watchdog_tick(); assert not b.e_stop_tripped
print("All 7 safety-path tests passed.")
