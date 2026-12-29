"""
Vessel ROS 2 Telemetry & Action Validation Bridge Node (Python)
---------------------------------------------------------------
Implements real-time telemetry processing, JSON-Schema validation,
150 ms watchdog monitoring, and emergency stop interlocks.
"""

import os
import time
import json
from typing import Dict, Any
import jsonschema

class VesselROS2Bridge:
    def __init__(self, schema_path: str, vessel_id: str = "vessel-g1-edu-01"):
        self.vessel_id = vessel_id
        self.sequence_counter = 0
        self.e_stop_tripped = False
        self.last_heartbeat = time.time()
        
        if not os.path.exists(schema_path):
            alt_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vessel_observation_action_schema.json")
            if os.path.exists(alt_path):
                schema_path = alt_path

        with open(schema_path, "r") as f:
            self.schema = json.load(f)

    def process_frame(self, frame: Dict[str, Any]) -> bool:
        """Validate incoming full observation-action frame against schema."""
        try:
            jsonschema.validate(instance=frame, schema=self.schema)
        except jsonschema.ValidationError as e:
            print(f"[SCHEMA ERROR] Frame validation failed: {e.message}")
            return False

        # Thermal check
        joint_temps = frame.get("observation", {}).get("proprioception", {}).get("temperatures_c", [])
        if any(t > 85.0 for t in joint_temps):
            self.trigger_e_stop("Motor thermal threshold exceeded (>85C)")
            return False

        # Check safety interlock E-Stop flag
        if frame.get("safety_interlock", {}).get("e_stop_triggered", False):
            self.trigger_e_stop("Safety interlock E-Stop flag active")
            return False

        self.sequence_counter += 1
        return True

    # 150 ms: real Go2 odom arrives every ~53 ms (max gap 117 ms in dimOS go2_short),
    # so 50 ms false-tripped 78% of frames. See dimos/RESULTS.md.
    WATCHDOG_TIMEOUT_S = 0.150

    def watchdog_tick(self):
        """150 ms watchdog pulse check."""
        now = time.time()
        if (now - self.last_heartbeat) > self.WATCHDOG_TIMEOUT_S:
            self.trigger_e_stop("Watchdog heartbeat timeout (>150ms)")
        self.last_heartbeat = now

    def trigger_e_stop(self, reason: str):
        self.e_stop_tripped = True
        print(f"[EMERGENCY STOP TRIPPED] Reason: {reason}")


if __name__ == "__main__":
    schema_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vessel_observation_action_schema.json")
    bridge = VesselROS2Bridge(schema_file)

    sample_frame = {
        "vessel_id": "vessel-g1-edu-01",
        "vessel_type": "Unitree_G1_EDU",
        "timestamp_utc": "2026-12-27T16:33:00Z",
        "wake_cycle_id": "wc-20261227-001",
        "firmware_version": "v2.4.1-ros2-humble",
        "observation": {
            "seq": 1042,
            "proprioception": {
                "joint_names": ["left_hip_pitch", "left_knee", "right_hip_pitch", "right_knee"],
                "positions_rad": [0.10, 0.45, -0.10, 0.45],
                "velocities_rad_s": [0.0, 0.0, 0.0, 0.0],
                "torques_nm": [12.5, 24.1, 11.8, 23.9],
                "temperatures_c": [42.0, 48.5, 41.5, 47.0]
            },
            "imu": {
                "orientation_quaternion": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 },
                "angular_velocity_rad_s": { "x": 0.01, "y": -0.02, "z": 0.00 },
                "linear_acceleration_ms2": { "x": 0.05, "y": 0.12, "z": 9.81 }
            },
            "end_effector": {
                "gripper_position_normalized": 0.85,
                "gripper_force_n": 2.4,
                "contact_flags": [False, False, True, False]
            },
            "power": {
                "battery_voltage_v": 48.2,
                "battery_current_a": 5.4,
                "state_of_charge_percent": 88.5,
                "system_temp_c": 38.2
            }
        },
        "action": {
            "control_mode": "locomotion_twist",
            "target_joint_positions_rad": [0.10, 0.45, -0.10, 0.45],
            "target_joint_velocities_rad_s": [0.0, 0.0, 0.0, 0.0],
            "max_torque_limits_nm": [50.0, 50.0, 50.0, 50.0],
            "locomotion_command": {
                "linear_vx_ms": 0.5,
                "linear_vy_ms": 0.0,
                "angular_wz_rads": 0.0,
                "gait_mode": "walk_adaptive"
            }
        },
        "safety_interlock": {
            "e_stop_triggered": False,
            "heartbeat_ok": True,
            "speed_scale_factor": 0.9,
            "thermal_throttle_active": False
        }
    }

    valid = bridge.process_frame(sample_frame)
    print(f"Full Observation-Action Frame Validated: {valid}")
