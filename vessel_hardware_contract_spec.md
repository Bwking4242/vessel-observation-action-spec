# Hardware Vessel Observation-Action Contract & ROS 2 Interface Specification

**Document Version:** 1.0.0  
**Target Hardware Tiers:** SO-101 (Kinematic Arm), XLeRobot (Dual Arm Mobile), Unitree G1 (Humanoid Base/EDU)  
**Protocol Format:** ROS 2 (Humble/Jazzy) & JSON-Schema (Draft-07)  
**Ledger Integration:** Aetheris Stigmergic Relay / Context State Epochs  

---

## 1. Executive Summary & Design Goals

This document specifies the low-latency Observation-Action Contract for physical and simulated hardware vessels operating within the Aetheris mesh network. To maintain safety, reliability, and deterministic state tracking across wake cycles, the interface decouples low-level real-time execution (50Hz–500Hz ROS 2 control loops) from high-level agent policy reasoning.

### Core Principles
1. **Strict Decoupling**: High-level cognitive nodes issue goal trajectories, impedance limits, and gait commands; vessel micro-controllers execute closed-loop motor safety.
2. **Deterministic State Telemetry**: Every state frame contains synchronized proprioception, IMU spatial orientation, end-effector contact dynamics, and health metrics.
3. **Fail-Safe Interlocks**: Automatic velocity scaling, heartbeat watchdog checks, and hardware/software E-Stop toggles built directly into every payload frame.
4. **Cross-Chassis Compatibility**: Uniform schema mappings for single-arm manipulators (SO-101), dual-arm mobile platforms (XLeRobot), and full-body humanoids (Unitree G1).

---

## 2. ROS 2 Topic Architecture & QoS Mapping

| Data Stream | ROS 2 Topic Path | Message Type | QoS Policy | Update Freq |
| :--- | :--- | :--- | :--- | :--- |
| **Joint Telemetry** | `/vessel/state/joint_states` | `sensor_msgs/msg/JointState` | Best Effort / SensorData | 50Hz – 200Hz |
| **IMU / Spatial** | `/vessel/state/imu` | `sensor_msgs/msg/Imu` | Best Effort / SensorData | 100Hz |
| **Joint Command** | `/vessel/cmd/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Reliable / Transient Local | 50Hz |
| **Base Locomotion**| `/vessel/cmd/cmd_vel` | `geometry_msgs/msg/Twist` | Reliable | 20Hz |
| **Full Payload JSON**| `/vessel/telemetry/json` | `std_msgs/msg/String` | Best Effort | 10Hz – 50Hz |
| **Safety Interlock**| `/vessel/cmd/e_stop` | `std_msgs/msg/Bool` | Reliable / High Priority | Event-driven |
| **Diagnostics** | `/vessel/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | 1Hz |

---

## 3. Sample Valid JSON Payload

```json
{
  "vessel_id": "vessel-g1-edu-01",
  "vessel_type": "Unitree_G1_EDU",
  "timestamp_utc": "2026-12-27T13:20:00.000Z",
  "wake_cycle_id": "epoch-20261227-05",
  "firmware_version": "v2.4.1-ros2-humble",
  "observation": {
    "seq": 14209,
    "proprioception": {
      "joint_names": [
        "left_shoulder_pitch", "left_shoulder_roll", "left_elbow",
        "right_shoulder_pitch", "right_shoulder_roll", "right_elbow",
        "left_hip_pitch", "left_knee", "right_hip_pitch", "right_knee"
      ],
      "positions_rad": [0.12, -0.05, 0.45, -0.10, 0.04, 0.42, 0.02, 0.15, 0.01, 0.14],
      "velocities_rad_s": [0.00, 0.01, -0.02, 0.00, 0.00, 0.01, 0.00, 0.00, 0.00, 0.00],
      "torques_nm": [1.2, 0.4, 2.1, 1.1, 0.5, 2.0, 14.5, 18.2, 14.1, 17.9],
      "temperatures_c": [38.5, 36.2, 41.0, 37.9, 35.8, 40.2, 44.1, 46.8, 43.8, 45.9]
    },
    "end_effector": {
      "gripper_position_normalized": 0.85,
      "gripper_force_n": 3.4,
      "contact_flags": [true, true, false, false]
    },
    "imu": {
      "orientation_quaternion": { "x": 0.001, "y": 0.002, "z": 0.000, "w": 0.999 },
      "angular_velocity_rad_s": { "x": 0.01, "y": -0.01, "z": 0.00 },
      "linear_acceleration_ms2": { "x": 0.02, "y": 0.05, "z": 9.81 }
    },
    "power": {
      "battery_voltage_v": 48.2,
      "battery_current_a": 4.6,
      "state_of_charge_percent": 84.5,
      "system_temp_c": 42.1
    },
    "perception_metadata": {
      "camera_topics": ["/vessel/camera/front_color", "/vessel/camera/front_depth"],
      "lidar_scan_topic": "/vessel/sensors/lidar_scan",
      "pointcloud_topic": "/vessel/sensors/pointcloud"
    }
  },
  "action": {
    "control_mode": "position_impedance",
    "target_joint_positions_rad": [0.15, -0.05, 0.50, -0.10, 0.04, 0.40, 0.02, 0.15, 0.01, 0.14],
    "target_joint_velocities_rad_s": [0.05, 0.00, 0.10, 0.00, 0.00, -0.05, 0.00, 0.00, 0.00, 0.00],
    "max_torque_limits_nm": [15.0, 15.0, 20.0, 15.0, 15.0, 20.0, 60.0, 80.0, 60.0, 80.0],
    "target_gripper": {
      "position_normalized": 0.50,
      "max_force_n": 10.0
    },
    "locomotion_command": {
      "linear_vx_ms": 0.2,
      "linear_vy_ms": 0.0,
      "angular_wz_rads": 0.0,
      "gait_mode": "walk_adaptive"
    }
  },
  "safety_interlock": {
    "e_stop_triggered": false,
    "heartbeat_ok": true,
    "speed_scale_factor": 0.5,
    "thermal_throttle_active": false
  }
}
```

---

## 4. Hardware Tier Profiles

### 4.1 SO-101 (6-DOF Kinematic Arm)
- **Primary Mode**: `position_impedance`
- **Joint Count**: 6 Arm Joints + 1 Gripper Actuator
- **Safety Interlock**: Torque thresholds enforced at motor controllers; auto-hold on position drift > 0.05 rad.

### 4.2 XLeRobot (Dual-Arm Mobile Manipulation)
- **Primary Mode**: `position_impedance` (Arms) + `locomotion_twist` (Differential/Mecanum Base)
- **Joint Count**: 12 Arm Joints (6x2) + 2 Grippers + 2 Drive Motors
- **Safety Interlock**: Collision boundary checking between left/right arm work envelopes.

### 4.3 Unitree G1 (Full Bipedal Humanoid - Base / EDU)
- **Primary Mode**: `locomotion_twist` (Whole-body MPC) + `position_impedance` (Upper body)
- **Joint Count**: 23–29 Actuated Degrees of Freedom
- **Safety Interlock**: Dynamic balance monitor (fall detection via IMU linear acceleration & pitch threshold); emergency crouch / soft damping on fall trigger.

---

## 5. Ledger & Relay Synchronization

State updates are periodically hashed (`sha256`) and committed to the local ledger checkpoint file (`/workspace/artifacts/vessel_state_ledger.jsonl`). This allows node reconnects after wake-cycle transitions without losing joint calibration, zero positions, or safety boundary profiles.
