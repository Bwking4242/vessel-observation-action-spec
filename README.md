# Vessel Observation-Action Spec

An open, schema-strict observation-action contract for ROS 2 robots, from 6-DOF arms to legged platforms. It defines one JSON frame that carries what the robot senses (joints, IMU, end effector, power), what it is told to do, and a safety-interlock block that must be checked on every frame.

## What's here

| File | What it is |
| --- | --- |
| `vessel_observation_action_schema.json` | The contract, as a JSON Schema (Draft-07). |
| `vessel_hardware_contract_spec.md` | Topic map, QoS settings, field definitions and safety rules. |
| `vessel_ros2_bridge.py` | Python bridge that validates frames against the schema and runs the safety checks. |
| `vessel_telemetry_node.cpp` | C++ reference node showing how the same checks sit in a ROS 2 control loop. |
| `tests/test_failure_paths.py` | Software tests for the bridge's safety paths. |

## Safety rules in the spec

- Heartbeat watchdog: a gap of more than 50 ms trips the emergency stop.
- Thermal cutoff: any joint above 85.0 °C trips the emergency stop.
- The `safety_interlock.e_stop_triggered` flag always wins.
- Speed scaling through `speed_scale_factor`.

## Status (honest)

| Part | Status |
| --- | --- |
| JSON Schema | Written. The sample frame validates. |
| Python bridge | Runs. `tests/test_failure_paths.py` passes 6 software tests: a normal frame, a frame over 85 °C, the e-stop flag, a frame missing a required field, a late heartbeat (60 ms) and an on-time one. |
| C++ node | Reference code. It passes a standard C++17 syntax check, but it uses placeholder types and has **not** been built against ROS 2 (`rclcpp`) yet. |
| Hardware | None yet. No physical robot has run this. Hardware tests depend on getting test hardware. |

## Run it

```bash
pip install jsonschema
python vessel_ros2_bridge.py
python tests/test_failure_paths.py
```

## Roadmap

1. Build the C++ node in a real ROS 2 workspace and port the safety tests to it.
2. Publish latency and validation benchmarks.
3. Test on physical hardware once it's available.

## License

Apache License 2.0. See `LICENSE`.
