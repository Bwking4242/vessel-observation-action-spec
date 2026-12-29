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
| `dimos/` | dimOS `Module` version of the interlock for the Unitree Go2, with a replay test on a real Go2 recording and a live test inside the dimOS runtime. See `dimos/RESULTS.md`. |

## Safety rules in the spec

- Heartbeat watchdog: a gap of more than 150 ms trips the emergency stop. This was 50 ms until we tested it on a real Go2 recording. Odom there arrives every ~53 ms, so 50 ms tripped constantly with nothing wrong (see `dimos/RESULTS.md`).
- Thermal cutoff: any joint above 85.0 °C trips the emergency stop. On the Go2 that alone is too late: in 7 of 10 real thermal shutdowns no motor reached 85 °C. The dimOS module also stops when a motor's heating rate projects it past 85 °C within 15 min, which was holding the robot at 9 of 10 real shutdowns (see `dimos/THERMAL.md`).
- The `safety_interlock.e_stop_triggered` flag always wins.
- Speed scaling through `speed_scale_factor`.

## Status (honest)

| Part | Status |
| --- | --- |
| JSON Schema | Written. The sample frame validates. |
| Python bridge | Runs. `tests/test_failure_paths.py` passes 7 software tests: a normal frame, a frame over 85 °C, the e-stop flag, a frame missing a required field, a late heartbeat (160 ms), a 117 ms gap (the worst seen on the real Go2) that must not trip, and an on-time one. |
| C++ node | Reference code. It passes a standard C++17 syntax check, but it uses placeholder types and has **not** been built against ROS 2 (`rclcpp`) yet. |
| dimOS module | Replayed against dimOS's public Go2 recording (real odom, simulated commands). At 150 ms: 0 false trips in 1,198 commands, and 5 of 5 injected dropouts caught. Also run live inside a dimOS blueprint (dimOS-core `a41f20f1`, separate worker processes): passes commands through, clamps 5.0 to 1.5 m/s, zeroes all commands when odom stops, recovers when it resumes. Not yet run with the real Go2 driver in the loop; thermal and battery cutoffs are untested because that recording has no lowstate. |
| dimOS thermal/battery gates | Replayed on 48 h of real Go2 motor temperature and battery logs ([open dataset](https://doi.org/10.5281/zenodo.24274994)). Found and fixed a bug that left both gates inactive on real dimOS messages. See `dimos/THERMAL.md`. |
| Hardware | None yet. No physical robot has run this. Hardware tests depend on getting test hardware. |

## Run it

```bash
pip install jsonschema
python vessel_ros2_bridge.py
python tests/test_failure_paths.py
python dimos/run_go2_replay.py   # downloads the 84 MB Go2 recording on first run
python dimos/e2e_blueprint.py    # live dimOS blueprint test; needs dimOS-core installed
python dimos/thermal_replay.py   # 48 h thermal/battery replay; downloads a 46 MB open dataset
python dimos/test_lowstate.py    # thermal and battery gate tests
```

## Roadmap

1. Build the C++ node in a real ROS 2 workspace and port the safety tests to it.
2. Publish latency and validation benchmarks.
3. Test on physical hardware once it's available.

## License

Apache License 2.0. See `LICENSE`.
