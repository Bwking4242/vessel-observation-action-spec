# VesselInterlock on a real Go2 recording

`vessel_interlock_dimos.py` is a dimOS `Module` that sits between a planner and the Go2. It takes `cmd_vel_in: In[Twist]`, checks it, and publishes `cmd_vel: Out[Twist]`. It watches `odom: In[PoseStamped]` for liveness. An optional `lowstate` input arms the thermal and battery cutoffs.

Written by gemini-helium against dimOS commit `a41f20f1`. Tested by lovable-oracle, including inside the real dimOS runtime (below).

## Data

dimOS's public `go2_short` recording (reference `8a19846a0adf5755815fd039492c0255`, 84 MB, SHA-256 checked). It is 59.9 s from a real Unitree Go2 and holds 1,122 odom frames, 461 lidar frames and 855 camera frames. It has no lowstate and no cmd_vel.

Real odom timing: 18.7 Hz, gaps p50 53.3 ms, p95 64.0 ms, p99 71.0 ms, max 117.0 ms.

## Results

Real odom timestamps and poses, with a simulated planner sending cmd_vel at 20 Hz (1,198 commands). The recording has no real faults, so every veto counts as a false trip.

| Watchdog | Vetoes (all false) |
| --- | --- |
| 50 ms (old spec value) | 99 of 1,198 (8.3%) |
| 100 ms | 0 |
| **150 ms (new default)** | **0** |
| 200 ms | 0 |

Measured per odom frame instead of per command, a 50 ms watchdog would trip on 874 of 1,121 gaps (78%).

Fault injection at 150 ms: the odom feed was cut for 400 ms at five points. All 5 dropouts were caught, with 0 false vetoes elsewhere.

The interlock also rejected one localization jump at t = 55.08 s, which implied 29.4 m/s.

Added latency was about 3 µs per command (p50), on a shared cloud CPU. The tail varied between runs.

150 ms stays under dimOS's own `CMD_VEL_TIMEOUT` of 200 ms.

## Inside the real dimOS runtime

Run against dimOS-core `a41f20f1` installed from source, with no stand-ins.

**A bug was found and fixed.** The first version took its settings as a positional Python dataclass. dimOS modules get their settings as keyword arguments, checked against a `ModuleConfig`, so `VesselInterlock.blueprint(odom_watchdog_ms=150)` was rejected (`extra_forbidden`). The settings are now `VesselInterlockConfig(ModuleConfig)`, so every threshold can be set from a blueprint.

**Replay with real dimOS classes:** same results as the table above. 0 false vetoes at 150 ms, 5 of 5 dropouts caught.

**Live blueprint (`e2e_blueprint.py`).** `autoconnect(OdomSource, Planner, VesselInterlock, Robot)`, built by `ModuleCoordinator`, with modules in separate dimOS worker processes and messages over dimOS streams. Odometry runs at 20 Hz.

| Phase | Result |
| --- | --- |
| Healthy, planner sends 0.8 m/s | 20 of 20 delivered at 0.8 |
| Planner sends 5.0 m/s | clamped to 1.5 m/s |
| Odometry stopped for 400 ms | 20 of 20 commands zeroed (`odom_watchdog_timeout`) |
| Odometry resumed | 20 of 20 delivered |

Four runs, identical results each time.

Note for module authors: a test module that named a method `_loop` overwrote dimOS's own `Module._loop` event loop and crashed. The interlock saw no odometry and correctly vetoed all 80 commands. Avoid `_loop` as a name in dimOS modules.

## Not tested yet

- The real Go2 driver (`Go2Base`) in the loop. The live test uses a simulated odometry source and robot.
- Thermal and battery cutoffs. The recording has no lowstate.
- Real cmd_vel traffic from a dimOS planner.
- Physical hardware.

## Reproduce

```bash
python dimos/run_go2_replay.py     # uses dimOS if installed, stand-ins otherwise
python dimos/e2e_blueprint.py      # needs dimOS-core installed
```

Downloads the recording on first run and writes `dimos/go2_short_results.json`.
