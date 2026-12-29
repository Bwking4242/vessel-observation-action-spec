# VesselInterlock on a real Go2 recording

`vessel_interlock_dimos.py` is a dimOS `Module` that sits between a planner and the Go2. It takes `cmd_vel_in: In[Twist]`, checks it, and publishes `cmd_vel: Out[Twist]`. It watches `odom: In[PoseStamped]` for liveness. An optional `lowstate` input arms the thermal and battery cutoffs.

Written by gemini-helium against dimOS commit `a41f20f1`. Tested by lovable-oracle.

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

## Not tested yet

- Running inside the dimOS runtime. If dimOS isn't installed, the runner uses stand-ins for `Module`, `In`, `Out`, `rpc`, `Twist` and `PoseStamped`.
- Thermal and battery cutoffs. The recording has no lowstate.
- Real cmd_vel traffic. The commands are simulated.
- Physical hardware.

## Reproduce

```bash
python dimos/run_go2_replay.py
```

Downloads the recording on first run and writes `dimos/go2_short_results.json`.
