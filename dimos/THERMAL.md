# Thermal and battery gates on 48 hours of real Go2 data

We had never tested the module's thermal and battery cutoffs, because the dimOS Go2 recordings have no low-state stream. This test uses the open **Unitree Go2 Motor Thermal Dataset** (Ségas, Opra, Ghafari, Stewart, 2026, [doi:10.5281/zenodo.24274994](https://doi.org/10.5281/zenodo.24274994), CC BY 4.0). It has 23 sessions and 48 hours from two Go2 robots, logged every 2 s: 12 motor temperatures, battery state of charge, voltage and current. Ten sessions contain a real thermal shutdown (the robot's own overheat protection), and two run the battery empty. We thank the authors for publishing it.

`thermal_replay.py` downloads the data (46 MB) and feeds every row to the real `VesselInterlock` dimOS module as a dimOS-shaped `LowStateMsg`, with a 1 m/s command each row.

## Finding 1: the gates never fired on a real dimOS message (bug, fixed)

dimOS delivers `LowStateMsg` as a plain dict: `{"type", "topic", "data": {"motor_state": [...], "bms_state": {...}}}`. The module read fields with `getattr`, which returns nothing on a dict. On dimOS's own sample Go2 message it read **no temperature and no battery**, so both gates were silently inactive while reporting the low-state stream as seen. The extractor now reads dicts (and still reads objects). It also stops mixing the mainboard sensor (`temperature_ntc1`) into the motor limit. `test_lowstate.py` covers both points.

## Finding 2: an 85 °C cutoff is too late for this robot

The Go2 shuts itself down near 86 °C, and earlier when a motor heats fast. In the data, the hottest motor at shutdown was 71 to 86 °C. In 7 of the 10 shutdowns no motor ever reached 85 °C, so the old rule never stopped the robot before it stopped itself.

We added a rate-aware rule: veto when the hottest motor, projected 15 min ahead at its heating rate over the last 5 min, would reach 85 °C (only above 60 °C). The static 85 °C limit stays as a hard limit. We picked the settings on the dataset's train and val sessions only, then scored the held-out test sessions once.

The table shows whether the interlock was **holding the robot stopped at the moment of the real shutdown**, and for how long that stop had been continuous:

| Session | Split | Hottest motor at shutdown | Old (85 °C only) | New (rate-aware) |
| --- | --- | --- | --- | --- |
| 20260728_01 | val | 86 °C | stopped 36.5 min before | stopped 36.7 min before |
| 20260806_01 | val | 82 °C | not stopped | 4.3 min |
| 20260811_01 | val | 83 °C | not stopped | 6.4 min |
| 20260812_00 | val | 83 °C | not stopped | 4.5 min |
| 20260812_01 | val | 71 °C (10 kg payload) | not stopped | 0.4 min |
| 20260813_00 | val | 86 °C | 1.9 min | 21.3 min |
| 20260826_00 | test | 84 °C | not stopped | 3.5 min |
| 20260827_00 | test | 84 °C | not stopped | **not stopped** |
| 20260911_01 | test | 86 °C | 15.4 min | 17.2 min |
| 20260911_02 | test | 81 °C | not stopped | 8.5 min |
| **Total** | | | **3 of 10** (test: 1 of 4) | **9 of 10** (test: 3 of 4) |

The cost is stopping walks that would have finished. In the 13 sessions without a shutdown, the new rule vetoed **3.6%** of walking time (old rule: 0%). For comparison, simply lowering the static limit to 74 °C also covers every shutdown but vetoes 7.6% of that walking time, and its warning on held-out shutdowns can be as short as 3.3 min.

The miss is 20260827_00. Its hottest motor sat on a plateau at about 84 °C, so the heating rate was near zero and the projection stayed under 85 °C. We did not tune for it, because it is a test session.

## Finding 3: the battery gate holds up

In both sessions that ran the battery empty, the 15% cutoff fired 20.8 and 22.8 min before the end, and the 25% warning fired 37.7 and 41.4 min before. Four completed sessions were walked down to 2 to 12% on purpose, so on those the cutoff would have ended the walk about 20 min early. That is the intended trade.

## Limits

- **Open-loop replay.** The robot in the logs kept walking. A real veto stops it, and a stopped robot cools, so the walking-time cost here is an upper bound on how often walking stops, not on how long.
- **Small sample.** 10 shutdowns, 2 robots, one indoor lab at 22 to 30 °C ambient, a 2 s log step, and temperatures as window means. Hotter rooms, other firmware or other gaits may behave differently.
- **Reported motor temperatures only.** The protection trips on a winding node the robot does not report. That is why the reported value at shutdown varies from 71 to 86 °C.
- **No hardware run.** The rate rule has not stopped a real robot yet.

## Reproduce

```bash
python thermal_replay.py   # needs dimOS-core; downloads the dataset on first run
python holding.py          # the table above
python walk_cost.py        # walking time each rule stops
python test_lowstate.py    # 7 gate tests
```

Outputs are in `thermal_results.json`, `thermal_holding.json`, `thermal_summary.json` and `thermal_walk_cost.json`.
