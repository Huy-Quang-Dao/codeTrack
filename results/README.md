# Results

Joint error is the root mean square difference to the original clip, over all 29 joints and all frames. The clip was changed to plant the feet, so part of this error is there by design.

## 2026-12-30: `dance1_subject3`, 8.2 to 26.8 s

### Real Unitree G1 (29 joints)

| Run | Frames completed | Joint error | Largest tilt | Longest control gap |
|---|---|---|---|---|
| 1 | 3721/3721 | 7.44° | 18.1° | 5.01 ms |
| 2 | 3721/3721 | 7.39° | 18.1° | 5.03 ms |

The law ran on the robot's own computer. A trained policy did the standing before and after. Raw logs are not shared because they contain the LAFAN1 motion.

### Simulation, this repository

`python sim/run.py --gate`, every run in [sim_gate_dance1_subject3.csv](sim_gate_dance1_subject3.csv). A run counts when the law finishes all 18.6 s without a safety stop.

**70/70**: 5/5 in each of the 14 conditions. No trained policy is involved. The robot starts in the first pose of the dance.

### Simulation, full robot sequence

This earlier test also included the trained standing policy before and after the dance and a 1 ms time limit for each control step: **69/70**. The one stop was a control step that took 3 ms on a busy computer. The robot stayed standing in all 70.

### What does not work yet

| Test | Completed |
|---|---|
| Walking clips | 0/126 |
| Full LAFAN1 clips, start to end | 0/34 |
| Dance with steps, `dance1_subject2` 13.0 to 23.4 s | 0/42 |
