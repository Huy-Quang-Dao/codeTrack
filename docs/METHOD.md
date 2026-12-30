# How CodeTrack works

## 1. Before the dance: prepare the motion

[tools/make_reference.py](../tools/make_reference.py) runs once, offline, in about a second.

1. Cut the clip and resample it from 30 Hz to 200 Hz.
2. Keep the upper body of the dance. Solve the legs with inverse kinematics so both feet stay flat and in place, with the centre of mass above them.
3. Compute feedforward torques with inverse dynamics.

## 2. During the dance: 200 times per second

The code is `Law::step` in [Rules.h](../include/codetrack/Rules.h). The dance uses the branch `if (k[42])`. The other branch is an earlier version of the law that this dance does not use.

1. **Read** joint angles, joint speeds and the IMU.
2. **Check safety.** Stop if a sensor value is invalid, a joint is past its limit, the robot leans too far or the pose is too far from the dance.
3. **Estimate the body velocity** from the legs. The foot carrying more load does not move, so the leg motion tells how the body moves ([estimate.h](../include/codetrack/estimate.h)).
4. **Start from the dance pose** plus the feedforward torque.
5. **Correct the balance:**

| Joint | Reacts to |
|---|---|
| Ankle pitch and roll | lean, lean speed, body position over the feet, body velocity |
| Hip pitch and roll | lean, lean speed |
| All leg joints together | heading error, turning the pelvis while both feet stay in place |

6. **Smooth and limit.** Fade in from the standing pose over 0.45 s, low-pass the joint targets, then limit angle, speed and torque.

One step takes about 4 µs on a desktop CPU. The slowest step in the two real runs took 66 µs, including the logging.

## 3. The constants

[config/dance1_subject3.params](../config/dance1_subject3.params) has 64 numbers, one per line, `k[0]` to `k[63]`. This dance uses these:

| Index | Meaning |
|---|---|
| 5, 6 | scale of the feedforward torque and of the velocity term |
| 16, 17, 18 | fade-in time [s], scale of joint stiffness, scale of joint damping |
| 42 | 1: use the planted-feet law |
| 43 to 46 | ankle pitch: lean, lean speed, position, velocity |
| 47 to 50 | ankle roll: the same four |
| 51, 52 | hip pitch: lean, lean speed |
| 53, 54 | hip roll: lean, lean speed |
| 55 | constant ankle pitch offset [rad] |
| 60, 61 | heading: error, speed |
| 62 | smallest shoulder roll [rad], keeps the arms off the body |
| 63 | strength of the smoothing |

The rest are zero or belong to the earlier branch, which this dance does not use.

## 4. How the law was found

AI coding agents worked in a loop, in simulation only: run trials, look at how the robot failed, state a cause, change the code or the constants, and keep the change only if the score improved. This follows the Heuristic Learning idea from [Learning Beyond Gradients](https://trinkle23897.github.io/learning-beyond-gradients/).

The step that made this dance work was not a better constant. It was planting both feet in the reference first, so the law only has to keep the balance.

## Add a dance

1. Add an entry to [config/motions.json](../config/motions.json) with the clip name, start and end in seconds.
2. Run `./setup.sh <name>`, then `python sim/run.py <name> --gate`.

This only suits parts of a clip where the feet can stay in place. Other dances may need their own constants.
