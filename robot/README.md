# On the real G1

These two files ran on the robot. They are here to read, not a ready-to-run package.

- [State_CodeTrack.h](State_CodeTrack.h): runs the law at 200 Hz, sends the motor commands, stops on bad data and writes the log.
- [Loopback.h](Loopback.h): reads the sensors and the constants, and has a listen-only test that sends nothing.

They plug into the state machine of [unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) (`deploy/robots/g1_29dof`) as the state type `CodeTrack`. They expect a state named `BFM`: our own trained standing policy, which is not included. You need a stable standing controller of your own in its place.

In that project the constants are `config/codetrack/clear.params` (here `config/dance1_subject3.params`) and the reference is `config/codetrack/turn_d1.txt` (here `data/reference/dance1_subject3.txt`).

| Sensor data unchanged for | What happens |
|---|---|
| up to 20 ms | keep dancing (the real robot repeats values for about 10 ms) |
| more than 20 ms | hand over to the standing policy |
| more than 100 ms | motors go limp with damping: **the robot collapses unless it hangs from a gantry** |

## Before you try

1. Pass all 70 simulation runs with your exact files.
2. Run the listen-only test on the robot.
3. Hang the robot from a gantry and clear the space around it.
4. Keep the emergency stop in your hand, with a second person watching.
