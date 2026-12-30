# CodeTrack

**Humanoid motion tracking with a short C++ feedback law: no neural network in the tracker, 0 s of training. Tried on one LAFAN1 dance, in simulation and on a Unitree G1.**

[![Simulation on the left, real Unitree G1 on the right](media/sim_vs_real.gif)](media/sim_vs_real.mp4)

*Left: MuJoCo. Right: the real robot. Click for the full dance.*

The robot copies the dance. 200 times per second it asks "am I leaning? am I drifting?" and corrects its ankles and hips a little. You can read the whole law, and every constant in it.

## Results

| Dance: `dance1_subject3`, 8.2 to 26.8 s | Real G1 | MuJoCo |
|---|---|---|
| Full dance completed | **2/2 runs** | **70/70 runs** (14 conditions × 5 seeds) |
| Joint error to the original clip | 7.4° | 7.0° (no disturbance) |
| Largest body tilt | 18.1° | 17.6° (no disturbance) |

The conditions cover delay, sensor noise, extra mass, low friction, pushes and all of them together. Details and earlier results: [results/](results/README.md).

## Try it in simulation

You need Linux, `git`, `make`, a C++17 compiler, Python 3.10+ and Eigen (`sudo apt install g++ make libeigen3-dev`).

```bash
git clone https://github.com/Huy-Quang-Dao/codeTrack && cd codeTrack
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

./setup.sh                 # get the G1 model and the clip, build, prepare the dance
python sim/run.py          # one run
python sim/run.py --view   # watch it
python sim/run.py --gate   # all 70 runs
```

No GPU is needed. Preparing the dance takes about a second.

## The law

This is the core, from [docs/balance_readable.cpp](docs/balance_readable.cpp). The robot runs [Rules.h](include/codetrack/Rules.h).

```cpp
double pitch = 0.127 * s.lean.y      // leaning forward / back?
             + 0.012 * s.leanRate.y  // how fast?
             + 2.528 * s.offset.x    // body off its place over the feet?
             + 0.395 * s.velocity.x; // body drifting?

leg.anklePitch += clamp(pitch, -0.24, 0.24) - 0.007;
leg.hipPitch   += 0.259 * s.lean.y + 0.013 * s.leanRate.y;
```

It uses only the joint encoders and the IMU. There is no motion capture, no optimizer and no simulation running on the robot. [How it works](docs/METHOD.md) explains each step.

## What "no training" means here

- **The tracker has no neural network**, and no gradient-based or reinforcement learning was used to make it.
- **The constants were searched for in simulation.** AI coding agents wrote the law, ran trials, read the failures and changed the code and the constants. That took 23 logged rounds.
- **On the robot, a separate trained policy handles standing** before and after the dance. It is not used during the dance and is not part of this repository. The simulation here does not need it.

## Limits

- Both feet stay planted. The law cannot step or walk yet, so two short foot lifts in the original clip are removed.
- The constants were tuned for this dance. It does not track all of LAFAN1.
- Two real runs show that it works, not how reliable it is.

## Repository

| Folder | Content |
|---|---|
| [include/codetrack/](include/codetrack/) | The law, exactly as it ran on the robot |
| [config/](config/) | List of dances and the constants of each one |
| [tools/](tools/) | Turns a LAFAN1 clip into a reference for the law |
| [sim/](sim/) | MuJoCo simulation and the 14-condition test |
| [robot/](robot/README.md) | The controller state used on the real G1, and safety notes |
| [results/](results/README.md) | Numbers for every result in this README |
| [docs/](docs/METHOD.md) | How the law works |

## Next

- [x] One LAFAN1 dance on the real G1
- [ ] Dances with stepping
- [ ] More real runs
- [ ] More of LAFAN1 with one set of constants
- [ ] Project page

## Safety

This code moves a 35 kg robot. Test in simulation first, hang the robot from a gantry, and keep the emergency stop in your hand. You use it at your own risk.

## Thanks

- [Learning Beyond Gradients](https://trinkle23897.github.io/learning-beyond-gradients/) by Jiayi Weng, the Heuristic Learning idea that started this project.
- [CBWBT](https://fxxie2.github.io/cbwbt_blog/) and [elf3-heuristic-learning](https://github.com/MineSunshineone/elf3-heuristic-learning), related work on humanoids without a learned tracker. No code from them is used here.
- [LAFAN1](https://github.com/ubisoft/ubisoft-laforge-animation-dataset) by Ubisoft La Forge, and its [G1 retargeting](https://huggingface.co/datasets/lvhaidong/LAFAN1_Retargeting_Dataset).
- [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), [unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) and [MuJoCo](https://github.com/google-deepmind/mujoco).

LAFAN1 is under CC BY-NC-ND 4.0, which does not allow sharing modified versions. This repository therefore contains no motion data: `setup.sh` downloads the clip and builds the reference on your computer.

## Citation

If CodeTrack helps your work, please cite it:

```bibtex
@misc{dao2026codetrack,
  title  = {CodeTrack: Humanoid Motion Tracking with a Simple Feedback Law},
  author = {Dao, Quang Huy},
  year   = {2026},
  url    = {https://github.com/Huy-Quang-Dao/codeTrack}
}
```

Please also cite LAFAN1, the source of the motion:

```bibtex
@article{harvey2020robust,
  title   = {Robust Motion In-Betweening},
  author  = {Harvey, F{\'e}lix G. and Yurick, Mike and Nowrouzezahrai, Derek and Pal, Christopher},
  journal = {ACM Transactions on Graphics (Proceedings of ACM SIGGRAPH)},
  volume  = {39},
  number  = {4},
  year    = {2020}
}
```

## Disclaimer

This is an independent project. It is not affiliated with or endorsed by Unitree or Ubisoft.
