"""Run the control law in MuJoCo.

  python sim/run.py                         one clean run
  python sim/run.py --video out.mp4         the same, saved as a video (needs ffmpeg)
  python sim/run.py --view                  the same, shown in the MuJoCo viewer
  python sim/run.py --gate                  14 test conditions x 5 seeds
"""
import argparse
import csv
import ctypes as C
import json
import multiprocessing as mp
import subprocess
import time
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "external/unitree_mujoco/unitree_robots/g1/scene_29dof.xml"
RESULT = "active complete tilt error deadline limit fall invalid".split()
CONDITIONS = {
    "nominal": "no disturbance",
    "delay10": "commands arrive 10 ms late",
    "delay20": "commands arrive 20 ms late",
    "noise": "sensor noise",
    "heavy": "every link 5% heavier",
    "slippery": "friction 0.55",
    "push": "100 N side push for 0.1 s, every 3 s",
    "friction": "random friction, 0.3 to 1.2",
    "com": "centre of mass of the torso moved by up to 2.5 to 5 cm",
    "encoder": "joint sensors off by up to 0.01 rad",
    "heading": "drifting heading",
    "noise_delay20": "sensor noise and 20 ms delay",
    "random": "friction, centre of mass, noise, delay, encoder and heading, all random",
    "all": "noise, 20 ms delay, heavier, slippery and pushes together",
}
# Joint stiffness and damping before the scale in the parameter file (see include/codetrack/CodeTrack.h)
KP = np.array([200, 180, 100, 210, 125, 85] * 2 + [160, 200, 200] + [36, 36, 26, 30, 12, 9, 9] * 2, float)
KD = np.array([9, 8, 4, 9, 4, 3] * 2 + [6, 6, 6] + [1.6, 1.6, 1.2, 1.3, 0.7, 0.55, 0.55] * 2)


def library():
    lib = C.CDLL(str(ROOT / "build/libcodetrack_sim.so"))
    arr = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    lib.codetrack_trial.argtypes = [C.c_void_p, C.c_void_p, arr, arr, arr, C.c_int, arr, arr, arr, arr]
    return lib


def build_model(condition, rng):
    m = mj.MjModel.from_xml_path(str(MODEL))
    m.opt.timestep = 0.001
    if condition in ("heavy", "all"):
        m.body_mass[:] *= 1.05
        m.body_inertia[:] *= 1.05
    if condition in ("slippery", "all"):
        m.geom_friction[:, 0] = 0.55
    if condition in ("friction", "random"):
        m.geom_friction[:, 0] = rng.uniform(0.3, 1.2)
    if condition in ("com", "random"):
        m.body_ipos[m.body("torso_link").id] += rng.uniform(-1, 1, 3) * [0.025, 0.05, 0.05]
    mj.mj_setConst(m, mj.MjData(m))
    return m


def start_pose(m, ref):
    """Stand still in the first pose of the reference, feet on the floor."""
    d = mj.MjData(m)
    up = ref[0, 124:127]
    mj.mju_euler2Quat(d.qpos[3:7], np.array([0, -np.arcsin(up[0]), np.arctan2(up[1], up[2])]), "zyx")
    d.qpos[7:] = ref[0, 36:65]
    d.qpos[2] = 1
    mj.mj_kinematics(m, d)
    feet = [i for i in range(m.ngeom) if m.geom_contype[i] and m.body(m.geom_bodyid[i]).name.endswith("ankle_roll_link")]
    d.qpos[2] -= min(d.geom_xpos[i, 2] - m.geom_size[i, 0] for i in feet)
    return d.qpos.copy()


def trial(motion, condition="nominal", seed=42):
    cfg = json.loads((ROOT / "config/motions.json").read_text())[motion]
    ref = np.loadtxt(ROOT / f"data/reference/{motion}.txt")
    k = np.loadtxt(ROOT / cfg["params"])
    rng = np.random.default_rng(seed)
    m = build_model(condition, rng)
    d = mj.MjData(m)
    delay = {"delay10": 10, "delay20": 20, "noise_delay20": 20, "all": 20, "random": 5 * int(rng.integers(0, 9))}.get(condition, 0)
    noise = condition in ("noise", "noise_delay20", "random", "all")
    push = 100 if condition in ("push", "all") else 0
    drift = rng.normal() * np.deg2rad(0.519) if condition in ("heading", "random") else 0
    offset = rng.uniform(-0.01, 0.01, 29) if condition in ("encoder", "random") else np.zeros(29)
    env = np.r_[delay, noise, push, seed, drift, offset].astype(float)
    qpos = start_pose(m, ref)
    command = np.r_[qpos[7:], KP * k[17], KD * k[18], ref[0, 94:123]]
    out, poses = np.zeros(5), np.zeros((len(ref), 36))
    library().codetrack_trial(m._address, d._address, qpos, command, ref, len(ref), k, env, out, poses)
    n = int(out[1])
    row = dict(motion=motion, condition=condition, seed=seed, result=RESULT[int(out[0])],
               seconds=round(max(0, n - 1) * 0.005, 3), joint_error_deg=round(out[2], 2),
               max_tilt_deg=round(float(np.rad2deg(out[3])), 1), law_us=round(out[4], 1))
    return row, m, poses[:n]


def job(args):
    return trial(*args)[0]


def gate(motion, seeds, workers, path):
    jobs = [(motion, c, s) for c in CONDITIONS for s in seeds]
    with mp.Pool(workers) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    if path:
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, rows[0], lineterminator="\n")
            w.writeheader()
            w.writerows(rows)
    for c, text in CONDITIONS.items():
        r = [x for x in rows if x["condition"] == c]
        print(f"{c:14s} {sum(x['result'] == 'complete' for x in r)}/{len(r)}   {text}")
    print(f"{'total':14s} {sum(x['result'] == 'complete' for x in rows)}/{len(rows)}")


def camera(cam):
    cam.lookat[:] = [0, 0, 0.75]
    cam.distance, cam.azimuth, cam.elevation = 2.8, 180, -6


def save_video(m, poses, path):
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    d, r, cam = mj.MjData(m), mj.Renderer(m, 720, 1280), mj.MjvCamera()
    camera(cam)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720",
                           "-r", "40", "-i", "-", "-pix_fmt", "yuv420p", "-crf", "20", str(path)], stdin=subprocess.PIPE)
    for q in poses[::5]:
        d.qpos[:] = q
        mj.mj_forward(m, d)
        r.update_scene(d, cam)
        ff.stdin.write(r.render().tobytes())
    ff.stdin.close()
    if ff.wait():
        raise SystemExit("ffmpeg failed")
    print("saved", path)


def show(m, poses):
    import mujoco.viewer
    d = mj.MjData(m)
    with mujoco.viewer.launch_passive(m, d) as v:
        camera(v.cam)
        while v.is_running():
            t0 = time.perf_counter()
            for i, q in enumerate(poses):
                if not v.is_running():
                    break
                d.qpos[:] = q
                mj.mj_forward(m, d)
                v.sync()
                time.sleep(max(0, t0 + i * 0.005 - time.perf_counter()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("motion", nargs="?", default="dance1_subject3", help="a name in config/motions.json")
    ap.add_argument("--condition", choices=CONDITIONS, default="nominal")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--video", type=Path)
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--gate", action="store_true", help="run every condition with 5 seeds")
    ap.add_argument("--csv", type=Path, help="with --gate: save every run")
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args()
    if a.gate:
        return gate(a.motion, range(42, 47), a.workers, a.csv)
    row, m, poses = trial(a.motion, a.condition, a.seed)
    print("  ".join(f"{k}={v}" for k, v in row.items()))
    if a.video:
        save_video(m, poses, a.video)
    if a.view:
        show(m, poses)


if __name__ == "__main__":
    main()
