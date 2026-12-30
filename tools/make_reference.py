"""Turn a retargeted LAFAN1 clip into the reference the law reads. Runs once, offline, with no learning.

1. Cut the clip and resample it from 30 Hz to 200 Hz.
2. Move the legs with inverse kinematics so both feet stay flat and planted under the centre of mass.
3. Smooth the motion, then compute feedforward torques with inverse dynamics.

Output, one row per 5 ms, 127 columns:
  0:36    original clip, MuJoCo qpos (position, quaternion wxyz, 29 joints)
  36:65   adapted joint positions      65:94   their velocities
  94:123  feedforward torques          123     share of the weight on the left foot
  124:127 third row of the adapted pelvis rotation (which way is up)
"""
import argparse
import json
import time
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "external/unitree_mujoco/unitree_robots/g1/scene_29dof.xml"
DT = 0.005


def load_clip(name, start, end):
    x = np.loadtxt(ROOT / f"data/lafan1_g1/{name}.csv", delimiter=",")
    assert x.shape[1] == 36, "expected position, quaternion xyzw and 29 joints"
    x[:, 3:7] = x[:, [6, 3, 4, 5]]  # xyzw to wxyz
    signs = np.cumprod(np.sign((x[1:, 3:7] * x[:-1, 3:7]).sum(1)))
    x[:, 3:7] *= np.r_[1, signs][:, None]
    assert end * 30 <= len(x) - 1 + 1e-6, "the clip is shorter than end_s"
    frames = 30 * (start + np.arange(round((end - start) / DT) + 1) * DT)
    y = np.column_stack([np.interp(frames, np.arange(len(x)), c) for c in x.T])
    y[:, 3:7] /= np.linalg.norm(y[:, 3:7], axis=1)[:, None]
    return y


def smooth(x, sigma):
    t = np.arange(-3 * sigma, 3 * sigma + 1)
    w = np.exp(-0.5 * (t / sigma) ** 2)
    pad = lambda c: np.pad(c, 3 * sigma, mode="edge")
    return np.column_stack([np.convolve(pad(c), w / w.sum(), "valid") for c in x.T])


def matrix(quat):
    out = np.zeros(9)
    mj.mju_quat2Mat(out, quat / np.linalg.norm(quat))
    return out.reshape(3, 3)


def plant_feet(m, clip, pitch=0.57, turn=0.57, width=0.16, foot_yaw=0.17):
    """Keep the upper body of the dance, solve the legs so that both soles stay where they are."""
    d = mj.MjData(m)
    pelvis = m.body("pelvis").id
    feet = [m.body(s + "_ankle_roll_link").id for s in ("left", "right")]
    target = np.array([[-0.03, width, 0.035], [-0.03, -width, 0.035]])
    target_quat = np.zeros((2, 4))
    for i, a in enumerate((foot_yaw, -foot_yaw)):
        mj.mju_axisAngle2Quat(target_quat[i], np.array([0.0, 0.0, 1.0]), a)
    free = np.r_[0:2, 6:18]  # pelvis x, y and the 12 leg joints
    J, e, out = np.zeros((14, 35)), np.zeros(14), []
    first = matrix(clip[0, 3:7])
    yaw0 = np.arctan2(first[1, 0], first[0, 0])
    for row in smooth(clip, 10)[::4]:
        q, R = d.qpos, matrix(row[3:7])
        yaw = np.arctan2(R[1, 0], R[0, 0]) - yaw0
        yaw = np.arctan2(np.sin(yaw), np.cos(yaw))
        tilt = np.array([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(R[2, 0])])
        q[:3] = [0, 0, np.clip(0.768 + 0.73 * (row[2] - 0.78), 0.685, 0.774)]
        mj.mju_euler2Quat(q[3:7], np.r_[turn * yaw, np.clip(pitch * tilt[::-1], -0.298, 0.298)], "zyx")
        q[7:] = row[7:]
        q[7:19] = [-0.32, 0.06, foot_yaw, 0.64, -0.32, -0.06, -0.32, -0.06, -foot_yaw, 0.64, -0.32, 0.06]
        q[19] += 0.52 * (1 - turn) * yaw  # the waist takes part of the turn
        q[20:22] += 0.22 * tilt
        for _ in range(8):
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            mj.mj_jacSubtreeCom(m, d, J[:3], pelvis)
            e[:2] = -d.subtree_com[pelvis, :2]
            for h, f in enumerate(feet):
                a = 2 + 6 * h
                mj.mj_jacBody(m, d, J[a:a + 3], J[a + 3:a + 6], f)
                e[a:a + 3] = target[h] - d.xpos[f]
                mj.mju_subQuat(e[a + 3:a + 6], target_quat[h], d.xquat[f])
                e[a + 3:a + 6] = d.xmat[f].reshape(3, 3) @ e[a + 3:a + 6]
            A = J[:, free]
            step = np.linalg.solve(A.T @ A + 0.00012 * np.eye(14), A.T @ e)
            q[free + (free >= 6)] += np.clip(step, -0.24, 0.24)
            q[[10, 16]] = np.maximum(0.20, q[[10, 16]])  # never lock the knees
            if abs(e).max() < 1e-5:
                break
        out.append(q.copy())
    return np.column_stack([np.interp(np.arange(len(clip)), np.arange(len(out)) * 4, c) for c in np.array(out).T])


def feedforward(m, motion):
    """Inverse dynamics, with the ground force shared between the two feet."""
    pelvis = m.body("pelvis").id
    feet = [m.body(s + "_ankle_roll_link").id for s in ("left", "right")]
    u = smooth(motion, 7)
    u[:, 3:7] /= np.linalg.norm(u[:, 3:7], axis=1)[:, None]
    v = np.empty((len(u), 35))
    for i in range(len(u)):
        mj.mj_differentiatePos(m, v[i], 2 * DT, u[max(0, i - 1)], u[min(i + 1, len(u) - 1)])
    acc = np.gradient(v, DT, axis=0)
    d, jac, torques, left = mj.MjData(m), np.empty((3, 35)), [], []
    for q, dq, ddq in zip(u, v, acc):
        d.qpos[:], d.qvel[:] = q, dq
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        d.qacc[:] = ddq
        f = np.zeros(35)
        mj.mj_rne(m, d, 1, f)
        soles = d.xpos[feet] + d.xmat[feet].reshape(2, 3, 3) @ np.array([0.025, 0, -0.035])
        cop = d.subtree_com[pelvis, :2] - 0.7 * f[:2] / max(200, f[2])
        gap = soles[0, :2] - soles[1, :2]
        w = np.clip((cop - soles[1, :2]) @ gap / (gap @ gap + 1e-6), 0, 1)
        dz = (soles[1, 2] - soles[0, 2]) / 0.035
        w = np.clip(w, np.clip(dz, 0, 1), np.clip(1 + dz, 0, 1))
        left.append(w)
        force = f[:3].copy()
        shift = np.clip(cop - (w * soles[0, :2] + (1 - w) * soles[1, :2]), [-0.055, -0.02], [0.065, 0.02])
        for foot, point, share in zip(feet, soles.copy(), (w, 1 - w)):
            point[:2] += shift
            mj.mj_jac(m, d, jac, None, point, foot)
            f[6:] -= share * (jac[:, 6:].T @ force)
        torques.append(f[6:])
    return u, v, smooth(np.array(torques), 5), smooth(np.array(left)[:, None], 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("motion", nargs="?", default="dance1_subject3", help="a name in config/motions.json")
    name = ap.parse_args().motion
    cfg = json.loads((ROOT / "config/motions.json").read_text())[name]
    t0 = time.perf_counter()
    m = mj.MjModel.from_xml_path(str(MODEL))
    clip = load_clip(cfg["clip"], cfg["start_s"], cfg["end_s"])
    motion = plant_feet(m, clip)
    u, v, torque, left = feedforward(m, motion)
    up = np.array([matrix(q)[2] for q in motion[:, 3:7]])
    data = np.column_stack([clip, u[:, 7:], v[:, 6:], torque, left, up])
    assert data.shape[1] == 127 and np.isfinite(data).all()
    path = ROOT / f"data/reference/{name}.txt"
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, data, fmt="%.9g")
    print(f"{path.relative_to(ROOT)}: {len(data)} rows, {(len(data) - 1) * DT:.1f} s of motion, "
          f"made in {time.perf_counter() - t0:.1f} s")


if __name__ == "__main__":
    main()
