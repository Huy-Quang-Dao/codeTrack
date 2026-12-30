// One closed-loop trial: MuJoCo at 1 kHz, the control law at 200 Hz.
// Called from sim/run.py through ctypes.
#include <mujoco/mujoco.h>
#include <deque>
#include <random>
#include "Rules.h"
using namespace ct;
using namespace rules;

// env: 0 delay [ms], 1 sensor noise (0/1), 2 side push [N], 3 seed, 4 yaw drift [rad/s], 5.. 29 encoder offsets [rad]
// out: 0 result code, 1 frames completed, 2 mean joint error [deg], 3 largest tilt [rad], 4 mean law time [us]
// poses: one 36-value MuJoCo qpos per control step
extern "C" int codetrack_trial(const mjModel* m, mjData* d, const double* qpos, const double* start_cmd,
                               const Row* ref, int len, const double* k, const double* env,
                               double* out, double* poses) {
  const int delay = int(env[0]);
  const bool noise = env[1] != 0;
  const double push = env[2], drift = env[4];
  const double* offset = env + 5;
  std::mt19937 rng{unsigned(env[3])};
  std::uniform_real_distribution<double> uniform(-1., 1.);
  auto U = [&](double width) { return noise ? width * uniform(rng) : 0.; };

  mj_resetData(m, d);
  std::copy_n(qpos, 36, d->qpos);
  mj_forward(m, d);
  Law law;
  std::copy_n(start_cmd, 116, law.start.begin());
  law.cmd = law.start;
  Cmd applied = law.cmd;
  std::deque<std::pair<int, Cmd>> pending;

  const double *q = d->qpos, *v = d->qvel;
  double error = 0, tilt_max = 0, us = 0;
  int code = active, n = 0;
  for (int i = 0; i < len; i++) {
    const M body = quat(q + 3);
    tilt_max = std::max(tilt_max, std::acos(sat(body(2, 2), 1)));
    if (q[2] < .35) { code = fall; break; }

    Obs s;
    for (int j = 0; j < 29; j++) {
      s[j] = q[7 + j] + offset[j] + U(.01);
      s[29 + j] = v[6 + j] + U(.5);
    }
    M imu = rot(2, i * dt * drift) * body;
    if (noise) {
      V axis(uniform(rng), uniform(rng), uniform(rng));
      imu *= Eigen::AngleAxisd(U(.05), axis.normalized()).toRotationMatrix();
    }
    const Eigen::Quaterniond o(imu);
    s[58] = o.w(); s[59] = o.x(); s[60] = o.y(); s[61] = o.z();
    for (int j = 0; j < 3; j++) s[62 + j] = v[3 + j] + U(.2);

    const auto t0 = Clock::now();
    code = law.step(s, V(0, 0, 9.81), ref, len, k);
    us += std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
    if (code != active) break;
    pending.emplace_back(i * 5 + delay + 1, law.cmd);

    double sum = 0;
    for (int j = 0; j < 29; j++) sum += std::pow(q[7 + j] - ref[i][7 + j], 2);
    error += sum / 29;
    std::copy_n(q, 36, poses + 36 * i);
    n++;
    if (i == len - 1) { code = complete; break; }

    for (int h = 0; h < 5; h++) {
      const int t = i * 5 + h;
      while (!pending.empty() && pending.front().first <= t) {
        applied = pending.front().second;
        pending.pop_front();
      }
      for (int j = 0; j < 29; j++) {
        const double pd = applied[29 + j] * (applied[j] - q[7 + j] - offset[j]) - applied[58 + j] * v[6 + j];
        d->qfrc_applied[6 + j] = sat(applied[87 + j] + pd, effort[j]);
      }
      d->xfrc_applied[6 + 1] = (t % 3000 >= 400 && t % 3000 < 500) ? push : 0;
      mj_step(m, d);
    }
  }
  out[0] = code;
  out[1] = n;
  out[2] = std::sqrt(error / std::max(1, n)) * 180 / M_PI;
  out[3] = tilt_max;
  out[4] = us / std::max(1, n);
  return code;
}
