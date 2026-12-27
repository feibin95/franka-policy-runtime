#include "osc.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
using Mat = std::vector<std::vector<double>>;
Mat zeros(int r, int c) { return Mat(r, std::vector<double>(c)); }
Mat tr(const Mat &a) {
  auto b = zeros(a[0].size(), a.size());
  for (size_t i = 0; i < a.size(); ++i)
    for (size_t j = 0; j < a[0].size(); ++j)
      b[j][i] = a[i][j];
  return b;
}
Mat mul(const Mat &a, const Mat &b) {
  auto c = zeros(a.size(), b[0].size());
  for (size_t i = 0; i < a.size(); ++i)
    for (size_t k = 0; k < b.size(); ++k)
      for (size_t j = 0; j < b[0].size(); ++j)
        c[i][j] += a[i][k] * b[k][j];
  return c;
}
Mat pinv(Mat a) {
  int n = a.size();
  auto v = zeros(n, n);
  for (int i = 0; i < n; ++i)
    v[i][i] = 1;
  for (int it = 0; it < 200 * n * n; ++it) {
    int p = 0, q = 1;
    double mx = 0;
    for (int i = 0; i < n; ++i)
      for (int j = i + 1; j < n; ++j)
        if (std::abs(a[i][j]) > mx) {
          mx = std::abs(a[i][j]);
          p = i;
          q = j;
        }
    if (mx < 1e-13)
      break;
    double phi = .5 * std::atan2(2 * a[p][q], a[q][q] - a[p][p]),
           c = std::cos(phi), s = std::sin(phi);
    for (int k = 0; k < n; ++k) {
      double x = a[k][p], y = a[k][q];
      a[k][p] = c * x - s * y;
      a[k][q] = s * x + c * y;
    }
    for (int k = 0; k < n; ++k) {
      double x = a[p][k], y = a[q][k];
      a[p][k] = c * x - s * y;
      a[q][k] = s * x + c * y;
    }
    for (int k = 0; k < n; ++k) {
      double x = v[k][p], y = v[k][q];
      v[k][p] = c * x - s * y;
      v[k][q] = s * x + c * y;
    }
  }
  double maxval = 0;
  for (int i = 0; i < n; ++i)
    maxval = std::max(maxval, std::abs(a[i][i]));
  auto out = zeros(n, n);
  for (int k = 0; k < n; ++k)
    if (std::abs(a[k][k]) > maxval * 1e-15)
      for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j)
          out[i][j] += v[i][k] * v[j][k] / a[k][k];
  return out;
}
int id(mjModel *m, int type, const std::string &name) {
  int x = mj_name2id(m, type, name.c_str());
  if (x < 0)
    throw std::runtime_error("missing model element: " + name);
  return x;
}
} // namespace
namespace vla {
Osc::Osc(mjModel *m, mjData *d, const std::array<double, 7> &initial,
         double gripper)
    : m_(m), d_(d), initial_(initial), gripper_(gripper) {
  site_ = id(m, mjOBJ_SITE, "gripper0_grip_site");
  for (int i = 0; i < 7; ++i) {
    int j = id(m, mjOBJ_JOINT, "robot0_joint" + std::to_string(i + 1));
    qpos_[i] = m->jnt_qposadr[j];
    dof_[i] = m->jnt_dofadr[j];
    actuator_[i] =
        id(m, mjOBJ_ACTUATOR, "robot0_torq_j" + std::to_string(i + 1));
  }
  for (int i = 0; i < 2; ++i)
    grip_[i] = id(m, mjOBJ_ACTUATOR,
                  "gripper0_gripper_finger_joint" + std::to_string(i + 1));
  for (int i = 0; i < 3; ++i)
    goal_pos_[i] = d->site_xpos[site_ * 3 + i];
  for (int i = 0; i < 9; ++i)
    goal_ori_[i] = d->site_xmat[site_ * 9 + i];
}
void Osc::set_goal(const std::array<float, 7> &a) {
  for (int i = 0; i < 3; ++i)
    goal_pos_[i] =
        d_->site_xpos[site_ * 3 + i] + std::clamp(double(a[i]), -1., 1.) * .05;
  double v[3];
  double angle = 0;
  for (int i = 0; i < 3; ++i) {
    v[i] = std::clamp(double(a[i + 3]), -1., 1.) * .5;
    angle += v[i] * v[i];
  }
  angle = std::sqrt(angle);
  if (angle > 1e-12) {
    double q[4], rot[9];
    double axis[3] = {v[0] / angle, v[1] / angle, v[2] / angle};
    mju_axisAngle2Quat(q, axis, angle);
    mju_quat2Mat(rot, q);
    mju_mulMatMat(goal_ori_.data(), rot, d_->site_xmat + site_ * 9, 3, 3, 3);
  }
  grip_direction_ = (a[6] > 0) - (a[6] < 0);
}
void Osc::control() {
  gripper_ = std::clamp(gripper_ - .01 * grip_direction_, -1., 1.);
  int nv = m_->nv;
  std::vector<double> jp(3 * nv), jr(3 * nv), full(nv * nv);
  mj_jacSite(m_, d_, jp.data(), jr.data(), site_);
  mj_fullM(m_, full.data(), d_->qM);
  auto M = zeros(7, 7), J = zeros(6, 7);
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j)
      M[i][j] = full[dof_[i] * nv + dof_[j]];
    for (int k = 0; k < 3; ++k) {
      J[k][i] = jp[k * nv + dof_[i]];
      J[k + 3][i] = jr[k * nv + dof_[i]];
    }
  }
  auto inv = pinv(M), jt = tr(J);
  auto lf = pinv(mul(mul(J, inv), jt));
  auto jpos = Mat(J.begin(), J.begin() + 3), jori = Mat(J.begin() + 3, J.end());
  auto lp = pinv(mul(mul(jpos, inv), tr(jpos))),
       lr = pinv(mul(mul(jori, inv), tr(jori)));
  auto n = mul(mul(mul(inv, jt), lf), J);
  for (int i = 0; i < 7; ++i)
    for (int j = 0; j < 7; ++j)
      n[i][j] = (i == j ? 1. : 0.) - n[i][j];
  double err[6] = {};
  auto R = d_->site_xmat + site_ * 9;
  for (int i = 0; i < 3; ++i) {
    err[i] = goal_pos_[i] - d_->site_xpos[site_ * 3 + i];
    int j = (i + 1) % 3, k = (i + 2) % 3;
    for (int col = 0; col < 3; ++col)
      err[i + 3] += .5 * (R[j * 3 + col] * goal_ori_[k * 3 + col] -
                          R[k * 3 + col] * goal_ori_[j * 3 + col]);
  }
  auto wrench = zeros(6, 1);
  for (int i = 0; i < 6; ++i) {
    double vel = 0;
    for (int j = 0; j < 7; ++j)
      vel += J[i][j] * d_->qvel[dof_[j]];
    wrench[i][0] = 150 * err[i] - 2 * std::sqrt(150.) * vel;
  }
  auto force = mul(lp, Mat(wrench.begin(), wrench.begin() + 3)),
       torque = mul(lr, Mat(wrench.begin() + 3, wrench.end()));
  for (int i = 0; i < 3; ++i) {
    wrench[i][0] = force[i][0];
    wrench[i + 3][0] = torque[i][0];
  }
  auto tau = mul(jt, wrench);
  auto desired = zeros(7, 1);
  for (int i = 0; i < 7; ++i)
    desired[i][0] = 10 * (initial_[i] - d_->qpos[qpos_[i]]) -
                    2 * std::sqrt(10.) * d_->qvel[dof_[i]];
  auto nulltau = mul(tr(n), mul(M, desired));
  for (int i = 0; i < 7; ++i) {
    int a = actuator_[i];
    double t = tau[i][0] + nulltau[i][0] + d_->qfrc_bias[dof_[i]];
    d_->ctrl[a] = std::clamp(t, m_->actuator_ctrlrange[2 * a],
                             m_->actuator_ctrlrange[2 * a + 1]);
  }
  for (int i = 0; i < 2; ++i) {
    int a = grip_[i];
    double x = i ? -gripper_ : gripper_;
    d_->ctrl[a] =
        m_->actuator_ctrlrange[2 * a] +
        (x + 1) * .5 *
            (m_->actuator_ctrlrange[2 * a + 1] - m_->actuator_ctrlrange[2 * a]);
  }
}
} // namespace vla
