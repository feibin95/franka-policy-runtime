#pragma once
#include <array>
#include <mujoco/mujoco.h>
namespace vla {
class Osc {
public:
  Osc(mjModel *, mjData *, const std::array<double, 7> &initial,
      double gripper);
  void set_goal(const std::array<float, 7> &);
  void control();

private:
  mjModel *m_;
  mjData *d_;
  int site_;
  std::array<int, 7> qpos_, dof_, actuator_;
  std::array<int, 2> grip_;
  std::array<double, 7> initial_;
  std::array<double, 3> goal_pos_;
  std::array<double, 9> goal_ori_;
  double gripper_ = 0;
  int grip_direction_ = 0;
};
} // namespace vla
