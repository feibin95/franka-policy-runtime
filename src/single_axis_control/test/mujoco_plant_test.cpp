#include "single_axis_control/physics.hpp"
#include "single_axis_control/plant.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
using single_axis_control::JointState;
using single_axis_control::make_mujoco;
using single_axis_control::Plant;

void check_state(
  const JointState & actual, double position, double velocity, double effort)
{
  constexpr double tolerance = 1e-12;
  if (!(std::abs(actual.position - position) < tolerance &&
    std::abs(actual.velocity - velocity) < tolerance &&
    std::abs(actual.effort - effort) < tolerance))
  {
    std::cerr << "expected (" << position << ", " << velocity << ", " << effort << "), got ("
              << actual.position << ", " << actual.velocity << ", " << actual.effort << ")\n";
    throw std::runtime_error("unexpected MuJoCo joint state");
  }
}

template<typename Operation>
void expect_invalid(Operation operation)
{
  try {
    operation();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("invalid MuJoCo input was accepted");
}

void test_slide(const std::string & axis_path)
{
  for (const double mass : {1.0, 2.5}) {
    auto mujoco = make_mujoco(axis_path, {"axis"}, mass);
    Plant plant(mass);
    check_state(mujoco->read(0), 0.0, 0.0, 0.0);
    for (const double effort : {0.0, 4.0, 0.0, -2.5}) {
      plant.set_force(effort);
      for (int tick = 0; tick < 100; ++tick) {
        plant.step();
        mujoco->step({effort});
        check_state(mujoco->read(0), plant.position(), plant.velocity(), plant.applied_force());
      }
    }
  }
}

void test_independent_joints(const std::string & two_axes_path)
{
  auto mujoco = make_mujoco(two_axes_path, {"wrist", "axis"}, 2.0);
  check_state(mujoco->read(0), 0.0, 0.0, 0.0);
  check_state(mujoco->read(1), 0.0, 0.0, 0.0);

  mujoco->step({2.0, 0.0});
  check_state(mujoco->read(0), 0.0002, 0.02, 2.0);
  check_state(mujoco->read(1), 0.0, 0.0, 0.0);

  mujoco->step({0.0, 4.0});
  check_state(mujoco->read(0), 0.0004, 0.02, 0.0);
  check_state(mujoco->read(1), 0.0002, 0.02, 4.0);

  expect_invalid([&] {mujoco->step({1.0});});
  expect_invalid([&] {mujoco->step({0.0, std::numeric_limits<double>::infinity()});});
  check_state(mujoco->read(0), 0.0004, 0.02, 0.0);
  check_state(mujoco->read(1), 0.0002, 0.02, 4.0);
}

void test_invalid_models(const std::string & axis_path, const std::string & two_axes_path)
{
  expect_invalid([&] {make_mujoco(axis_path + ".missing", {"axis"}, 1.0);});
  expect_invalid([&] {make_mujoco(axis_path, {"wrist"}, 1.0);});
  expect_invalid([&] {make_mujoco(two_axes_path, {"axis"}, 1.0);});
  expect_invalid([&] {make_mujoco(two_axes_path, {"axis", "axis"}, 1.0);});
  expect_invalid([&] {make_mujoco(axis_path, {"axis"}, 0.0);});
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "expected the MuJoCo model directory\n";
    return 1;
  }
  const std::string config_dir = argv[1];
  const std::string axis_path = config_dir + "/axis.xml";
  const std::string two_axes_path = config_dir + "/two_axes.xml";

  try {
    test_slide(axis_path);
    test_independent_joints(two_axes_path);
    test_invalid_models(axis_path, two_axes_path);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
