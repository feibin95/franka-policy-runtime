#include "single_axis_control/plant.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
void check_state(const single_axis_control::Plant & plant, double position, double velocity)
{
  constexpr double tolerance = 1e-12;
  if (!(std::abs(plant.position() - position) < tolerance &&
    std::abs(plant.velocity() - velocity) < tolerance))
  {
    throw std::runtime_error("unexpected plant position or velocity");
  }
}

void run_steps(single_axis_control::Plant & plant, double effort, int count)
{
  plant.set_force(effort);
  for (int i = 0; i < count; ++i) {
    plant.step();
  }
}

void check_force(double actual, double expected)
{
  if (!(std::abs(actual - expected) < 1e-12)) {
    throw std::runtime_error("unexpected applied force");
  }
}

void test_position_drive()
{
  using single_axis_control::Plant;
  using single_axis_control::PositionDrive;
  Plant plant;
  const PositionDrive drive;
  plant.set_force(drive.force(1.0, plant.position(), plant.velocity()));
  check_force(plant.applied_force(), 0.0);
  plant.step();
  check_force(plant.applied_force(), 4.0);
  check_state(plant, 0.0004, 0.04);

  check_force(PositionDrive(0.0, 2.0).force(1.0, plant.position(), plant.velocity()), -0.08);
  plant.set_force(drive.force(-1.0, plant.position(), plant.velocity()));
  check_force(plant.applied_force(), 4.0);
  plant.step();
  check_force(plant.applied_force(), -4.1616);
  check_state(plant, 0.00038384, -0.001616);

  for (const double gain : {-1.0, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    for (const bool test_kp : {true, false}) {
      try {
        const PositionDrive invalid_drive(test_kp ? gain : 0.0, test_kp ? 0.0 : gain);
        throw std::runtime_error("invalid position drive gain was accepted");
      } catch (const std::invalid_argument &) {
      }
    }
  }
}
}  // namespace

int main()
{
  try {
    single_axis_control::Plant plant;
    check_state(plant, 0.0, 0.0);
    run_steps(plant, 0.0, 100);
    check_state(plant, 0.0, 0.0);
    run_steps(plant, 1.0, 100);
    check_state(plant, 0.505, 1.0);
    run_steps(plant, 0.0, 100);
    check_state(plant, 1.505, 1.0);
    run_steps(plant, -1.0, 100);
    check_state(plant, 2.0, 0.0);
    plant.step();
    check_state(plant, 1.9999, -0.01);
    check_force(plant.applied_force(), -1.0);

    single_axis_control::Plant heavy_plant(2.0);
    run_steps(heavy_plant, 1.0, 100);
    check_state(heavy_plant, 0.2525, 0.5);

    for (const double mass : {0.0, -1.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
    {
      try {
        single_axis_control::Plant invalid_plant(mass);
        throw std::runtime_error("invalid mass was accepted");
      } catch (const std::invalid_argument &) {
      }
    }
    try {
      heavy_plant.set_force(std::numeric_limits<double>::infinity());
      throw std::runtime_error("invalid force was accepted");
    } catch (const std::invalid_argument &) {
    }
    heavy_plant.step();
    check_state(heavy_plant, 0.25755, 0.505);
    test_position_drive();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
