#include "single_axis_control/mode.hpp"

#include <stdexcept>

using namespace single_axis_control;

int main()
{
  Joint wrist("wrist");
  wrist.active = Mode::position;
  Mode next;
  bool changed;
  const auto check = [](bool ok) {
    if (!ok) {throw std::runtime_error("incorrect joint mode decision");}
  };
  check(wrist.plan({"axis/effort"}, {}, next, changed) && !changed && next == Mode::position);
  check(!wrist.plan({"wrist/velocity"}, {}, next, changed));
  check(!wrist.plan({"wrist/position"}, {}, next, changed));
  check(!wrist.plan({}, {"wrist/effort"}, next, changed));
  check(!wrist.plan({"wrist/velocity", "wrist/effort"}, {"wrist/position"}, next, changed));
  check(wrist.plan({"wrist/position"}, {"wrist/position"}, next, changed) &&
    changed && next == Mode::position);
  check(wrist.plan({"wrist/velocity"}, {"wrist/position"}, next, changed) &&
    changed && next == Mode::velocity);
  check(wrist.plan({}, {"wrist/position"}, next, changed) && changed && next == Mode::idle);
  check(wrist.active == Mode::position);
}
