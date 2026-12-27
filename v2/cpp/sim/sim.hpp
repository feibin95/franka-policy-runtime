#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
namespace vla {
struct Observation {
  std::vector<uint8_t> scene, wrist;
  std::array<float, 8> state{};
  std::string task;
};
class Sim {
public:
  Sim();
  ~Sim();
  Sim(const Sim &) = delete;
  Sim &operator=(const Sim &) = delete;
  Observation observe();
  bool step(const std::array<float, 7> &action);
  double sim_time() const;
  int steps() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace vla
