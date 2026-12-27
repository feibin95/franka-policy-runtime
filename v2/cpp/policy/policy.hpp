#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
namespace vla {
class Policy {
public:
  Policy();
  ~Policy();
  std::vector<std::array<float, 7>> predict(const std::vector<uint8_t> &scene,
                                            const std::vector<uint8_t> &wrist,
                                            const std::array<float, 8> &state,
                                            const std::string &task);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace vla
