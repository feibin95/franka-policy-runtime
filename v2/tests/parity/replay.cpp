#include "sim.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

template <class T> std::vector<T> read(const std::string &p) {
  std::ifstream f(p, std::ios::binary | std::ios::ate);
  if (!f)
    throw std::runtime_error("cannot open " + p);
  auto size = f.tellg();
  if (size < 0 || size % sizeof(T))
    throw std::runtime_error("bad file size " + p);
  std::vector<T> result(static_cast<size_t>(size) / sizeof(T));
  f.seekg(0);
  f.read(reinterpret_cast<char *>(result.data()), size);
  if (!f)
    throw std::runtime_error("cannot read " + p);
  return result;
}
int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: vla_native_replay DATA_DIR\n";
    return 2;
  }
  try {
    std::string p = std::string(argv[1]) + "/";
    auto actions = read<float>(p + "actions.bin"),
         states = read<float>(p + "states.bin");
    auto scenes = read<uint8_t>(p + "scenes.bin"),
         wrists = read<uint8_t>(p + "wrists.bin"),
         success = read<uint8_t>(p + "successes.bin");
    const size_t n = success.size(), pixels = 256 * 256 * 3;
    if (actions.size() != n * 7 || states.size() != (n + 1) * 8 ||
        scenes.size() != (n + 1) * pixels || wrists.size() != scenes.size())
      throw std::runtime_error("inconsistent trajectory sizes");
    vla::Sim sim;
    double max_state = 0, scene_sum = 0, wrist_sum = 0;
    int first_success = -1, mismatch = 0;
    std::ofstream detail(p + "replay-steps.csv");
    detail
        << "step,state_max,scene_mae,wrist_mae,native_success,python_success\n";
    for (size_t i = 0; i <= n; ++i) {
      double step_state = 0, step_scene = 0, step_wrist = 0;
      auto o = sim.observe();
      if (i == 0) {
        std::ofstream a(p + "native-scene0.bin", std::ios::binary);
        a.write(reinterpret_cast<const char *>(o.scene.data()), o.scene.size());
        std::ofstream b(p + "native-wrist0.bin", std::ios::binary);
        b.write(reinterpret_cast<const char *>(o.wrist.data()), o.wrist.size());
      }
      if (o.scene.size() != pixels || o.wrist.size() != pixels)
        throw std::runtime_error("unexpected image size");
      for (size_t j = 0; j < 8; ++j)
        step_state = std::max(step_state,
                              double(std::abs(o.state[j] - states[i * 8 + j])));
      max_state = std::max(max_state, step_state);
      for (size_t j = 0; j < pixels; ++j) {
        step_scene += std::abs(int(o.scene[j]) - int(scenes[i * pixels + j]));
        step_wrist += std::abs(int(o.wrist[j]) - int(wrists[i * pixels + j]));
      }
      scene_sum += step_scene;
      wrist_sum += step_wrist;
      detail << i << "," << step_state << "," << step_scene / pixels << ","
             << step_wrist / pixels << ",";
      if (i < n) {
        std::array<float, 7> a;
        std::copy_n(actions.begin() + i * 7, 7, a.begin());
        bool ok = sim.step(a);
        if (ok && first_success < 0)
          first_success = int(i + 1);
        if (ok != bool(success[i]))
          ++mismatch;
        detail << ok << "," << int(success[i]);
      }
      detail << "\n";
    }
    const double scene_mae = scene_sum / ((n + 1) * pixels),
                 wrist_mae = wrist_sum / ((n + 1) * pixels);
    const double state_limit = 0.001, image_limit = 5.0;
    const bool pass = max_state <= state_limit && scene_mae <= image_limit &&
                      wrist_mae <= image_limit && mismatch == 0;
    std::ofstream report(p + "replay-report.json");
    report << "{\n  \"steps\": " << n << ",\n  \"max_state_abs\": " << max_state
           << ",\n  \"scene_mae\": " << scene_mae
           << ",\n  \"wrist_mae\": " << wrist_mae
           << ",\n  \"native_first_success\": " << first_success
           << ",\n  \"success_mismatches\": " << mismatch
           << ",\n  \"state_limit\": " << state_limit
           << ",\n  \"image_mae_limit\": " << image_limit
           << ",\n  \"pass\": " << (pass ? "true" : "false") << "\n}\n";
    if (!report)
      throw std::runtime_error("cannot write report");
    std::cout << "state max " << max_state << ", scene MAE " << scene_mae
              << ", wrist MAE " << wrist_mae << ", success mismatches "
              << mismatch << '\n';
    return pass ? 0 : 1;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
