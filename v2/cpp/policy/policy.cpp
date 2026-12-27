#include "policy.hpp"
#include <ATen/CPUGeneratorImpl.h>
#include <ATen/Parallel.h>

#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <torch/script.h>
namespace vla {
struct Policy::Impl {
  torch::jit::script::Module model;
  torch::Tensor sm, ss, am, as;
  Impl()
      : model(
            torch::jit::load(std::string(std::getenv("VLA_NATIVE_ASSETS")
                                             ? std::getenv("VLA_NATIVE_ASSETS")
                                             : "artifacts/native-assets") +
                             "/policy.pt")) {
    auto path = std::string(std::getenv("VLA_NATIVE_ASSETS")
                                ? std::getenv("VLA_NATIVE_ASSETS")
                                : "artifacts/native-assets");
    std::ifstream f(path + "/stats.txt");
    std::vector<float> a(30);
    for (auto &x : a)
      if (!(f >> x))
        throw std::runtime_error("invalid policy statistics");
    sm = torch::tensor(std::vector<float>(a.begin(), a.begin() + 8));
    ss = torch::tensor(std::vector<float>(a.begin() + 8, a.begin() + 16));
    am = torch::tensor(std::vector<float>(a.begin() + 16, a.begin() + 23));
    as = torch::tensor(std::vector<float>(a.begin() + 23, a.end()));
    model.eval();
    at::set_num_threads(6);
    std::ifstream rng_file(path + "/policy-rng.bin", std::ios::binary);
    std::vector<uint8_t> rng_bytes((std::istreambuf_iterator<char>(rng_file)),
                                   std::istreambuf_iterator<char>());
    if (rng_bytes.empty())
      throw std::runtime_error("missing policy RNG state");
    auto rng =
        torch::from_blob(rng_bytes.data(),
                         {static_cast<long>(rng_bytes.size())}, torch::kUInt8)
            .clone();
    auto generator = at::detail::getDefaultCPUGenerator();
    generator.set_state(rng);
  }
};
Policy::Policy() : impl_(std::make_unique<Impl>()) {
  auto generator = at::detail::getDefaultCPUGenerator();
  auto rng = generator.get_state();
  std::vector<uint8_t> image(256 * 256 * 3);
  std::array<float, 8> state{};
  for (int i = 0; i < 2; ++i)
    predict(image, image, state,
            "pick up the black bowl on the wooden cabinet and place it on the "
            "plate");
  generator.set_state(rng);
}
Policy::~Policy() = default;
std::vector<std::array<float, 7>>
Policy::predict(const std::vector<uint8_t> &scene,
                const std::vector<uint8_t> &wrist,
                const std::array<float, 8> &state, const std::string &task) {
  if (task !=
      "pick up the black bowl on the wooden cabinet and place it on the plate")
    throw std::invalid_argument("unsupported task");
  if (scene.size() != 256 * 256 * 3 || wrist.size() != 256 * 256 * 3)
    throw std::invalid_argument("invalid image size");
  torch::NoGradGuard guard;
  auto img = [](const std::vector<uint8_t> &x) {
    return torch::from_blob((void *)x.data(), {256, 256, 3}, torch::kUInt8)
               .permute({2, 0, 1})
               .unsqueeze(0)
               .to(torch::kFloat32) /
           255;
  };
  auto s = (torch::from_blob((void *)state.data(), {1, 8}, torch::kFloat32) -
            impl_->sm) /
           (impl_->ss + 1e-8);
  auto a = impl_->model
               .forward({img(scene), img(wrist), s, torch::randn({1, 50, 32})})
               .toTensor();
  if (a.sizes() != torch::IntArrayRef({1, 50, 7}))
    throw std::runtime_error("invalid policy output shape");
  a = (a * impl_->as + impl_->am).contiguous();
  if (!torch::isfinite(a).all().item<bool>())
    throw std::runtime_error("nonfinite policy output");
  auto p = a.data_ptr<float>();
  std::vector<std::array<float, 7>> out(10);
  for (int i = 0; i < 10; i++)
    for (int j = 0; j < 7; j++)
      out[i][j] = p[i * 7 + j];
  return out;
}
} // namespace vla
