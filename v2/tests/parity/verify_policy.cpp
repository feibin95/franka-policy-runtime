#include "policy.hpp"
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
int main() {
  auto dir = std::getenv("VLA_VERIFY_DIR");
  std::string root = dir ? dir : "artifacts/native-policy-fixtures";
  vla::Policy p;
  double maximum = 0;
  bool ok = true;
  std::cout << "{\"cases\":[";
  for (int i = 0; i < 2; i++) {
    std::ifstream f(root + "/case" + std::to_string(i) + ".bin",
                    std::ios::binary);
    std::vector<uint8_t> a(256 * 256 * 3), b(a.size());
    std::array<float, 8> s;
    std::array<float, 70> expected;
    f.read((char *)a.data(), a.size());
    f.read((char *)b.data(), b.size());
    f.read((char *)s.data(), sizeof(s));
    f.read((char *)expected.data(), sizeof(expected));
    if (!f)
      throw std::runtime_error("missing oracle case");
    auto start = std::chrono::steady_clock::now();
    auto actual = p.predict(a, b, s,
                            "pick up the black bowl on the wooden cabinet and "
                            "place it on the plate");
    double sec = std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - start)
                     .count(),
           err = 0;
    for (int j = 0; j < 70; j++) {
      double d = std::abs(double(actual[j / 7][j % 7]) - expected[j]);
      if (!std::isfinite(d))
        ok = false;
      err = std::max(err, d);
    }
    maximum = std::max(maximum, err);
    ok = ok && err < 1e-4;
    if (i)
      std::cout << ",";
    std::cout << "{\"index\":" << i
              << ",\"values_compared\":70,\"seconds\":" << sec
              << ",\"max_abs_error\":" << err << "}";
  }
  std::cout << "],\"max_abs_error\":" << maximum
            << ",\"passed\":" << (ok ? "true" : "false") << "}" << std::endl;
  return ok ? 0 : 1;
}
