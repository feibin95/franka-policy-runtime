cmake_minimum_required(VERSION 3.20)

list(APPEND CMAKE_PREFIX_PATH "${VLA_SITE_PACKAGES}/torch/share/cmake")
find_package(Torch REQUIRED)
add_library(vla_policy policy.cpp)
target_include_directories(vla_policy PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vla_policy PUBLIC ${TORCH_LIBRARIES})

target_compile_features(vla_policy PRIVATE cxx_std_20)
