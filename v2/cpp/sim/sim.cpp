#include "sim.hpp"
#include "osc.hpp"
#include <OpenGL/OpenGL.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <string>
namespace vla {
struct Sim::Impl {
  mjModel *m = nullptr;
  mjData *d = nullptr;
  std::unique_ptr<Osc> osc;
  CGLPixelFormatObj pixel = nullptr;
  CGLContextObj gl = nullptr;
  mjvScene scene{};
  mjvOption option{};
  mjvCamera camera{};
  mjrContext render{};
  int count = 0, site, hand, fingers[2], bowl, plate;
  int id(mjtObj type, const char *name) {
    int v = mj_name2id(m, type, name);
    if (v < 0)
      throw std::runtime_error(std::string("missing model element ") + name);
    return v;
  }
  Impl() {
    const char *env = std::getenv("VLA_NATIVE_ASSETS");
    std::string root = env ? env : VLA_DEFAULT_ASSETS;
    m = mj_loadModel((root + "/black-bowl.mjb").c_str(), nullptr);
    if (!m)
      throw std::runtime_error("cannot load black-bowl.mjb");
    d = mj_makeData(m);
    std::ifstream state(root + "/integration.bin", std::ios::binary);
    int state_size = mj_stateSize(m, mjSTATE_INTEGRATION);
    std::vector<mjtNum> values(state_size);
    if (!state.read(reinterpret_cast<char *>(values.data()),
                    values.size() * sizeof(mjtNum)))
      throw std::runtime_error("invalid integration.bin");
    mj_setState(m, d, values.data(), mjSTATE_INTEGRATION);
    mj_forward(m, d);
    // Restore the solver warmstart after forward recomputes derived quantities.
    mj_setState(m, d, values.data(), mjSTATE_INTEGRATION);
    site = id(mjOBJ_SITE, "gripper0_grip_site");
    hand = id(mjOBJ_BODY, "robot0_right_hand");
    fingers[0] = m->jnt_qposadr[id(mjOBJ_JOINT, "gripper0_finger_joint1")];
    fingers[1] = m->jnt_qposadr[id(mjOBJ_JOINT, "gripper0_finger_joint2")];
    bowl = id(mjOBJ_BODY, "akita_black_bowl_1_main");
    plate = id(mjOBJ_BODY, "plate_1_main");
    CGLPixelFormatAttribute attrs[] = {
        kCGLPFAOpenGLProfile,
        (CGLPixelFormatAttribute)kCGLOGLPVersion_Legacy,
        kCGLPFAColorSize,
        (CGLPixelFormatAttribute)24,
        kCGLPFAAlphaSize,
        (CGLPixelFormatAttribute)8,
        kCGLPFADepthSize,
        (CGLPixelFormatAttribute)24,
        kCGLPFAStencilSize,
        (CGLPixelFormatAttribute)8,
        kCGLPFAMultisample,
        kCGLPFASampleBuffers,
        (CGLPixelFormatAttribute)1,
        kCGLPFASamples,
        (CGLPixelFormatAttribute)4,
        kCGLPFAAccelerated,
        (CGLPixelFormatAttribute)0};
    GLint n = 0;
    if (CGLChoosePixelFormat(attrs, &pixel, &n) ||
        CGLCreateContext(pixel, nullptr, &gl) || CGLSetCurrentContext(gl))
      throw std::runtime_error("CGL context creation failed");
    mjv_defaultScene(&scene);
    mjv_defaultOption(&option);
    option.geomgroup[0] = 0;
    option.geomgroup[1] = 1;
    mjv_defaultCamera(&camera);
    mjr_defaultContext(&render);
    mjv_makeScene(m, &scene, 10000);
    mjr_makeContext(m, &render, mjFONTSCALE_150);
    mjr_setBuffer(mjFB_OFFSCREEN, &render);
    std::array<double, 7> initial{};
    std::ifstream initial_file(root + "/initial_joint.txt");
    for (auto &v : initial)
      if (!(initial_file >> v))
        throw std::runtime_error("invalid initial_joint.txt");
    double gripper;
    std::ifstream grip_file(root + "/gripper_current_action.txt");
    if (!(grip_file >> gripper))
      throw std::runtime_error("invalid gripper_current_action.txt");
    osc = std::make_unique<Osc>(m, d, initial, gripper);
  }
  ~Impl() {
    osc.reset();
    if (gl) {
      CGLSetCurrentContext(gl);
      mjr_freeContext(&render);
      mjv_freeScene(&scene);
      CGLSetCurrentContext(nullptr);
      CGLReleaseContext(gl);
    }
    if (pixel)
      CGLReleasePixelFormat(pixel);
    if (d)
      mj_deleteData(d);
    if (m)
      mj_deleteModel(m);
  }
  std::vector<uint8_t> image(const char *name) {
    CGLSetCurrentContext(gl);
    camera.type = mjCAMERA_FIXED;
    camera.fixedcamid = id(mjOBJ_CAMERA, name);
    mjv_updateScene(m, d, &option, nullptr, &camera, mjCAT_ALL, &scene);
    mjrRect rect{0, 0, 256, 256};
    mjr_render(rect, &scene, &render);
    std::vector<uint8_t> raw(256 * 256 * 3), out(raw.size());
    mjr_readPixels(raw.data(), nullptr, rect, &render);
    for (int y = 0; y < 256; y++)
      for (int x = 0; x < 256; x++)
        for (int c = 0; c < 3; c++)
          out[(y * 256 + x) * 3 + c] = raw[((255 - y) * 256 + 255 - x) * 3 + c];
    return out;
  }
  bool success() {
    const mjtNum *a = d->xpos + 3 * bowl;
    const mjtNum *b = d->xpos + 3 * plate;
    if (a[2] < b[2] || std::hypot(a[0] - b[0], a[1] - b[1]) >= 0.03)
      return false;
    for (int i = 0; i < d->ncon; i++) {
      auto &c = d->contact[i];
      const char *x = mj_id2name(m, mjOBJ_GEOM, c.geom1);
      const char *y = mj_id2name(m, mjOBJ_GEOM, c.geom2);
      if (!x || !y)
        continue;
      std::string s(x), t(y);
      if ((s.rfind("akita_black_bowl_1_", 0) == 0 &&
           t.rfind("plate_1_", 0) == 0) ||
          (t.rfind("akita_black_bowl_1_", 0) == 0 &&
           s.rfind("plate_1_", 0) == 0))
        return true;
    }
    return false;
  }
};
Sim::Sim() : impl_(std::make_unique<Impl>()) {}
Sim::~Sim() = default;
Observation Sim::observe() {
  auto &p = *impl_;
  Observation o;
  o.scene = p.image("agentview");
  o.wrist = p.image("robot0_eye_in_hand");
  for (int i = 0; i < 3; i++)
    o.state[i] = p.d->site_xpos[3 * p.site + i];
  const mjtNum *q = p.d->xquat + 4 * p.hand;
  float w = std::clamp(float(q[0]), -1.f, 1.f);
  float den = std::sqrt(std::max(0.f, 1 - w * w));
  for (int i = 0; i < 3; i++)
    o.state[3 + i] =
        den > 1e-10f ? float(q[i + 1]) / den * (2 * std::acos(w)) : 0;
  for (int i = 0; i < 2; i++)
    o.state[6 + i] = p.d->qpos[p.fingers[i]];
  o.task =
      "pick up the black bowl on the wooden cabinet and place it on the plate";
  return o;
}
bool Sim::step(const std::array<float, 7> &a) {
  auto &p = *impl_;
  for (int i = 0; i < int(0.05 / p.m->opt.timestep); i++) {
    // robosuite updates derived quantities once in its environment loop and
    // once in Controller.update() before computing this substep's torques.
    mj_forward(p.m, p.d);
    mj_forward(p.m, p.d);
    if (i == 0)
      p.osc->set_goal(a);
    p.osc->control();
    mj_step(p.m, p.d);
  }
  ++p.count;
  return p.success();
}
double Sim::sim_time() const { return impl_->d->time; }
int Sim::steps() const { return impl_->count; }
} // namespace vla
