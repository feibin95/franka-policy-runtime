#include "single_axis_control/physics.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace single_axis_control
{
namespace
{
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

Model load_model(const std::string & path)
{
  char error[1024] = {};
  Model model(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model) {
    throw std::invalid_argument("cannot load MuJoCo model " + path + ": " + error);
  }
  return model;
}

struct JointMapping
{
  int position;
  int velocity;
  int actuator;
};

class MujocoPlant : public Physics
{
public:
  MujocoPlant(const std::string & model_path, const std::vector<std::string> & joints, double mass)
  : model_(load_model(model_path)), data_(nullptr, mj_deleteData)
  {
    if (!std::isfinite(mass) || mass <= 0.0) {
      throw std::invalid_argument("mass must be finite and positive");
    }

    const auto & model = *model_;
    if (joints.empty() || joints.size() != static_cast<size_t>(model.njnt) ||
      model.nq != model.njnt || model.nv != model.njnt || model.nu != model.njnt ||
      model.opt.timestep != 0.01 || model.opt.integrator != mjINT_EULER ||
      mju_norm3(model.opt.gravity) != 0.0 || model.neq != 0 || model.ntendon != 0)
    {
      throw std::invalid_argument("MuJoCo model does not match the free 10 ms joint system");
    }

    int axis_body = -1;
    for (const auto & name : joints) {
      const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, name.c_str());
      if (joint < 0 || (name != "axis" && name != "wrist")) {
        throw std::invalid_argument("unsupported MuJoCo joint: " + name);
      }

      const int body = model.jnt_bodyid[joint];
      const int position = model.jnt_qposadr[joint];
      const int velocity = model.jnt_dofadr[joint];
      const auto duplicate = std::find_if(mappings_.begin(), mappings_.end(),
        [position](const JointMapping & mapping) {return mapping.position == position;});
      const bool is_axis = name == "axis";
      const int expected_type = is_axis ? mjJNT_SLIDE : mjJNT_HINGE;
      if (duplicate != mappings_.end() || model.jnt_type[joint] != expected_type ||
        model.body_parentid[body] != 0 || model.body_jntnum[body] != 1 ||
        model.body_subtreemass[body] != model.body_mass[body] ||
        model.qpos0[position] != 0.0 || model.jnt_limited[joint] ||
        model.jnt_actfrclimited[joint] || model.jnt_stiffness[joint] != 0.0 ||
        model.dof_damping[velocity] != 0.0 || model.dof_frictionloss[velocity] != 0.0 ||
        model.dof_armature[velocity] != 0.0)
      {
        throw std::invalid_argument("incompatible MuJoCo joint: " + name);
      }

      const int actuator = find_motor(joint, name);
      mappings_.push_back({position, velocity, actuator});
      if (is_axis) {
        axis_body = body;
      }
    }
    if (axis_body < 0) {
      throw std::invalid_argument("MuJoCo model requires an axis slide joint");
    }

    model_->body_mass[axis_body] = mass;
    data_.reset(mj_makeData(model_.get()));
    if (!data_) {
      throw std::runtime_error("cannot allocate MuJoCo state");
    }
    mj_setConst(model_.get(), data_.get());
    mj_resetData(model_.get(), data_.get());
    mj_forward(model_.get(), data_.get());
  }

  JointState read(size_t index) const override
  {
    const auto & mapping = mappings_.at(index);
    return {
      data_->qpos[mapping.position], data_->qvel[mapping.velocity],
      data_->qfrc_actuator[mapping.velocity]};
  }

  void step(const std::vector<double> & efforts) override
  {
    if (efforts.size() != mappings_.size()) {
      throw std::invalid_argument("one effort is required per MuJoCo joint");
    }
    for (const double effort : efforts) {
      if (!std::isfinite(effort)) {
        throw std::invalid_argument("effort must be finite");
      }
    }
    for (size_t index = 0; index < efforts.size(); ++index) {
      data_->ctrl[mappings_[index].actuator] = efforts[index];
    }
    mj_step(model_.get(), data_.get());
  }

private:
  int find_motor(int joint, const std::string & name) const
  {
    const auto & model = *model_;
    int motor = -1;
    for (int actuator = 0; actuator < model.nu; ++actuator) {
      if (model.actuator_trntype[actuator] != mjTRN_JOINT ||
        model.actuator_trnid[2 * actuator] != joint)
      {
        continue;
      }
      if (motor >= 0 || model.actuator_gear[6 * actuator] != 1.0 ||
        model.actuator_gaintype[actuator] != mjGAIN_FIXED ||
        model.actuator_gainprm[mjNGAIN * actuator] != 1.0 ||
        model.actuator_dyntype[actuator] != mjDYN_NONE ||
        model.actuator_biastype[actuator] != mjBIAS_NONE ||
        model.actuator_ctrllimited[actuator] || model.actuator_forcelimited[actuator])
      {
        throw std::invalid_argument("expected one unit-gain MuJoCo motor for joint: " + name);
      }
      motor = actuator;
    }
    if (motor < 0) {
      throw std::invalid_argument("missing MuJoCo motor for joint: " + name);
    }
    return motor;
  }

  Model model_;
  Data data_;
  std::vector<JointMapping> mappings_;
};
}  // namespace

std::unique_ptr<Physics> make_mujoco(
  const std::string & model_path, const std::vector<std::string> & joints, double mass)
{
  return std::make_unique<MujocoPlant>(model_path, joints, mass);
}
}  // namespace single_axis_control
