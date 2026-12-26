#include "aerial_disturbance.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
std::string Number(double value)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.9g", value);
  return buffer;
}

std::string Vector(const std::array<double, 3>& values)
{
  return "[" + Number(values[0]) + "," + Number(values[1]) + "," + Number(values[2]) + "]";
}
}  // namespace

AerialDisturbance::AerialDisturbance(
    const mjModel* model, const param::AerialDisturbanceConfig& config)
    : config_(config)
{
  if (!model)
  {
    throw std::runtime_error("aerial_disturbance requires a loaded MuJoCo model");
  }
  if (!config_.enabled)
  {
    throw std::runtime_error("aerial_disturbance is disabled; do not construct it");
  }
  param::validate_aerial_disturbance_config(config_);
  body_id_ = mj_name2id(model, mjOBJ_BODY, config_.body.c_str());
  if (body_id_ <= 0)
  {
    throw std::runtime_error("aerial_disturbance.body '" + config_.body + "' is not a body of the model");
  }
  robot_root_ = model->body_rootid[body_id_];
  body_frame_ = config_.frame == "body";
  timestep_s_ = model->opt.timestep;
  if (!std::isfinite(timestep_s_) || timestep_s_ <= 0.0)
  {
    throw std::runtime_error("aerial_disturbance requires a positive model timestep");
  }
  steps_planned_ = std::max(1, static_cast<int>(std::lround(config_.duration_s / timestep_s_)));
  airborne_steps_required_ =
      static_cast<int>(std::ceil(config_.airborne_delay_s / timestep_s_ - 1.0e-9));
  // Constant torque whose time integral over the window is exactly the requested impulse.
  for (int i = 0; i < 3; ++i)
  {
    torque_frame_nm_[i] = config_.angular_impulse_nms[i] / (steps_planned_ * timestep_s_);
  }
}

void AerialDisturbance::ClearTorque(mjData* data) const
{
  mju_zero3(data->xfrc_applied + 6 * body_id_ + 3);
}

void AerialDisturbance::Reset(mjData* data, std::uint64_t episode_id)
{
  ClearTorque(data);
  phase_ = Phase::kArmed;
  airborne_steps_ = 0;
  record_ = Record{};
  record_.episode_id = episode_id;
}

void AerialDisturbance::Disarm(mjData* data)
{
  ClearTorque(data);
  phase_ = Phase::kDisarmed;
  airborne_steps_ = 0;
}

double AerialDisturbance::RobotEnvironmentForce(const mjModel* model, const mjData* data) const
{
  const auto is_robot = [this, model](int geom) {
    return geom >= 0 && model->body_rootid[model->geom_bodyid[geom]] == robot_root_;
  };
  double total = 0.0;
  for (int i = 0; i < data->ncon; ++i)
  {
    const mjContact& contact = data->contact[i];
    // A flex has geom id -1, so it counts as environment.
    if (contact.efc_address < 0 || is_robot(contact.geom[0]) == is_robot(contact.geom[1]))
    {
      continue;
    }
    mjtNum wrench[6];
    mj_contactForce(model, data, i, wrench);
    total += std::max<mjtNum>(0.0, wrench[0]);
  }
  return total;
}

void AerialDisturbance::ApplyStep(const mjModel* model, mjData* data)
{
  mjtNum torque_world[3];
  if (body_frame_)
  {
    // xmat is the orientation the last step started from: one timestep behind qpos.
    mju_mulMatVec3(torque_world, data->xmat + 9 * body_id_, torque_frame_nm_.data());
  }
  else
  {
    mju_copy3(torque_world, torque_frame_nm_.data());
  }
  mju_copy3(data->xfrc_applied + 6 * body_id_ + 3, torque_world);
  const double dt = model->opt.timestep;
  for (int i = 0; i < 3; ++i)
  {
    record_.delivered_frame_nms[i] += torque_frame_nm_[i] * dt;
    record_.delivered_world_nms[i] += torque_world[i] * dt;
  }
  ++record_.steps_applied;
}

AerialDisturbance::Transition AerialDisturbance::BeforeStep(
    const mjModel* model, mjData* data, bool episode_running)
{
  if (phase_ == Phase::kDisarmed || phase_ == Phase::kDone)
  {
    return Transition::kNone;
  }

  const bool contact =
      RobotEnvironmentForce(model, data) > config_.contact_force_threshold_n;
  if (phase_ == Phase::kActive)
  {
    if (contact || record_.steps_applied >= steps_planned_)
    {
      ClearTorque(data);
      record_.aborted_on_contact = record_.steps_applied < steps_planned_;
      record_.finished = true;
      record_.end_time_s = data->time;
      phase_ = Phase::kDone;
      return Transition::kFinished;
    }
    ApplyStep(model, data);
    return Transition::kNone;
  }

  airborne_steps_ = contact ? 0 : airborne_steps_ + 1;
  if (!episode_running || airborne_steps_ < airborne_steps_required_)
  {
    return Transition::kNone;
  }
  mjtNum velocity[6];
  mj_objectVelocity(model, data, mjOBJ_BODY, body_id_, velocity, 0);
  const double spin_rate = mju_norm3(velocity);
  if (spin_rate < config_.min_spin_rate_rad_s)
  {
    return Transition::kNone;
  }
  phase_ = Phase::kActive;
  record_.triggered = true;
  record_.trigger_time_s = data->time;
  record_.airborne_s = airborne_steps_ * model->opt.timestep;
  record_.spin_rate_rad_s = spin_rate;
  ApplyStep(model, data);
  return Transition::kStarted;
}

std::string AerialDisturbance::ConfigJson() const
{
  return "{\"event\":\"config\",\"enabled\":true,\"label\":\"" + config_.label +
         "\",\"body\":\"" + config_.body + "\",\"frame\":\"" + config_.frame +
         "\",\"angular_impulse_nms\":" + Vector(config_.angular_impulse_nms) +
         ",\"duration_s\":" + Number(config_.duration_s) +
         ",\"airborne_delay_s\":" + Number(config_.airborne_delay_s) +
         ",\"min_spin_rate_rad_s\":" + Number(config_.min_spin_rate_rad_s) +
         ",\"contact_force_threshold_n\":" + Number(config_.contact_force_threshold_n) +
         ",\"timestep_s\":" + Number(timestep_s_) +
         ",\"steps\":" + std::to_string(steps_planned_) +
         ",\"airborne_steps_required\":" + std::to_string(airborne_steps_required_) +
         ",\"torque_nm\":" + Vector(torque_frame_nm_) + "}";
}

std::string AerialDisturbance::StartJson() const
{
  return "{\"event\":\"start\",\"episode_id\":" + std::to_string(record_.episode_id) +
         ",\"t_s\":" + Number(record_.trigger_time_s) +
         ",\"airborne_s\":" + Number(record_.airborne_s) +
         ",\"spin_rate_rad_s\":" + Number(record_.spin_rate_rad_s) +
         ",\"steps\":" + std::to_string(steps_planned_) +
         ",\"torque_nm\":" + Vector(torque_frame_nm_) + "}";
}

std::string AerialDisturbance::EndJson() const
{
  return "{\"event\":\"end\",\"episode_id\":" + std::to_string(record_.episode_id) +
         ",\"t_s\":" + Number(record_.end_time_s) +
         ",\"steps_applied\":" + std::to_string(record_.steps_applied) +
         ",\"steps\":" + std::to_string(steps_planned_) +
         ",\"aborted_on_contact\":" + (record_.aborted_on_contact ? "true" : "false") +
         ",\"delivered_frame_nms\":" + Vector(record_.delivered_frame_nms) +
         ",\"delivered_world_nms\":" + Vector(record_.delivered_world_nms) + "}";
}
