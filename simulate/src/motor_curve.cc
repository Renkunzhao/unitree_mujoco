#include "motor_curve.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace
{
std::string ToLowerAscii(std::string text)
{
  for (char& ch : text)
  {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return text;
}

bool ContainsToken(const std::string& haystack, const char* needle)
{
  return haystack.find(needle) != std::string::npos;
}

const param::MotorGroupCurveConfig& ResolveGroupConfig(
    const mjModel* model, int actuator_id, int joint_id, const param::MotorCurveConfig& config)
{
  const char* raw_act_name = mj_id2name(model, mjOBJ_ACTUATOR, actuator_id);
  const char* raw_jnt_name = mj_id2name(model, mjOBJ_JOINT, joint_id);
  const std::string act_name = raw_act_name ? ToLowerAscii(raw_act_name) : "";
  const std::string jnt_name = raw_jnt_name ? ToLowerAscii(raw_jnt_name) : "";

  if (ContainsToken(act_name, "calf") || ContainsToken(act_name, "knee") ||
      ContainsToken(jnt_name, "calf") || ContainsToken(jnt_name, "knee"))
  {
    return config.calf;
  }
  if (ContainsToken(act_name, "hip") || ContainsToken(act_name, "thigh") ||
      ContainsToken(jnt_name, "hip") || ContainsToken(jnt_name, "thigh"))
  {
    return config.hip_thigh;
  }

  throw std::runtime_error(
      "motor_curve cannot classify actuator[" + std::to_string(actuator_id) + "] ('" +
      act_name + "', joint '" + jnt_name + "') into hip_thigh or calf");
}

const param::MotorJointCurveConfig& ResolveJointConfig(
    const mjModel* model, int joint_id, const param::MotorCurveConfig& config)
{
  const char* name = mj_id2name(model, mjOBJ_JOINT, joint_id);
  const auto it = config.joints.find(name ? name : "");
  if (it == config.joints.end())
  {
    throw std::runtime_error(std::string("motor_curve.joints has no entry for ") + (name ? name : "?"));
  }
  return it->second;
}

std::pair<double, double> ComputeBusVoltageAndCurrent(
    double p_net_w, double v_oc_v, double r_batt_ohm)
{
  if (r_batt_ohm <= 0.0)
  {
    const double v_eff = std::max(1.0, v_oc_v);
    return {v_eff, p_net_w / v_eff};
  }
  const double disc = v_oc_v * v_oc_v - 4.0 * r_batt_ohm * p_net_w;
  if (disc >= 0.0)
  {
    const double i_total = (v_oc_v - std::sqrt(disc)) / (2.0 * r_batt_ohm);
    const double v_eff = std::max(1.0, v_oc_v - r_batt_ohm * i_total);
    return {v_eff, i_total};
  }
  const double v_eff = std::max(1.0, 0.5 * v_oc_v);
  return {v_eff, p_net_w / v_eff};
}

void ZeroAllActuatorControls(mjData* data, const std::vector<MotorActuatorSpec>& specs)
{
  for (const auto& spec : specs)
  {
    data->ctrl[spec.actuator_id] = 0.0;
  }
}
}  // namespace

MotorCurveMode MotorCurveLimiter::ParseMode(const std::string& mode)
{
  if (mode == "dc_motor")
  {
    return MotorCurveMode::kDcMotor;
  }
  if (mode == "motoring_only")
  {
    return MotorCurveMode::kMotoringOnly;
  }
  if (mode == "drive_brake")
  {
    return MotorCurveMode::kDriveBrake;
  }
  throw std::runtime_error("unsupported motor_curve.mode: " + mode);
}

BusLimitAction MotorCurveLimiter::ParseBusAction(const std::string& action)
{
  if (action == "trip")
  {
    return BusLimitAction::kTrip;
  }
  if (action == "clamp")
  {
    return BusLimitAction::kClamp;
  }
  throw std::runtime_error("unsupported motor_curve.bus_limit.action: " + action);
}

std::vector<param::DampingScale> DampingScales(const mjModel* model, const param::MotorCurveConfig& config)
{
  std::vector<param::DampingScale> scales(static_cast<std::size_t>(model->nu));
  if (config.enabled && config.mode == "drive_brake")
  {
    for (int i = 0; i < model->nu; ++i)
    {
      scales[i] = ResolveJointConfig(model, model->actuator_trnid[2 * i], config).damping_scale;
    }
  }
  return scales;
}

MotorCurveLimiter MotorCurveLimiter::FromModel(
    mjModel* model, const param::MotorCurveConfig& config)
{
  MotorCurveLimiter limiter;
  limiter.nominal_voltage_v_ = config.nominal_voltage_v;
  limiter.bus_voltage_v_ = config.bus_voltage_v;
  limiter.eta_mech_ = config.eta_mech;
  limiter.eta_vel_scale_ = config.eta_vel_scale;
  limiter.override_xml_ctrlrange_ = config.override_xml_ctrlrange;
  limiter.mode_ = ParseMode(config.mode);
  limiter.bus_limit_ = config.bus_limit;
  limiter.bus_action_ = ParseBusAction(config.bus_limit.action);

  if (!config.enabled)
  {
    return limiter;
  }
  if (!model)
  {
    throw std::runtime_error("MotorCurveLimiter::FromModel requires a non-null mjModel");
  }
  if (!std::isfinite(config.nominal_voltage_v) || config.nominal_voltage_v <= 0.0 ||
      !std::isfinite(config.bus_voltage_v) || config.bus_voltage_v <= 0.0)
  {
    throw std::runtime_error("motor_curve voltages must be finite and positive");
  }
  param::validate_motor_curve_config(config);

  const double v_scale = config.bus_voltage_v / config.nominal_voltage_v;
  limiter.specs_.reserve(static_cast<std::size_t>(model->nu));
  bool all_kt_positive = model->nu > 0;

  for (int i = 0; i < model->nu; ++i)
  {
    if (model->actuator_trntype[i] != mjTRN_JOINT)
    {
      throw std::runtime_error(
          "motor_curve requires joint actuators; actuator[" + std::to_string(i) + "] is not mjTRN_JOINT");
    }
    const int joint_id = model->actuator_trnid[2 * i];
    if (joint_id < 0 || joint_id >= model->njnt || model->jnt_type[joint_id] != mjJNT_HINGE)
    {
      throw std::runtime_error(
          "motor_curve requires hinge joint actuators for actuator[" + std::to_string(i) + "]");
    }
    const int dof_adr = model->jnt_dofadr[joint_id];
    const int qpos_adr = model->jnt_qposadr[joint_id];
    const double gear = model->actuator_gear[6 * i];
    if (!std::isfinite(gear) || gear <= 0.0)
    {
      throw std::runtime_error(
          "motor_curve requires positive gear ratio for actuator[" + std::to_string(i) + "]");
    }

    const bool drive_brake = limiter.mode_ == MotorCurveMode::kDriveBrake;
    const param::MotorJointCurveConfig joint =
        drive_brake ? ResolveJointConfig(model, joint_id, config) : param::MotorJointCurveConfig{};
    const param::MotorGroupCurveConfig group =
        drive_brake ? param::MotorGroupCurveConfig{} : ResolveGroupConfig(model, i, joint_id, config);
    double effort_limit = drive_brake ? std::max(joint.drive_torque, joint.brake_torque) : group.effort_limit;
    if (config.override_xml_ctrlrange)
    {
      const double ctrl_limit = effort_limit / gear;
      if (model->actuator_ctrllimited[i])
      {
        model->actuator_ctrlrange[2 * i] = -ctrl_limit;
        model->actuator_ctrlrange[2 * i + 1] = ctrl_limit;
      }
      if (model->actuator_forcelimited[i])
      {
        model->actuator_forcerange[2 * i] = -effort_limit;
        model->actuator_forcerange[2 * i + 1] = effort_limit;
      }
    }
    else if (model->actuator_ctrllimited[i])
    {
      const double lo = model->actuator_ctrlrange[2 * i];
      const double hi = model->actuator_ctrlrange[2 * i + 1];
      const double xml_effort_limit = std::min(std::abs(lo), std::abs(hi)) * gear;
      effort_limit = std::min(effort_limit, xml_effort_limit);
    }

    MotorActuatorSpec spec;
    spec.actuator_id = i;
    spec.dof_adr = dof_adr;
    spec.qpos_adr = qpos_adr;
    spec.jnt_limited = (model->jnt_limited[joint_id] != 0);
    spec.jnt_range_lo = model->jnt_range[2 * joint_id];
    spec.jnt_range_hi = model->jnt_range[2 * joint_id + 1];
    spec.gear = gear;
    spec.effort_limit = effort_limit;
    spec.saturation_effort = group.saturation_effort * v_scale;
    spec.velocity_limit = group.velocity_limit * v_scale;
    spec.kt = group.kt;
    if (drive_brake)
    {
      spec.effort_limit = std::min(joint.drive_torque, effort_limit);
      spec.brake_limit = std::min(joint.brake_torque, effort_limit);
      spec.full_torque_speed = joint.full_torque_speed;
      spec.no_load_speed = joint.no_load_speed;
      spec.loss_coefficient = joint.loss_coefficient;
    }
    else if (!(spec.kt > 0.0))
    {
      all_kt_positive = false;
    }
    limiter.specs_.push_back(spec);
  }

  const std::size_t n = limiter.specs_.size();
  limiter.has_kt_ = all_kt_positive;
  limiter.tau_cmd_buf_.assign(n, 0.0);
  limiter.tau_buf_.assign(n, 0.0);
  limiter.dq_buf_.assign(n, 0.0);
  limiter.p_mech_buf_.assign(n, 0.0);
  limiter.p_drive_buf_.assign(n, 0.0);
  limiter.p_regen_buf_.assign(n, 0.0);
  limiter.p_cu_buf_.assign(n, 0.0);
  limiter.p_joint_buf_.assign(n, 0.0);
  limiter.enabled_ = true;
  limiter.Reset();
  return limiter;
}

double MotorCurveLimiter::ClipTorque(
    double tau_cmd, double dq, const MotorActuatorSpec& spec, MotorCurveMode mode)
{
  if (mode == MotorCurveMode::kDcMotor)
  {
    const double w_sat = spec.velocity_limit * (1.0 + spec.effort_limit / spec.saturation_effort);
    const double v_c = std::clamp(dq, -w_sat, w_sat);
    const double tau_max =
        std::min(spec.effort_limit, spec.saturation_effort * (1.0 - v_c / spec.velocity_limit));
    const double tau_min =
        std::max(-spec.effort_limit, spec.saturation_effort * (-1.0 - v_c / spec.velocity_limit));
    return std::clamp(tau_cmd, tau_min, tau_max);
  }

  if (mode == MotorCurveMode::kDriveBrake)
  {
    if (tau_cmd * dq <= 0.0)
    {
      return std::clamp(tau_cmd, -spec.brake_limit, spec.brake_limit);
    }
    const double fade =
        (spec.no_load_speed - std::abs(dq)) / (spec.no_load_speed - spec.full_torque_speed);
    const double limit = spec.effort_limit * std::clamp(fade, 0.0, 1.0);
    return std::clamp(tau_cmd, -limit, limit);
  }

  const double foc_cap = std::min(
      spec.effort_limit,
      std::max(0.0, spec.saturation_effort * (1.0 - std::abs(dq) / spec.velocity_limit)));
  const double tau_max = (dq >= 0.0) ? foc_cap : spec.effort_limit;
  const double tau_min = (dq <= 0.0) ? -foc_cap : -spec.effort_limit;
  return std::clamp(tau_cmd, tau_min, tau_max);
}

double MotorCurveLimiter::ApplyMechEfficiency(
    double tau_motor, double dq, double eta_mech, double eta_vel_scale)
{
  if (eta_mech >= 1.0)
  {
    return tau_motor;
  }
  const double sign = (tau_motor > 0.0) ? 1.0 : ((tau_motor < 0.0) ? -1.0 : 0.0);
  const double gate = std::max(0.0, std::tanh(sign * dq / eta_vel_scale));
  return tau_motor * (1.0 + (eta_mech - 1.0) * gate);
}

void MotorCurveLimiter::Reset()
{
  bus_tripped_ = false;
  trip_reason_.clear();
  pre_trip_voltage_v_ = 0.0;
  overcurrent_duration_s_ = 0.0;
  regen_overcurrent_substeps_ = 0;
  motor_over10_substeps_ = 0;
  max_limit_penetration_rad_ = 0.0;
  has_limit_clearance_ = false;
  min_limit_clearance_rad_ = std::numeric_limits<double>::infinity();
  limit_violation_steps_ = 0;
  total_eval_steps_ = 0;
  last_step_time_s_ = -1.0;
  last_telemetry_ = BusTelemetry{};
  if (enabled_ && has_kt_)
  {
    const auto [v_eff, i_total] = ComputeBusVoltageAndCurrent(
        bus_limit_.idle_power_w, bus_voltage_v_, bus_limit_.battery_internal_resistance_ohm);
    last_telemetry_.valid = true;
    last_telemetry_.voltage_v = v_eff;
    last_telemetry_.pre_trip_voltage_v = v_eff;
    last_telemetry_.board_current_a =
        std::max(0.0, bus_limit_.board_idle_power_w / std::max(1.0, v_eff));
    last_telemetry_.total_current_a = i_total;
    last_telemetry_.raw_current_a = i_total;
    last_telemetry_.total_power_w = bus_limit_.idle_power_w;
    last_telemetry_.alpha_mot = 1.0;
  }
}

bool MotorCurveLimiter::Apply(mjData* data, double dt_s, bool allow_trip)
{
  if (!enabled_ || !data)
  {
    return false;
  }

  if (last_step_time_s_ >= 0.0 && data->time + 1.0e-12 < last_step_time_s_)
  {
    Reset();
  }
  if (dt_s > 0.0)
  {
    last_step_time_s_ = data->time;
  }

  double step_max_limit_pen = 0.0;
  double step_min_limit_clr = std::numeric_limits<double>::infinity();
  bool step_has_limit_clr = false;
  for (const auto& spec : specs_)
  {
    if (spec.jnt_limited && spec.qpos_adr >= 0)
    {
      const double q = data->qpos[spec.qpos_adr];
      const double clr = std::min(q - spec.jnt_range_lo, spec.jnt_range_hi - q);
      const double pen = std::max(0.0, -clr);
      step_has_limit_clr = true;
      step_min_limit_clr = std::min(step_min_limit_clr, clr);
      step_max_limit_pen = std::max(step_max_limit_pen, pen);
    }
  }
  if (dt_s > 0.0 && allow_trip)
  {
    ++total_eval_steps_;
    if (step_max_limit_pen > 1.0e-6)
    {
      ++limit_violation_steps_;
    }
    max_limit_penetration_rad_ = std::max(max_limit_penetration_rad_, step_max_limit_pen);
    if (step_has_limit_clr)
    {
      has_limit_clearance_ = true;
      min_limit_clearance_rad_ = std::min(min_limit_clearance_rad_, step_min_limit_clr);
    }
  }
  const double limit_violation_rate =
      (total_eval_steps_ > 0)
          ? (static_cast<double>(limit_violation_steps_) / static_cast<double>(total_eval_steps_))
          : 0.0;
  const bool out_has_limit_clr = has_limit_clearance_ || step_has_limit_clr;
  const double out_step_min_clr = step_has_limit_clr ? step_min_limit_clr : 0.0;
  const double out_min_clr = has_limit_clearance_ ? min_limit_clearance_rad_ : out_step_min_clr;

  if (bus_limit_.enabled && bus_tripped_)
  {
    ZeroAllActuatorControls(data, specs_);
    BusTelemetry tripped;
    tripped.valid = has_kt_;
    tripped.alpha_mot = 0.0;
    tripped.tripped = true;
    tripped.trip_reason = trip_reason_;
    tripped.pre_trip_voltage_v = pre_trip_voltage_v_;
    tripped.overcurrent_duration_s = overcurrent_duration_s_;
    tripped.regen_overcurrent_substeps = regen_overcurrent_substeps_;
    tripped.motor_over10_substeps = motor_over10_substeps_;
    tripped.step_max_limit_penetration_rad = step_max_limit_pen;
    tripped.max_limit_penetration_rad = max_limit_penetration_rad_;
    tripped.has_limit_clearance = out_has_limit_clr;
    tripped.step_min_limit_clearance_rad = out_step_min_clr;
    tripped.min_limit_clearance_rad = out_min_clr;
    tripped.limit_violation_steps = limit_violation_steps_;
    tripped.total_eval_steps = total_eval_steps_;
    tripped.limit_violation_rate = limit_violation_rate;
    last_telemetry_ = tripped;
    return false;
  }

  const std::size_t n = specs_.size();
  for (std::size_t i = 0; i < n; ++i)
  {
    const auto& spec = specs_[i];
    dq_buf_[i] = data->qvel[spec.dof_adr];
    tau_cmd_buf_[i] = data->ctrl[spec.actuator_id] * spec.gear;
  }

  auto compute_motor_powers = [&]() -> double {
    double p_motors = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
      const double tau = tau_buf_[i];
      const double dq = dq_buf_[i];
      const double p_mech = tau * dq;
      double p_cu = specs_[i].loss_coefficient * tau * tau;
      if (specs_[i].loss_coefficient < 0.0)
      {
        const double i_phase_proxy = tau / specs_[i].kt;
        p_cu = bus_limit_.motor_r_eq_ohm * i_phase_proxy * i_phase_proxy;
      }
      const double p_drive = std::max(p_mech, 0.0) / bus_limit_.drive_efficiency;
      const double p_regen = std::min(p_mech, 0.0) * bus_limit_.regen_efficiency;
      const double p_joint = p_drive + p_regen + p_cu;
      p_mech_buf_[i] = p_mech;
      p_drive_buf_[i] = p_drive;
      p_regen_buf_[i] = p_regen;
      p_cu_buf_[i] = p_cu;
      p_joint_buf_[i] = p_joint;
      p_motors += p_joint;
    }
    return p_motors;
  };

  double p_motors = 0.0;
  double p_net = bus_limit_.idle_power_w;
  auto eval_at_voltage = [&](double v_term) {
    const double v_scale = std::max(1.0, v_term) / bus_voltage_v_;
    for (std::size_t i = 0; i < n; ++i)
    {
      MotorActuatorSpec v_spec = specs_[i];
      v_spec.saturation_effort *= v_scale;
      v_spec.velocity_limit *= v_scale;
      tau_buf_[i] = ClipTorque(tau_cmd_buf_[i], dq_buf_[i], v_spec, mode_);
    }
    if (has_kt_)
    {
      p_motors = compute_motor_powers();
      p_net = bus_limit_.idle_power_w + p_motors;
    }
  };

  const double r_batt = bus_limit_.battery_internal_resistance_ohm;
  double v_cur = bus_voltage_v_;
  eval_at_voltage(v_cur);

  if (!has_kt_)
  {
    for (std::size_t i = 0; i < n; ++i)
    {
      data->ctrl[specs_[i].actuator_id] =
          ApplyMechEfficiency(tau_buf_[i], dq_buf_[i], eta_mech_, eta_vel_scale_) / specs_[i].gear;
    }
    last_telemetry_ = BusTelemetry{};
    return false;
  }

  auto [v_eff, i_total] = ComputeBusVoltageAndCurrent(p_net, bus_voltage_v_, r_batt);
  if (r_batt > 0.0 && std::abs(v_eff - v_cur) > 1.0e-9)
  {
    bool converged = false;
    for (int iter = 0; iter < 8; ++iter)
    {
      v_cur = v_eff;
      eval_at_voltage(v_cur);
      std::tie(v_eff, i_total) = ComputeBusVoltageAndCurrent(p_net, bus_voltage_v_, r_batt);
      if (std::abs(v_eff - v_cur) <= 1.0e-9)
      {
        converged = true;
        break;
      }
    }
    if (!converged && std::abs(v_eff - v_cur) > 1.0e-7)
    {
      auto eval_g = [&](double v_test) -> std::pair<double, double> {
        eval_at_voltage(v_test);
        return ComputeBusVoltageAndCurrent(p_net, bus_voltage_v_, r_batt);
      };
      double v_lo = 1.0;
      double v_hi = std::max(bus_voltage_v_, v_eff);
      for (int expand = 0; expand < 16; ++expand)
      {
        const auto [g_hi, i_hi] = eval_g(v_hi);
        if (g_hi <= v_hi)
        {
          break;
        }
        v_hi *= 2.0;
      }
      double v_best = 0.5 * (v_lo + v_hi);
      for (int step = 0; step < 48; ++step)
      {
        v_best = 0.5 * (v_lo + v_hi);
        const auto [g_mid, i_mid] = eval_g(v_best);
        v_eff = g_mid;
        i_total = i_mid;
        if (std::abs(g_mid - v_best) <= 1.0e-9)
        {
          break;
        }
        if (g_mid > v_best)
        {
          v_lo = v_best;
        }
        else
        {
          v_hi = v_best;
        }
      }
      eval_at_voltage(v_best);
      std::tie(v_eff, i_total) = ComputeBusVoltageAndCurrent(p_net, bus_voltage_v_, r_batt);
    }
  }

  for (std::size_t i = 0; i < n; ++i)
  {
    data->ctrl[specs_[i].actuator_id] =
          ApplyMechEfficiency(tau_buf_[i], dq_buf_[i], eta_mech_, eta_vel_scale_) / specs_[i].gear;
  }

  const double raw_current_a = i_total;
  double alpha_mot = 1.0;
  bool clamped = false;

  auto populate_motor_telemetry = [&](BusTelemetry& out, double v_term) {
    const double inv_v = 1.0 / std::max(1.0, v_term);
    double max_abs_i = 0.0;
    const std::size_t m_count = std::min<std::size_t>(n, out.motor_bus_current_a.size());
    for (std::size_t i = 0; i < m_count; ++i)
    {
      const double i_mot = p_joint_buf_[i] * inv_v;
      out.motor_bus_current_a[i] = i_mot;
      max_abs_i = std::max(max_abs_i, std::abs(i_mot));
    }
    out.max_motor_bus_current_a = max_abs_i;
    out.motor_over10_substeps = motor_over10_substeps_;
    out.step_max_limit_penetration_rad = step_max_limit_pen;
    out.max_limit_penetration_rad = max_limit_penetration_rad_;
    out.has_limit_clearance = out_has_limit_clr;
    out.step_min_limit_clearance_rad = out_step_min_clr;
    out.min_limit_clearance_rad = out_min_clr;
    out.limit_violation_steps = limit_violation_steps_;
    out.total_eval_steps = total_eval_steps_;
    out.limit_violation_rate = limit_violation_rate;
  };

  if (dt_s > 0.0 && allow_trip)
  {
    const double inv_v = 1.0 / std::max(1.0, v_eff);
    const std::size_t m_count = std::min<std::size_t>(n, 12);
    for (std::size_t i = 0; i < m_count; ++i)
    {
      if (std::abs(p_joint_buf_[i] * inv_v) > 10.0)
      {
        ++motor_over10_substeps_;
        break;
      }
    }
  }

  if (bus_limit_.enabled)
  {
    if (bus_action_ == BusLimitAction::kTrip)
    {
      if (dt_s > 0.0)
      {
        if (!allow_trip)
        {
          overcurrent_duration_s_ = 0.0;
          regen_overcurrent_substeps_ = 0;
        }
        else
        {
          bool trip_now = false;
          std::string reason;
          if (bus_limit_.instant_max_current_a > 0.0 &&
              raw_current_a > bus_limit_.instant_max_current_a)
          {
            trip_now = true;
            reason = "discharge_instant_overcurrent";
          }
          if (raw_current_a > bus_limit_.max_current_a)
          {
            overcurrent_duration_s_ += dt_s;
            if (!trip_now &&
                (bus_limit_.trip_duration_s <= 0.0 ||
                 overcurrent_duration_s_ + 1.0e-12 >= bus_limit_.trip_duration_s))
            {
              trip_now = true;
              reason = "discharge_overcurrent";
            }
          }
          else
          {
            overcurrent_duration_s_ = 0.0;
          }

          if (!trip_now && v_eff > bus_limit_.max_voltage_v)
          {
            trip_now = true;
            reason = "regen_overvoltage";
          }

          if (raw_current_a < -bus_limit_.max_regen_current_a)
          {
            ++regen_overcurrent_substeps_;
            if (!trip_now && regen_overcurrent_substeps_ >= bus_limit_.regen_trip_substeps)
            {
              trip_now = true;
              reason = "regen_sustained_current";
            }
          }
          else
          {
            regen_overcurrent_substeps_ = 0;
          }

          if (trip_now)
          {
            bus_tripped_ = true;
            trip_reason_ = std::move(reason);
            pre_trip_voltage_v_ = v_eff;
            ZeroAllActuatorControls(data, specs_);
            BusTelemetry tripped;
            tripped.valid = true;
            tripped.voltage_v = 0.0;
            tripped.pre_trip_voltage_v = v_eff;
            tripped.raw_current_a = raw_current_a;
            tripped.alpha_mot = 0.0;
            tripped.tripped = true;
            tripped.trip_reason = trip_reason_;
            tripped.overcurrent_duration_s = overcurrent_duration_s_;
            tripped.regen_overcurrent_substeps = regen_overcurrent_substeps_;
            populate_motor_telemetry(tripped, v_eff);
            last_telemetry_ = std::move(tripped);
            return true;
          }
        }
      }
    }
    else
    {
      const double v_at_cap = std::max(
          1.0,
          bus_voltage_v_ - bus_limit_.battery_internal_resistance_ohm * bus_limit_.max_current_a);
      const double p_cap = bus_limit_.max_current_a * v_at_cap;
      if (p_net > p_cap)
      {
        if (r_batt > 0.0)
        {
          eval_at_voltage(v_at_cap);
          for (std::size_t i = 0; i < n; ++i)
          {
            data->ctrl[specs_[i].actuator_id] =
          ApplyMechEfficiency(tau_buf_[i], dq_buf_[i], eta_mech_, eta_vel_scale_) / specs_[i].gear;
          }
          std::tie(v_eff, i_total) = ComputeBusVoltageAndCurrent(p_net, bus_voltage_v_, r_batt);
        }
        if (p_net > p_cap)
        {
        double a_mot = 0.0;
        double b_mot = 0.0;
        double p_non_mot = bus_limit_.idle_power_w;
        for (std::size_t i = 0; i < n; ++i)
        {
          if (p_mech_buf_[i] > 0.0)
          {
            a_mot += p_cu_buf_[i];
            b_mot += p_drive_buf_[i];
          }
          else
          {
            p_non_mot += p_joint_buf_[i];
          }
        }

        const double rhs = std::max(0.0, p_cap - p_non_mot);
        const double disc = std::sqrt(std::max(0.0, b_mot * b_mot + 4.0 * a_mot * rhs));
        const double denom = std::max(1.0e-12, b_mot + disc);
        alpha_mot = std::clamp((2.0 * rhs) / denom, 0.0, 1.0);

        double alpha_hold = 1.0;
        if (p_non_mot > p_cap)
        {
          alpha_mot = 0.0;
          double a_hold = 0.0;
          double b_hold = 0.0;
          double p_neg = bus_limit_.idle_power_w;
          for (std::size_t i = 0; i < n; ++i)
          {
            const bool is_mot = p_mech_buf_[i] > 0.0;
            const bool is_hold_pos = (!is_mot) && (p_joint_buf_[i] > 0.0);
            if (is_hold_pos)
            {
              a_hold += p_cu_buf_[i];
              b_hold += p_regen_buf_[i];
            }
            else if (!is_mot)
            {
              p_neg += p_joint_buf_[i];
            }
          }
          if (a_hold > 1.0e-12)
          {
            const double rhs_h = std::max(0.0, p_cap - p_neg);
            const double disc_h = std::sqrt(std::max(0.0, b_hold * b_hold + 4.0 * a_hold * rhs_h));
            alpha_hold = std::clamp((-b_hold + disc_h) / (2.0 * a_hold), 0.0, 1.0);
          }
        }

        for (std::size_t i = 0; i < n; ++i)
        {
          const bool is_mot = p_mech_buf_[i] > 0.0;
          const bool is_hold_pos = (!is_mot) && (p_joint_buf_[i] > 0.0);
          const double scale = is_mot ? alpha_mot : (is_hold_pos ? alpha_hold : 1.0);
          tau_buf_[i] *= scale;
          data->ctrl[specs_[i].actuator_id] =
          ApplyMechEfficiency(tau_buf_[i], dq_buf_[i], eta_mech_, eta_vel_scale_) / specs_[i].gear;
        }

        p_motors = compute_motor_powers();
        p_net = bus_limit_.idle_power_w + p_motors;
        std::tie(v_eff, i_total) = ComputeBusVoltageAndCurrent(
            p_net, bus_voltage_v_, bus_limit_.battery_internal_resistance_ohm);
        clamped = true;
        }
      }
    }
  }

  BusTelemetry telemetry;
  telemetry.valid = true;
  telemetry.voltage_v = v_eff;
  telemetry.pre_trip_voltage_v = v_eff;
  telemetry.board_current_a =
      std::max(0.0, (bus_limit_.board_idle_power_w + p_motors) / std::max(1.0, v_eff));
  telemetry.total_current_a = i_total;
  telemetry.raw_current_a = raw_current_a;
  telemetry.total_power_w = p_net;
  telemetry.alpha_mot = alpha_mot;
  telemetry.clamped = clamped;
  telemetry.tripped = false;
  telemetry.overcurrent_duration_s = overcurrent_duration_s_;
  telemetry.regen_overcurrent_substeps = regen_overcurrent_substeps_;
  populate_motor_telemetry(telemetry, v_eff);
  last_telemetry_ = std::move(telemetry);
  return false;
}
