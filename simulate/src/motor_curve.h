#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "param.h"

enum class MotorCurveMode
{
  kDcMotor,
  kMotoringOnly,
  kDriveBrake,
};

enum class BusLimitAction
{
  kTrip,
  kClamp,
};

struct BusTelemetry
{
  bool valid = false;
  double voltage_v = 0.0;
  double pre_trip_voltage_v = 0.0;
  double board_current_a = 0.0;      // >= 0 mainboard hall estimate (/lowstate.power_a)
  double total_current_a = 0.0;      // signed BMS current (+discharge, -charge)
  double raw_current_a = 0.0;        // pre-clamp/pre-trip instantaneous total current
  double total_power_w = 0.0;        // post-action signed bus power
  double alpha_mot = 1.0;
  bool clamped = false;
  bool tripped = false;
  std::string trip_reason;           // "", "discharge_overcurrent", "discharge_instant_overcurrent", "regen_overvoltage", "regen_sustained_current"
  double overcurrent_duration_s = 0.0;
  int regen_overcurrent_substeps = 0;
  std::array<double, 12> motor_bus_current_a{};
  double max_motor_bus_current_a = 0.0;
  int motor_over10_substeps = 0;
  double step_max_limit_penetration_rad = 0.0;
  double max_limit_penetration_rad = 0.0;
  bool has_limit_clearance = false;
  double step_min_limit_clearance_rad = 0.0;
  double min_limit_clearance_rad = 0.0;
  std::uint64_t limit_violation_steps = 0;
  std::uint64_t total_eval_steps = 0;
  double limit_violation_rate = 0.0;
};

struct MotorActuatorSpec
{
  int actuator_id = -1;
  int dof_adr = -1;
  double gear = 1.0;
  double effort_limit = 0.0;
  double saturation_effort = 0.0;
  double velocity_limit = 0.0;
  double kt = 0.0;
  int qpos_adr = -1;
  bool jnt_limited = false;
  double jnt_range_lo = 0.0;
  double jnt_range_hi = 0.0;
  // kDriveBrake only: effort_limit holds the driving torque, and a loss coefficient replaces kt.
  double brake_limit = 0.0;
  double full_torque_speed = 0.0;
  double no_load_speed = 0.0;
  double loss_coefficient = -1.0;
};

// The factor on the commanded kd of every actuator (see param::DampingScale); 1 where the motor curve is
// switched off or has none.
std::vector<param::DampingScale> DampingScales(const mjModel* model, const param::MotorCurveConfig& config);

// Enforces physical DC-motor torque-speed (T-omega) limits and whole-robot DC-bus
// current limits at every physics step using instantaneous joint velocities
// (data->qvel) right before mj_step / mj_forward.
class MotorCurveLimiter
{
public:
  MotorCurveLimiter() = default;

  static MotorCurveLimiter FromModel(mjModel* model, const param::MotorCurveConfig& config);
  static MotorCurveMode ParseMode(const std::string& mode);
  static BusLimitAction ParseBusAction(const std::string& action);
  static double ClipTorque(
      double tau_cmd, double dq, const MotorActuatorSpec& spec, MotorCurveMode mode);
  // Joint-side torque after the positive-work transmission efficiency (see param::MotorCurveConfig).
  static double ApplyMechEfficiency(double tau_motor, double dq, double eta_mech, double eta_vel_scale);
  double eta_mech() const { return eta_mech_; }
  double eta_vel_scale() const { return eta_vel_scale_; }

  bool enabled() const { return enabled_; }
  bool override_xml_ctrlrange() const { return override_xml_ctrlrange_; }
  MotorCurveMode mode() const { return mode_; }
  double nominal_voltage_v() const { return nominal_voltage_v_; }
  double bus_voltage_v() const { return bus_voltage_v_; }
  const std::vector<MotorActuatorSpec>& specs() const { return specs_; }

  bool bus_limit_enabled() const { return bus_limit_.enabled; }
  BusLimitAction bus_action() const { return bus_action_; }
  const param::BusLimitConfig& bus_limit_config() const { return bus_limit_; }
  bool bus_tripped() const { return bus_tripped_; }
  const BusTelemetry& last_telemetry() const { return last_telemetry_; }

  void Reset();
  // Returns true only on the rising edge where bus over-current trips the limiter.
  // Pass dt_s = m->opt.timestep before mj_step, or dt_s = 0.0 during paused mj_forward.
  // Set allow_trip = false during automated ResetEpisode->StartEpisode settling so
  // ResetEpisode joint teleportation does not false-trip before an episode begins.
  bool Apply(mjData* data, double dt_s = 0.0, bool allow_trip = true);

private:
  bool enabled_ = false;
  bool override_xml_ctrlrange_ = false;
  MotorCurveMode mode_ = MotorCurveMode::kDcMotor;
  double nominal_voltage_v_ = 28.8;
  double bus_voltage_v_ = 28.8;
  double eta_mech_ = 1.0;
  double eta_vel_scale_ = 0.5;
  std::vector<MotorActuatorSpec> specs_;
  bool has_kt_ = false;

  param::BusLimitConfig bus_limit_;
  BusLimitAction bus_action_ = BusLimitAction::kTrip;
  bool bus_tripped_ = false;
  std::string trip_reason_;
  double pre_trip_voltage_v_ = 0.0;
  double overcurrent_duration_s_ = 0.0;
  int regen_overcurrent_substeps_ = 0;
  int motor_over10_substeps_ = 0;
  double max_limit_penetration_rad_ = 0.0;
  bool has_limit_clearance_ = false;
  double min_limit_clearance_rad_ = std::numeric_limits<double>::infinity();
  std::uint64_t limit_violation_steps_ = 0;
  std::uint64_t total_eval_steps_ = 0;
  double last_step_time_s_ = -1.0;
  BusTelemetry last_telemetry_{};

  std::vector<double> tau_cmd_buf_;
  std::vector<double> tau_buf_;
  std::vector<double> dq_buf_;
  std::vector<double> p_mech_buf_;
  std::vector<double> p_drive_buf_;
  std::vector<double> p_regen_buf_;
  std::vector<double> p_cu_buf_;
  std::vector<double> p_joint_buf_;
};
