#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "motor_curve.h"
#include "param.h"

namespace
{
void CheckNear(double actual, double expected, double tol, const char* label)
{
  if (!std::isfinite(actual) || std::abs(actual - expected) > tol)
  {
    throw std::runtime_error(
        std::string(label) + ": expected " + std::to_string(expected) + ", got " +
        std::to_string(actual));
  }
}

void TestYamlLoading(const std::filesystem::path& config_path)
{
  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(config_path, std::nullopt, std::nullopt);
  if (param::config.depth_camera.enabled)
  {
    throw std::runtime_error("Expected go2.yaml depth_camera.enabled=false by default");
  }
  if (!param::config.motor_curve.enabled)
  {
    throw std::runtime_error("motor_curve must still load when depth_camera.enabled=false");
  }
  if (param::config.motor_curve.mode != "dc_motor")
  {
    throw std::runtime_error("Expected go2.yaml motor_curve.mode=dc_motor");
  }
  if (param::config.motor_curve.override_xml_ctrlrange)
  {
    throw std::runtime_error("Expected go2.yaml motor_curve.override_xml_ctrlrange=false by default");
  }
  CheckNear(param::config.motor_curve.nominal_voltage_v, 28.8, 1e-9, "nominal_voltage_v");
  CheckNear(param::config.motor_curve.bus_voltage_v, 28.8, 1e-9, "bus_voltage_v");
  CheckNear(param::config.motor_curve.hip_thigh.effort_limit, 23.70, 1e-9, "hip_thigh.effort");
  CheckNear(param::config.motor_curve.hip_thigh.saturation_effort, 66.33, 1e-9, "hip_thigh.stall");
  CheckNear(param::config.motor_curve.hip_thigh.velocity_limit, 34.64, 1e-9, "hip_thigh.w0");
  CheckNear(param::config.motor_curve.hip_thigh.kt, 0.63895, 1e-9, "hip_thigh.kt");
  CheckNear(param::config.motor_curve.calf.effort_limit, 45.43, 1e-9, "calf.effort");
  CheckNear(param::config.motor_curve.calf.saturation_effort, 127.15, 1e-9, "calf.stall");
  CheckNear(param::config.motor_curve.calf.velocity_limit, 18.07, 1e-9, "calf.w0");
  CheckNear(param::config.motor_curve.calf.kt, 1.2248, 1e-9, "calf.kt");

  const bool go2_bus_enabled = param::config.motor_curve.bus_limit.enabled;
  if (param::config.motor_curve.bus_limit.action != "trip")
  {
    throw std::runtime_error("Expected go2.yaml motor_curve.bus_limit.action=trip");
  }
  CheckNear(param::config.motor_curve.bus_limit.max_current_a, 85.0, 1e-9, "bus.max_current_a");
  CheckNear(param::config.motor_curve.bus_limit.trip_duration_s, 0.10, 1e-9, "bus.trip_duration_s");
  CheckNear(param::config.motor_curve.bus_limit.instant_max_current_a, 105.0, 1e-9,
            "bus.instant_max_current_a");
  CheckNear(param::config.motor_curve.bus_limit.max_voltage_v, 33.8, 1e-9, "bus.max_voltage_v");
  CheckNear(param::config.motor_curve.bus_limit.max_regen_current_a, 10.0, 1e-9,
            "bus.max_regen_current_a");
  if (param::config.motor_curve.bus_limit.regen_trip_substeps != 50)
  {
    throw std::runtime_error("Expected go2.yaml motor_curve.bus_limit.regen_trip_substeps=50");
  }
  CheckNear(param::config.motor_curve.bus_limit.idle_power_w, 45.0, 1e-9, "bus.idle_power_w");
  CheckNear(param::config.motor_curve.bus_limit.board_idle_power_w, 21.0, 1e-9, "bus.board_idle_power_w");
  CheckNear(param::config.motor_curve.bus_limit.motor_r_eq_ohm, 0.2290, 1e-9, "bus.motor_r_eq_ohm");
  CheckNear(param::config.motor_curve.bus_limit.drive_efficiency, 1.0, 1e-9, "bus.drive_efficiency");
  CheckNear(param::config.motor_curve.bus_limit.regen_efficiency, 1.0, 1e-9, "bus.regen_efficiency");
  CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.036, 1e-9, "bus.r_batt");

  // The standard Go2 eval overlay defaults to flat ground without boost and inherits the
  // bus_limit and battery sag of go2.yaml.
  const auto eval_go2_path = config_path.parent_path() / "eval_go2.yaml";
  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(config_path, std::nullopt, eval_go2_path);
  if (param::config.robot_scene != "scene.xml" || !param::config.bed_xml.empty() ||
      !param::config.trampoline_robot_xml.empty() || param::config.boost ||
      !param::config.episode_services)
  {
    throw std::runtime_error("Expected eval_go2.yaml default flat ground, boost=false, episode_services=true");
  }
  CheckNear(param::config.episode_timeout_s, 25.0, 1e-9, "eval_go2 episode_timeout_s");
  if (param::config.motor_curve.bus_limit.enabled != go2_bus_enabled ||
      param::config.motor_curve.bus_limit.action != "trip")
  {
    throw std::runtime_error("Expected eval_go2.yaml to inherit bus_limit settings from go2.yaml");
  }
  CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.036, 1e-9,
            "eval_go2 default r_batt");
  CheckNear(param::config.motor_curve.hip_thigh.kt, 0.63895, 1e-9, "eval_go2 hip_thigh.kt");
  CheckNear(param::config.motor_curve.calf.kt, 1.2248, 1e-9, "eval_go2 calf.kt");

  // Surfaces resolve cleanly under stock motor/bus defaults.
  const std::string bed_file = std::filesystem::canonical(
      config_path.parent_path() / "../../unitree_robots/go2/beds/disc3_3x3.xml").string();
  struct BedCase {
    std::string bed;
    const char* scene;
    std::string bed_xml;
    const char* robot_xml;
  };
  for (const BedCase& tc : {
           BedCase{bed_file, "scene_trampoline.xml", bed_file, "go2_trampoline.xml"},
           BedCase{"ground", "scene.xml", "", ""},
           BedCase{"ground_001", "scene.xml", "", "go2_trampoline.xml"},
       })
  {
    param::config = param::SimulationConfig{};
    param::config.load_from_yaml(
        config_path, std::nullopt, eval_go2_path, tc.bed, std::nullopt);
    if (param::config.robot_scene != tc.scene ||
        param::config.bed_xml != tc.bed_xml ||
        param::config.trampoline_robot_xml != tc.robot_xml ||
        param::config.boost)
    {
      throw std::runtime_error(
          "--bed " + tc.bed + " resolved to scene=" +
          param::config.robot_scene.string() + " bed_xml=" +
          param::config.bed_xml.string());
    }
    if (!param::config.motor_curve.bus_limit.enabled)
    {
      throw std::runtime_error("--bed " + tc.bed + " should keep bus_limit=true");
    }
    CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.036, 1e-9,
              "--bed r_batt");
  }
  // A relative path starts at base_dir; a missing file or an unknown name is an error.
  if (param::ResolveGo2Bed("disc3_3x3.xml", std::filesystem::path(bed_file).parent_path()).bed_xml != bed_file)
  {
    throw std::runtime_error("Relative bed path did not resolve against base_dir");
  }
  for (const char* bad : {"/nonexistent/bed.xml", "no_such_bed", ""})
  {
    bool threw = false;
    try
    {
      param::ResolveGo2Bed(bad);
    }
    catch (const std::runtime_error&)
    {
      threw = true;
    }
    if (!threw)
    {
      throw std::runtime_error(std::string("Bed '") + bad + "' must be rejected");
    }
  }

  // Boost override enables 2.0x motor envelope, disables bus_limit, and clears R_batt sag.
  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(
      config_path, std::nullopt, eval_go2_path, bed_file, true);
  if (param::config.robot_scene != "scene_trampoline.xml" ||
      param::config.bed_xml != bed_file ||
      param::config.trampoline_robot_xml != "go2_trampoline.xml" ||
      !param::config.boost ||
      !param::config.motor_curve.override_xml_ctrlrange ||
      param::config.motor_curve.bus_limit.enabled)
  {
    throw std::runtime_error("Expected boost=true override to unlock 2.0x motor and disable bus_limit");
  }
  CheckNear(param::config.motor_curve.hip_thigh.effort_limit, 47.40, 1e-9, "boost hip effort");
  CheckNear(param::config.motor_curve.hip_thigh.saturation_effort, 132.66, 1e-9, "boost hip stall");
  CheckNear(param::config.motor_curve.hip_thigh.velocity_limit, 69.28, 1e-9, "boost hip w0");
  CheckNear(param::config.motor_curve.calf.effort_limit, 90.86, 1e-9, "boost calf effort");
  CheckNear(param::config.motor_curve.calf.saturation_effort, 254.30, 1e-9, "boost calf stall");
  CheckNear(param::config.motor_curve.calf.velocity_limit, 36.14, 1e-9, "boost calf w0");
  CheckNear(param::config.motor_curve.hip_thigh.kt, 0.63895, 1e-9, "boost hip_thigh.kt");
  CheckNear(param::config.motor_curve.calf.kt, 1.2248, 1e-9, "boost calf.kt");
  CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.0, 1e-9,
            "boost clears r_batt");

  // Verify CLI helper precedence: --bed + --boost, -s clearing bed, and granular --motor-* after --boost.
  auto run_cli_helper = [&](const std::vector<std::string>& extra_args) {
    param::config = param::SimulationConfig{};
    std::vector<std::string> storage = {
        "motor_curve_test",
        "--config",
        config_path.string(),
        "--eval",
        eval_go2_path.string(),
    };
    storage.insert(storage.end(), extra_args.begin(), extra_args.end());
    std::vector<char*> argv;
    argv.reserve(storage.size());
    for (auto& s : storage)
    {
      argv.push_back(s.data());
    }
    param::helper(static_cast<int>(argv.size()), argv.data(), config_path);
  };

  run_cli_helper({"--bed", bed_file, "--boost"});
  if (param::config.robot_scene != "scene_trampoline.xml" ||
      param::config.bed_xml != bed_file ||
      !param::config.boost ||
      !param::config.motor_curve.override_xml_ctrlrange ||
      param::config.motor_curve.bus_limit.enabled)
  {
    throw std::runtime_error("CLI --bed <file> --boost failed");
  }
  CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.0, 1e-9,
            "CLI --boost clears r_batt");

  run_cli_helper({"-s", "scene.xml"});
  if (param::config.robot_scene != "scene.xml" || !param::config.bed.empty() ||
      !param::config.bed_xml.empty() || !param::config.trampoline_robot_xml.empty() ||
      param::config.boost || !param::config.motor_curve.bus_limit.enabled)
  {
    throw std::runtime_error("CLI -s scene.xml should clear the bed and keep stock bus");
  }
  CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.036, 1e-9,
            "CLI -s preserves go2 r_batt");

  run_cli_helper({"--boost", "--motor-bus-limit=true", "--motor-battery-internal-resistance", "0.036"});
  if (!param::config.boost || !param::config.motor_curve.override_xml_ctrlrange ||
      !param::config.motor_curve.bus_limit.enabled)
  {
    throw std::runtime_error("Granular --motor-bus-limit=true failed to override --boost");
  }
  CheckNear(param::config.motor_curve.bus_limit.battery_internal_resistance_ohm, 0.036, 1e-9,
            "Granular --motor-battery-internal-resistance failed to override --boost");

  // Verify inline bus_limit YAML parsing and field-by-field overlay merging
  param::MotorCurveConfig parsed_cfg;
  parsed_cfg.enabled = true;
  const YAML::Node base_node = YAML::Load(R"(
    bus_limit:
      enabled: true
      action: clamp
      max_current_a: 80.0
      trip_duration_s: 0.01
  )");
  param::load_motor_curve_yaml(base_node, parsed_cfg);
  if (!parsed_cfg.bus_limit.enabled || parsed_cfg.bus_limit.action != "clamp")
  {
    throw std::runtime_error("Inline bus_limit YAML parsing failed for enabled/action");
  }
  CheckNear(parsed_cfg.bus_limit.max_current_a, 80.0, 1e-9, "inline max_current_a");
  CheckNear(parsed_cfg.bus_limit.trip_duration_s, 0.01, 1e-9, "inline trip_duration_s");
  const YAML::Node partial_overlay = YAML::Load(R"(
    bus_limit:
      enabled: false
  )");
  param::load_motor_curve_yaml(partial_overlay, parsed_cfg);
  if (parsed_cfg.bus_limit.enabled || parsed_cfg.bus_limit.action != "clamp")
  {
    throw std::runtime_error("Partial bus_limit overlay should toggle enabled without wiping action");
  }
  CheckNear(parsed_cfg.bus_limit.max_current_a, 80.0, 1e-9, "overlay preserved max_current_a");
  CheckNear(parsed_cfg.bus_limit.trip_duration_s, 0.01, 1e-9, "overlay preserved trip_duration_s");
  CheckNear(parsed_cfg.bus_limit.idle_power_w, 45.0, 1e-9, "overlay preserved idle_power_w");
  CheckNear(parsed_cfg.bus_limit.motor_r_eq_ohm, 0.2290, 1e-9, "overlay preserved motor_r_eq_ohm");
}

void TestReferenceEnvelopePoints()
{
  const MotorActuatorSpec calf_28p8{0, 0, 1.0, 45.43, 127.15, 18.07};
  // 28.8 V calf dc_motor checkpoints from actuator_verification.json / go2_motor_characteristics_zh.tex
  CheckNear(MotorCurveLimiter::ClipTorque(60.0, 0.0, calf_28p8, MotorCurveMode::kDcMotor),
            45.43, 1e-6, "calf 28.8V stall box");
  CheckNear(MotorCurveLimiter::ClipTorque(45.43, 11.6126, calf_28p8, MotorCurveMode::kDcMotor),
            45.43, 1e-6, "calf 28.8V knee corner");
  CheckNear(MotorCurveLimiter::ClipTorque(45.43, 18.07, calf_28p8, MotorCurveMode::kDcMotor),
            0.0, 1e-6, "calf 28.8V no-load w0");
  const double expected_18p9 = 127.15 * (1.0 - 18.90 / 18.07);  // -5.84031544 N*m
  CheckNear(MotorCurveLimiter::ClipTorque(10.0, 18.90, calf_28p8, MotorCurveMode::kDcMotor),
            expected_18p9, 1e-5, "calf 28.8V forced overspeed braking at 18.90");
  CheckNear(MotorCurveLimiter::ClipTorque(0.0, 21.50, calf_28p8, MotorCurveMode::kDcMotor),
            127.15 * (1.0 - 21.50 / 18.07), 1e-5, "calf 28.8V zero-cmd braking at 21.50");
  CheckNear(MotorCurveLimiter::ClipTorque(0.0, 24.53, calf_28p8, MotorCurveMode::kDcMotor),
            -45.43, 1e-5, "calf 28.8V saturated braking at w_sat=24.53");

  // 25.5 V scaled calf envelope
  const double sc_25p5 = 25.5 / 28.8;
  const MotorActuatorSpec calf_25p5{
      0, 0, 1.0, 45.43, 127.15 * sc_25p5, 18.07 * sc_25p5};
  CheckNear(calf_25p5.velocity_limit, 15.999479, 1e-4, "calf 25.5V w0");
  CheckNear(calf_25p5.saturation_effort, 112.580729, 1e-4, "calf 25.5V stall");
  CheckNear(
      MotorCurveLimiter::ClipTorque(
          20.0, calf_25p5.velocity_limit, calf_25p5, MotorCurveMode::kDcMotor),
      0.0, 1e-6, "calf 25.5V at scaled w0");

  // motoring_only removes Q2/Q4 forced overspeed braking while keeping Q1/Q3 derating
  CheckNear(MotorCurveLimiter::ClipTorque(10.0, 18.90, calf_28p8, MotorCurveMode::kMotoringOnly),
            0.0, 1e-6, "motoring_only 18.90 req +10 -> 0");
  CheckNear(MotorCurveLimiter::ClipTorque(0.0, 18.90, calf_28p8, MotorCurveMode::kMotoringOnly),
            0.0, 1e-6, "motoring_only 18.90 req 0 -> 0");
  CheckNear(MotorCurveLimiter::ClipTorque(-15.0, 18.90, calf_28p8, MotorCurveMode::kMotoringOnly),
            -15.0, 1e-6, "motoring_only 18.90 regen -15 preserved");
}

void TestMujocoStepConsistency(
    const std::filesystem::path& scene_path, const std::filesystem::path& config_path)
{
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(scene_path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!m)
  {
    throw std::runtime_error(std::string("mj_loadXML failed: ") + error);
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
  if (!d)
  {
    throw std::runtime_error("mj_makeData failed");
  }

  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(config_path, std::nullopt, std::nullopt);
  // Disable bus_limit and battery sag for the 12-motor simultaneous +/-100 Nm 28.8 V T-omega envelope sweep.
  param::MotorCurveConfig sweep_cfg = param::config.motor_curve;
  sweep_cfg.bus_limit.enabled = false;
  sweep_cfg.bus_limit.battery_internal_resistance_ohm = 0.0;
  MotorCurveLimiter limiter = MotorCurveLimiter::FromModel(m.get(), sweep_cfg);
  if (!limiter.enabled() || static_cast<int>(limiter.specs().size()) != m->nu)
  {
    throw std::runtime_error("Expected enabled MotorCurveLimiter for all 12 Go2 actuators");
  }

  const std::vector<double> velocities = {-35.0, -24.53, -18.90, -12.0, 0.0, 12.0, 18.90, 24.53, 35.0};
  const std::vector<double> commands = {-100.0, -15.0, 0.0, 15.0, 100.0};

  for (const double vel : velocities)
  {
    for (const double cmd : commands)
    {
      mj_resetData(m.get(), d.get());
      for (const auto& spec : limiter.specs())
      {
        d->qvel[spec.dof_adr] = vel;
        d->ctrl[spec.actuator_id] = cmd;
      }
      limiter.Apply(d.get(), m->opt.timestep);
      mj_step(m.get(), d.get());

      for (int i = 0; i < m->nu; ++i)
      {
        const auto& spec = limiter.specs()[static_cast<std::size_t>(i)];
        const double dq_sensor = d->sensordata[i + m->nu];
        // Note: go2.xml has noise="0.01" on jointactuatorfrc sensors, so check actuator_force
        // for exact clipping and sensordata velocity matching the pre-step instantaneous qvel.
        CheckNear(dq_sensor, vel, 1e-9, "sensordata dq matches pre-step qvel");
        const double tau_act = d->actuator_force[i];
        const double w_sat =
            spec.velocity_limit * (1.0 + spec.effort_limit / spec.saturation_effort);
        const double v_c = std::clamp(dq_sensor, -w_sat, w_sat);
        const double tau_max = std::min(
            spec.effort_limit, spec.saturation_effort * (1.0 - v_c / spec.velocity_limit));
        const double tau_min = std::max(
            -spec.effort_limit, spec.saturation_effort * (-1.0 - v_c / spec.velocity_limit));
        if (tau_act > tau_max + 1e-9 || tau_act < tau_min - 1e-9)
        {
          throw std::runtime_error(
              "actuator_force[" + std::to_string(i) + "]=" + std::to_string(tau_act) +
              " violated [" + std::to_string(tau_min) + ", " + std::to_string(tau_max) +
              "] at dq=" + std::to_string(dq_sensor));
        }
      }
    }
  }

  // Verify non-Go2 fallback (disabled config is a no-op)
  param::MotorCurveConfig disabled_cfg = param::config.motor_curve;
  disabled_cfg.enabled = false;
  MotorCurveLimiter disabled_limiter = MotorCurveLimiter::FromModel(m.get(), disabled_cfg);
  if (disabled_limiter.enabled())
  {
    throw std::runtime_error("Expected disabled_limiter.enabled() == false");
  }
  mj_resetData(m.get(), d.get());
  for (int i = 0; i < m->nu; ++i)
  {
    d->qvel[limiter.specs()[static_cast<std::size_t>(i)].dof_adr] = 30.0;
    d->ctrl[i] = 45.43;
  }
  disabled_limiter.Apply(d.get(), m->opt.timestep);
  CheckNear(d->ctrl[2], 45.43, 1e-9, "disabled limiter leaves ctrl untouched");

  // Verify default override_xml_ctrlrange=false still clamps boosted config to XML ctrlrange,
  // while override_xml_ctrlrange=true widens XML ctrlrange and delivers 2.0x torque & speed.
  param::MotorCurveConfig boost_clamped_cfg = sweep_cfg;
  boost_clamped_cfg.override_xml_ctrlrange = false;
  boost_clamped_cfg.hip_thigh = {47.40, 132.66, 69.28, 0.63895};
  boost_clamped_cfg.calf = {90.86, 254.30, 36.14, 1.2248};
  const MotorCurveLimiter clamped_limiter = MotorCurveLimiter::FromModel(m.get(), boost_clamped_cfg);
  CheckNear(clamped_limiter.specs()[0].effort_limit, 23.70, 1e-9, "default clamps hip to XML 23.70");
  CheckNear(clamped_limiter.specs()[2].effort_limit, 45.43, 1e-9, "default clamps calf to XML 45.43");

  const auto boost_eval_path = config_path.parent_path() / "eval_go2.yaml";
  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(
      config_path, std::nullopt, boost_eval_path, std::string("ground"), true);
  if (!param::config.motor_curve.override_xml_ctrlrange)
  {
    throw std::runtime_error("Expected eval_go2.yaml --boost override_xml_ctrlrange=true");
  }
  MotorCurveLimiter boost_limiter = MotorCurveLimiter::FromModel(m.get(), param::config.motor_curve);
  CheckNear(boost_limiter.specs()[0].effort_limit, 47.40, 1e-9, "boost hip effort 47.40");
  CheckNear(boost_limiter.specs()[2].effort_limit, 90.86, 1e-9, "boost calf effort 90.86");
  CheckNear(boost_limiter.specs()[2].velocity_limit, 36.14, 1e-9, "boost calf w0 36.14");
  mj_resetData(m.get(), d.get());
  d->qvel[boost_limiter.specs()[0].dof_adr] = 30.0;
  d->qvel[boost_limiter.specs()[2].dof_adr] = 20.0;
  d->ctrl[0] = 60.0;
  d->ctrl[2] = 100.0;
  boost_limiter.Apply(d.get(), m->opt.timestep);
  mj_step(m.get(), d.get());
  CheckNear(d->actuator_force[0], 47.40, 1e-6, "boost hip delivers 47.40 N*m at 30 rad/s");
  CheckNear(d->actuator_force[2], 90.86, 1e-6, "boost calf delivers 90.86 N*m at 20 rad/s");
}

double ComputeExpectedBusCurrent(
    const MotorCurveLimiter& limiter, const double* torques, const double* dqs, double v_eff)
{
  const auto& cfg = limiter.bus_limit_config();
  double p_net = cfg.idle_power_w;
  for (std::size_t i = 0; i < limiter.specs().size(); ++i)
  {
    const double tau = torques[i];
    const double dq = dqs[i];
    const double p_mech = tau * dq;
    const double i_phase = tau / limiter.specs()[i].kt;
    const double p_cu = cfg.motor_r_eq_ohm * i_phase * i_phase;
    const double p_drv = std::max(p_mech, 0.0) / cfg.drive_efficiency;
    const double p_reg = std::min(p_mech, 0.0) * cfg.regen_efficiency;
    p_net += p_drv + p_reg + p_cu;
  }
  return p_net / std::max(1.0, v_eff);
}

void TestBusLimitTripAndClamp(
    const std::filesystem::path& scene_path, const std::filesystem::path& config_path)
{
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(scene_path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!m)
  {
    throw std::runtime_error(std::string("mj_loadXML failed: ") + error);
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
  if (!d)
  {
    throw std::runtime_error("mj_makeData failed");
  }

  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(config_path, std::nullopt, std::nullopt);
  param::MotorCurveConfig bus_base_cfg = param::config.motor_curve;
  bus_base_cfg.bus_limit.enabled = true;
  bus_base_cfg.bus_limit.action = "trip";
  bus_base_cfg.bus_limit.max_current_a = 85.0;
  bus_base_cfg.bus_limit.trip_duration_s = 0.0;
  bus_base_cfg.bus_limit.instant_max_current_a = 0.0;
  bus_base_cfg.bus_limit.battery_internal_resistance_ohm = 0.0;

  // 1. Default instant trip mode (85 A, 0.0 s) + idle telemetry + paused dt=0 guard + Reset/time rewind
  {
    MotorCurveLimiter trip_limiter = MotorCurveLimiter::FromModel(m.get(), bus_base_cfg);
    if (!trip_limiter.bus_limit_enabled() || trip_limiter.bus_action() != BusLimitAction::kTrip)
    {
      throw std::runtime_error("Expected bus_limit enabled in kTrip mode");
    }
    const auto& init_tlm = trip_limiter.last_telemetry();
    if (!init_tlm.valid || init_tlm.tripped)
    {
      throw std::runtime_error("Expected valid non-tripped initial telemetry");
    }
    CheckNear(init_tlm.voltage_v, 28.8, 1e-9, "init bus voltage_v");
    CheckNear(init_tlm.board_current_a, 21.0 / 28.8, 1e-6, "init board_current_a");
    CheckNear(init_tlm.total_current_a, 45.0 / 28.8, 1e-6, "init total_current_a");

    // Mild safe command does not trip
    mj_resetData(m.get(), d.get());
    for (const auto& spec : trip_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 0.0;
      d->ctrl[spec.actuator_id] = 1.0 / spec.gear;
    }
    if (trip_limiter.Apply(d.get(), 0.002) || trip_limiter.bus_tripped())
    {
      throw std::runtime_error("Mild command must not trip bus limit");
    }
    CheckNear(trip_limiter.last_telemetry().voltage_v, 28.8, 1e-9, "safe bus voltage_v");
    if (trip_limiter.last_telemetry().total_current_a >= 85.0 ||
        trip_limiter.last_telemetry().board_current_a <= 0.0)
    {
      throw std::runtime_error("Safe bus telemetry out of expected range");
    }

    // Over-current (>85 A) during paused dt_s == 0.0 must NOT trip or zero torques
    for (const auto& spec : trip_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 10.0;
      d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
    }
    if (trip_limiter.Apply(d.get(), 0.0) || trip_limiter.bus_tripped())
    {
      throw std::runtime_error("Paused dt_s=0.0 must not advance bus trip");
    }
    if (trip_limiter.last_telemetry().raw_current_a <= 85.0 ||
        d->ctrl[0] == 0.0 || d->ctrl[2] == 0.0)
    {
      throw std::runtime_error("Paused over-current should report >85 A without zeroing ctrl");
    }

    // Over-current (>85 A) during allow_trip=false (e.g. ResetEpisode WAITING settle window)
    // must NOT trip or accumulate debounce time, while remaining non-zeroed.
    if (trip_limiter.Apply(d.get(), 0.002, false) || trip_limiter.bus_tripped())
    {
      throw std::runtime_error("allow_trip=false must not advance bus trip");
    }
    CheckNear(trip_limiter.last_telemetry().overcurrent_duration_s, 0.0, 1e-9,
              "allow_trip=false keeps overcurrent_duration_s == 0");
    if (trip_limiter.last_telemetry().raw_current_a <= 85.0 ||
        d->ctrl[0] == 0.0 || d->ctrl[2] == 0.0)
    {
      throw std::runtime_error("allow_trip=false over-current should report >85 A without zeroing ctrl");
    }

    // Active physics step (dt_s = 0.002, allow_trip=true) triggers instant trip on rising edge
    if (!trip_limiter.Apply(d.get(), 0.002, true) || !trip_limiter.bus_tripped())
    {
      throw std::runtime_error("Expected rising-edge bus trip on dt_s=0.002 >85 A step");
    }
    const auto& tripped_tlm = trip_limiter.last_telemetry();
    if (!tripped_tlm.valid || !tripped_tlm.tripped || tripped_tlm.raw_current_a <= 85.0)
    {
      throw std::runtime_error("Expected tripped telemetry with raw_current_a > 85 A");
    }
    CheckNear(tripped_tlm.voltage_v, 0.0, 1e-9, "tripped voltage_v == 0");
    CheckNear(tripped_tlm.board_current_a, 0.0, 1e-9, "tripped board_current_a == 0");
    CheckNear(tripped_tlm.total_current_a, 0.0, 1e-9, "tripped total_current_a == 0");
    mj_step(m.get(), d.get());
    for (int i = 0; i < m->nu; ++i)
    {
      CheckNear(d->ctrl[i], 0.0, 1e-9, "tripped ctrl zeroed");
      CheckNear(d->actuator_force[i], 0.0, 1e-9, "tripped actuator_force zeroed");
    }

    // Subsequent safe step remains latched even when allow_trip=false until explicit Reset()
    for (const auto& spec : trip_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 0.0;
      d->ctrl[spec.actuator_id] = 1.0 / spec.gear;
    }
    if (trip_limiter.Apply(d.get(), 0.002, false) || !trip_limiter.bus_tripped())
    {
      throw std::runtime_error("Latched trip must stay tripped and return false after rising edge");
    }
    CheckNear(d->ctrl[0], 0.0, 1e-9, "latched ctrl[0] stays 0");
    CheckNear(trip_limiter.last_telemetry().voltage_v, 0.0, 1e-9, "latched voltage stays 0");

    // Explicit Reset() clears latch
    trip_limiter.Reset();
    if (trip_limiter.bus_tripped() || trip_limiter.last_telemetry().tripped)
    {
      throw std::runtime_error("Reset() must clear bus_tripped latch");
    }
    CheckNear(trip_limiter.last_telemetry().voltage_v, 28.8, 1e-9, "post-Reset voltage restored");
    for (const auto& spec : trip_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 0.0;
      d->ctrl[spec.actuator_id] = 1.0 / spec.gear;
    }
    trip_limiter.Apply(d.get(), 0.002);
    CheckNear(d->ctrl[0], 1.0 / trip_limiter.specs()[0].gear, 1e-9, "post-Reset torque delivered");

    // Backward data->time (external mj_resetData) also clears trip latch automatically
    d->time = 0.010;
    for (const auto& spec : trip_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 10.0;
      d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
    }
    if (!trip_limiter.Apply(d.get(), 0.002) || !trip_limiter.bus_tripped())
    {
      throw std::runtime_error("Re-trip failed at t=0.010");
    }
    mj_resetData(m.get(), d.get());  // rewinds d->time back to 0.0 < 0.010
    for (const auto& spec : trip_limiter.specs())
    {
      d->ctrl[spec.actuator_id] = 1.0 / spec.gear;
    }
    if (trip_limiter.Apply(d.get(), 0.002) || trip_limiter.bus_tripped())
    {
      throw std::runtime_error("Rewinding data->time via mj_resetData must clear trip latch");
    }
    CheckNear(d->ctrl[0], 1.0 / trip_limiter.specs()[0].gear, 1e-9, "time-rewind ctrl delivered");
  }

  // 2. Debounced trip mode (trip_duration_s = 0.006s)
  {
    param::MotorCurveConfig debounce_cfg = bus_base_cfg;
    debounce_cfg.bus_limit.trip_duration_s = 0.006;
    MotorCurveLimiter db_limiter = MotorCurveLimiter::FromModel(m.get(), debounce_cfg);
    mj_resetData(m.get(), d.get());

    auto set_overcurrent = [&]() {
      for (const auto& spec : db_limiter.specs())
      {
        d->qvel[spec.dof_adr] = 10.0;
        d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
      }
    };
    auto set_safe = [&]() {
      for (const auto& spec : db_limiter.specs())
      {
        d->qvel[spec.dof_adr] = 0.0;
        d->ctrl[spec.actuator_id] = 1.0 / spec.gear;
      }
    };

    set_overcurrent();
    if (db_limiter.Apply(d.get(), 0.002) || db_limiter.bus_tripped())
    {
      throw std::runtime_error("Debounce step 1 (2 ms) must not trip 6 ms window");
    }
    CheckNear(db_limiter.last_telemetry().overcurrent_duration_s, 0.002, 1e-9, "debounce 2 ms");

    set_overcurrent();
    if (db_limiter.Apply(d.get(), 0.002) || db_limiter.bus_tripped())
    {
      throw std::runtime_error("Debounce step 2 (4 ms) must not trip 6 ms window");
    }
    CheckNear(db_limiter.last_telemetry().overcurrent_duration_s, 0.004, 1e-9, "debounce 4 ms");

    // Non-consecutive safe frame resets debounce accumulator to 0
    set_safe();
    if (db_limiter.Apply(d.get(), 0.002) || db_limiter.bus_tripped())
    {
      throw std::runtime_error("Safe step must not trip");
    }
    CheckNear(db_limiter.last_telemetry().overcurrent_duration_s, 0.0, 1e-9, "debounce reset on safe");

    // 3 consecutive over-current frames (2 -> 4 -> 6 ms) trigger trip cleanly on the 3rd frame
    for (int k = 0; k < 2; ++k)
    {
      set_overcurrent();
      if (db_limiter.Apply(d.get(), 0.002) || db_limiter.bus_tripped())
      {
        throw std::runtime_error("Consecutive debounce step < 6 ms must not trip yet");
      }
    }
    set_overcurrent();
    if (!db_limiter.Apply(d.get(), 0.002) || !db_limiter.bus_tripped())
    {
      throw std::runtime_error("3rd consecutive 2 ms over-current step must trip 6 ms debounce");
    }
    CheckNear(d->ctrl[0], 0.0, 1e-9, "debounced trip zeroes ctrl");
  }

  // 2b. 2026-12-17 EST BMS rule: 85 A x 100 ms sustained + 105 A instant cap + -10 A x 100 ms regen
  {
    param::MotorCurveConfig bms_cfg = bus_base_cfg;
    bms_cfg.bus_voltage_v = 32.25;
    bms_cfg.bus_limit.battery_internal_resistance_ohm = 0.036;
    bms_cfg.bus_limit.max_current_a = 85.0;
    bms_cfg.bus_limit.trip_duration_s = 0.10;
    bms_cfg.bus_limit.instant_max_current_a = 105.0;
    bms_cfg.bus_limit.max_regen_current_a = 10.0;
    bms_cfg.bus_limit.regen_trip_substeps = 50;
    MotorCurveLimiter bms_limiter = MotorCurveLimiter::FromModel(m.get(), bms_cfg);
    mj_resetData(m.get(), d.get());

    auto set_92a = [&]() {
      for (std::size_t i = 0; i < bms_limiter.specs().size(); ++i)
      {
        const auto& spec = bms_limiter.specs()[i];
        const double tau_nm = (i % 3 == 2) ? 26.0 : 15.0;
        d->qvel[spec.dof_adr] = 6.0;
        d->ctrl[spec.actuator_id] = tau_nm / spec.gear;
      }
    };
    auto set_115a = [&]() {
      for (std::size_t i = 0; i < bms_limiter.specs().size(); ++i)
      {
        const auto& spec = bms_limiter.specs()[i];
        const double tau_nm = (i % 3 == 2) ? 44.0 : 23.0;
        d->qvel[spec.dof_adr] = 6.0;
        d->ctrl[spec.actuator_id] = tau_nm / spec.gear;
      }
    };
    auto set_regen12a = [&]() {
      for (std::size_t i = 0; i < bms_limiter.specs().size(); ++i)
      {
        const auto& spec = bms_limiter.specs()[i];
        const double tau_nm = (i % 3 == 2) ? 8.5 : 3.0;
        d->qvel[spec.dof_adr] = -8.0;
        d->ctrl[spec.actuator_id] = tau_nm / spec.gear;
      }
    };

    // 49 substeps at ~92 A (98 ms) survive; 50th substep (100 ms) trips discharge_overcurrent.
    for (int step = 1; step <= 49; ++step)
    {
      set_92a();
      if (bms_limiter.Apply(d.get(), 0.002, true) || bms_limiter.bus_tripped())
      {
        throw std::runtime_error("BMS 92 A pulse must survive < 100 ms");
      }
      if (bms_limiter.last_telemetry().raw_current_a <= 85.0 ||
          bms_limiter.last_telemetry().raw_current_a >= 105.0)
      {
        throw std::runtime_error("Expected BMS sustained test current in (85, 105) A");
      }
    }
    set_92a();
    if (!bms_limiter.Apply(d.get(), 0.002, true) || !bms_limiter.bus_tripped() ||
        bms_limiter.last_telemetry().trip_reason != "discharge_overcurrent")
    {
      throw std::runtime_error("Expected 50th substep (100 ms) at ~92 A to trip discharge_overcurrent");
    }

    // Single substep > 105 A trips instantaneously with discharge_instant_overcurrent.
    bms_limiter.Reset();
    set_115a();
    if (!bms_limiter.Apply(d.get(), 0.002, true) || !bms_limiter.bus_tripped() ||
        bms_limiter.last_telemetry().raw_current_a <= 105.0 ||
        bms_limiter.last_telemetry().trip_reason != "discharge_instant_overcurrent")
    {
      throw std::runtime_error("Expected single >105 A substep to trip discharge_instant_overcurrent");
    }

    // -12 A regen (between -10 A and legacy -15 A) trips on 50th substep under new 10 A limit.
    bms_cfg.bus_voltage_v = 31.0;
    MotorCurveLimiter bms_reg_limiter = MotorCurveLimiter::FromModel(m.get(), bms_cfg);
    mj_resetData(m.get(), d.get());
    for (int step = 1; step <= 49; ++step)
    {
      set_regen12a();
      if (bms_reg_limiter.Apply(d.get(), 0.002, true) || bms_reg_limiter.bus_tripped())
      {
        throw std::runtime_error("BMS -12 A regen must survive < 100 ms");
      }
      if (bms_reg_limiter.last_telemetry().raw_current_a >= -10.0 ||
          bms_reg_limiter.last_telemetry().raw_current_a <= -15.0)
      {
        throw std::runtime_error("Expected BMS regen test current in (-15, -10) A");
      }
    }
    set_regen12a();
    if (!bms_reg_limiter.Apply(d.get(), 0.002, true) || !bms_reg_limiter.bus_tripped() ||
        bms_reg_limiter.last_telemetry().trip_reason != "regen_sustained_current")
    {
      throw std::runtime_error("Expected 50th substep at -12 A to trip regen_sustained_current under 10 A limit");
    }
  }

  // 3. Clamp mode (zero-lag quadratic scaling + braking preservation + stall fallback + r_batt sag)
  {
    param::MotorCurveConfig clamp_cfg = bus_base_cfg;
    clamp_cfg.bus_limit.action = "clamp";
    clamp_cfg.bus_limit.max_current_a = 85.0;
    MotorCurveLimiter clamp_limiter = MotorCurveLimiter::FromModel(m.get(), clamp_cfg);
    if (clamp_limiter.bus_action() != BusLimitAction::kClamp)
    {
      throw std::runtime_error("Expected kClamp mode");
    }

    // 3a. Pure high motoring across all 12 joints -> exact <= 85.0 A pre-step and post-mj_step
    mj_resetData(m.get(), d.get());
    std::vector<double> pre_dqs(clamp_limiter.specs().size(), 0.0);
    for (std::size_t i = 0; i < clamp_limiter.specs().size(); ++i)
    {
      const auto& spec = clamp_limiter.specs()[i];
      const double dq = (i % 3 == 2) ? 10.0 : 15.0;
      d->qvel[spec.dof_adr] = dq;
      d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
      pre_dqs[i] = dq;
    }
    if (clamp_limiter.Apply(d.get(), 0.002) || clamp_limiter.bus_tripped())
    {
      throw std::runtime_error("Clamp mode must never trip");
    }
    const auto& tlm_a = clamp_limiter.last_telemetry();
    if (!tlm_a.clamped || tlm_a.raw_current_a <= 85.0 ||
        tlm_a.total_current_a > 85.0 + 1e-6 || tlm_a.alpha_mot <= 0.0 || tlm_a.alpha_mot >= 1.0)
    {
      throw std::runtime_error("Clamp subcase 3a failed bounds");
    }
    mj_step(m.get(), d.get());
    std::vector<double> act_tau(d->actuator_force, d->actuator_force + m->nu);
    const double post_i = ComputeExpectedBusCurrent(clamp_limiter, act_tau.data(), pre_dqs.data(), 28.8);
    if (post_i > 85.0 + 1e-4)
    {
      throw std::runtime_error("Post-mj_step recomputed I_fit exceeded 85 A in clamp mode");
    }

    // 3b. Mixed motoring (joints 0..5) and braking (joints 6..11): braking torques must stay untouched!
    mj_resetData(m.get(), d.get());
    std::vector<double> expected_brake_tau(clamp_limiter.specs().size(), 0.0);
    for (std::size_t i = 0; i < clamp_limiter.specs().size(); ++i)
    {
      const auto& spec = clamp_limiter.specs()[i];
      if (i < 6)
      {
        d->qvel[spec.dof_adr] = 14.0;
        d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
      }
      else
      {
        const double dq = 15.0;
        const double tau_cmd = -12.0;
        d->qvel[spec.dof_adr] = dq;
        d->ctrl[spec.actuator_id] = tau_cmd / spec.gear;
        expected_brake_tau[i] = MotorCurveLimiter::ClipTorque(
            tau_cmd, dq, spec, MotorCurveMode::kDcMotor);
      }
    }
    clamp_limiter.Apply(d.get(), 0.002);
    const auto& tlm_b = clamp_limiter.last_telemetry();
    if (!tlm_b.clamped || tlm_b.total_current_a > 85.0 + 1e-6)
    {
      throw std::runtime_error("Clamp mixed motoring+braking failed to cap <= 85 A");
    }
    for (std::size_t i = 6; i < clamp_limiter.specs().size(); ++i)
    {
      const auto& spec = clamp_limiter.specs()[i];
      CheckNear(d->ctrl[spec.actuator_id] * spec.gear, expected_brake_tau[i], 1e-6,
                "braking joint torque preserved unscaled");
    }

    // 3c. Stage 2 stall / pure copper-loss fallback (dq == 0 across all joints -> ~133 A raw)
    mj_resetData(m.get(), d.get());
    for (const auto& spec : clamp_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 0.0;
      d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
    }
    clamp_limiter.Apply(d.get(), 0.002);
    const auto& tlm_c = clamp_limiter.last_telemetry();
    if (!tlm_c.clamped || tlm_c.raw_current_a <= 120.0 ||
        tlm_c.total_current_a > 85.0 + 1e-6 || tlm_c.total_current_a < 84.99)
    {
      throw std::runtime_error("Clamp stall copper-loss Stage 2 fallback failed to hit ~85 A");
    }

    // 3d. Battery internal resistance voltage sag (r_batt = 0.05 Ohm)
    param::MotorCurveConfig sag_cfg = clamp_cfg;
    sag_cfg.bus_limit.battery_internal_resistance_ohm = 0.05;
    MotorCurveLimiter sag_limiter = MotorCurveLimiter::FromModel(m.get(), sag_cfg);
    mj_resetData(m.get(), d.get());
    for (const auto& spec : sag_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 10.0;
      d->ctrl[spec.actuator_id] = spec.effort_limit / spec.gear;
    }
    sag_limiter.Apply(d.get(), 0.002);
    const auto& tlm_d = sag_limiter.last_telemetry();
    if (!tlm_d.clamped || tlm_d.total_current_a > 85.0 + 1e-6 ||
        tlm_d.voltage_v >= 28.8 || tlm_d.voltage_v < 24.0)
    {
      throw std::runtime_error("Clamp with r_batt sag failed voltage/current checks");
    }
    CheckNear(tlm_d.voltage_v, 28.8 - 0.05 * tlm_d.total_current_a, 1e-6, "sag V = Voc - I*R");
    CheckNear(tlm_d.voltage_v * tlm_d.total_current_a, tlm_d.total_power_w, 1e-4, "sag P = V*I");

    // 3e. Default Go2 battery sag (r_batt = 0.036 Ohm): idle drop, dynamic T-omega back-EMF sag, & regen rise
    param::MotorCurveConfig sag036_cfg = param::config.motor_curve;
    CheckNear(sag036_cfg.bus_limit.battery_internal_resistance_ohm, 0.036, 1e-9,
              "default Go2 r_batt == 0.036");
    MotorCurveLimiter sag036_limiter = MotorCurveLimiter::FromModel(m.get(), sag036_cfg);
    const auto& init_sag = sag036_limiter.last_telemetry();
    if (!init_sag.valid || init_sag.tripped || init_sag.voltage_v >= 28.8)
    {
      throw std::runtime_error("Expected idle voltage sag below 28.8 V at r_batt = 0.036 Ohm");
    }
    CheckNear(init_sag.voltage_v, 28.8 - 0.036 * init_sag.total_current_a, 1e-6,
              "idle sag V = 28.8 - 0.036*I");

    auto setup_dynamic_corner_load = [&](const MotorCurveLimiter& lim) {
      mj_resetData(m.get(), d.get());
      // Probe calf joint 2 at 17.0 rad/s (< 18.07 nominal w0, > w0 at sagged ~26.3 V).
      d->qvel[lim.specs()[2].dof_adr] = 17.0;
      d->ctrl[2] = lim.specs()[2].effort_limit / lim.specs()[2].gear;
      // Load the other three calves moderately (~68-70 A total < 85 A trip) to induce real bus sag.
      for (int idx : {5, 8, 11})
      {
        d->qvel[lim.specs()[idx].dof_adr] = 6.0;
        d->ctrl[idx] = lim.specs()[idx].effort_limit / lim.specs()[idx].gear;
      }
    };

    param::MotorCurveConfig nosag0_cfg = sag036_cfg;
    nosag0_cfg.bus_limit.battery_internal_resistance_ohm = 0.0;
    MotorCurveLimiter nosag0_limiter = MotorCurveLimiter::FromModel(m.get(), nosag0_cfg);
    setup_dynamic_corner_load(nosag0_limiter);
    nosag0_limiter.Apply(d.get(), 0.002);
    const double tau_nosag_2 = d->ctrl[2] * nosag0_limiter.specs()[2].gear;

    setup_dynamic_corner_load(sag036_limiter);
    if (sag036_limiter.Apply(d.get(), 0.002) || sag036_limiter.bus_tripped())
    {
      throw std::runtime_error("Sub-85A dynamic sag load should not trip 85 A bus limit");
    }
    const double tau_sag_2 = d->ctrl[2] * sag036_limiter.specs()[2].gear;
    const auto& tlm_e = sag036_limiter.last_telemetry();
    if (!tlm_e.valid || tlm_e.total_current_a <= 50.0 || tlm_e.total_current_a >= 85.0 ||
        tlm_e.voltage_v >= 26.5)
    {
      throw std::runtime_error("Subcase 3e load did not induce expected <26.5 V sub-85A bus sag");
    }
    if (!(tau_nosag_2 > 5.0 && tau_sag_2 < 0.0))
    {
      throw std::runtime_error(
          "Expected 0.036 Ohm bus sag to pull calf(17 rad/s) from positive motoring into back-EMF braking");
    }
    CheckNear(tlm_e.voltage_v, 28.8 - 0.036 * tlm_e.total_current_a, 1e-6,
              "dynamic sag V = 28.8 - 0.036*I");
    CheckNear(tlm_e.voltage_v * tlm_e.total_current_a, tlm_e.total_power_w, 1e-4,
              "dynamic sag P = V*I");

    // Regenerative braking raises V_eff above 28.8 V
    mj_resetData(m.get(), d.get());
    for (int idx : {2, 5, 8, 11})
    {
      d->qvel[sag036_limiter.specs()[idx].dof_adr] = 12.0;
      d->ctrl[idx] = -20.0 / sag036_limiter.specs()[idx].gear;
    }
    if (sag036_limiter.Apply(d.get(), 0.002) || sag036_limiter.bus_tripped())
    {
      throw std::runtime_error("Regen braking step must not trip discharge limit");
    }
    const auto& tlm_regen = sag036_limiter.last_telemetry();
    if (!tlm_regen.valid || tlm_regen.total_current_a >= -5.0 || tlm_regen.voltage_v <= 28.8)
    {
      throw std::runtime_error("Expected negative I_total and V_eff > 28.8 V during regen braking");
    }
    CheckNear(tlm_regen.voltage_v, 28.8 - 0.036 * tlm_regen.total_current_a, 1e-6,
              "regen voltage rise V = 28.8 - 0.036*I");
    if (tlm_regen.max_motor_bus_current_a <= 5.0)
    {
      throw std::runtime_error("Expected per-motor I_bus telemetry to reflect regen load");
    }

    // 3f. Scheme A over-voltage trip (V_eff > 33.8 V at 32.8 V V_oc under strong regen)
    param::MotorCurveConfig ovp_cfg = sag036_cfg;
    ovp_cfg.bus_voltage_v = 32.8;
    MotorCurveLimiter ovp_limiter = MotorCurveLimiter::FromModel(m.get(), ovp_cfg);
    mj_resetData(m.get(), d.get());
    for (int idx : {2, 5, 8, 11})
    {
      d->qvel[ovp_limiter.specs()[idx].dof_adr] = 17.0;
      d->ctrl[idx] = -ovp_limiter.specs()[idx].effort_limit / ovp_limiter.specs()[idx].gear;
    }
    // allow_trip=false (frame 0 guard) must exempt even >33.8 V regen
    if (ovp_limiter.Apply(d.get(), 0.002, false) || ovp_limiter.bus_tripped())
    {
      throw std::runtime_error("allow_trip=false must exempt Scheme A OVP trip on frame 0");
    }
    for (int idx : {2, 5, 8, 11})
    {
      d->ctrl[idx] = -ovp_limiter.specs()[idx].effort_limit / ovp_limiter.specs()[idx].gear;
    }
    if (!ovp_limiter.Apply(d.get(), 0.002, true) || !ovp_limiter.bus_tripped())
    {
      throw std::runtime_error("Expected instant Scheme A over-voltage trip above 33.8 V");
    }
    CheckNear(ovp_limiter.last_telemetry().voltage_v, 0.0, 1e-9, "ovp tripped voltage_v == 0");
    if (ovp_limiter.last_telemetry().trip_reason != "regen_overvoltage" ||
        ovp_limiter.last_telemetry().pre_trip_voltage_v <= 33.8)
    {
      throw std::runtime_error("Expected trip_reason=regen_overvoltage with pre_trip_voltage_v > 33.8 V");
    }

    // 3g. Scheme A sustained regen trip (>10 A for 50 consecutive 2ms substeps) + per-motor & limit telemetry
    param::MotorCurveConfig sustain_cfg = sag036_cfg;
    sustain_cfg.bus_voltage_v = 28.8;  // stays ~29.6 V < 33.8 V OVP
    MotorCurveLimiter sustain_limiter = MotorCurveLimiter::FromModel(m.get(), sustain_cfg);
    mj_resetData(m.get(), d.get());
    for (const auto& spec : sustain_limiter.specs())
    {
      if (spec.jnt_limited && spec.qpos_adr >= 0)
      {
        d->qpos[spec.qpos_adr] = 0.5 * (spec.jnt_range_lo + spec.jnt_range_hi);
      }
    }
    const int probe_qpos = sustain_limiter.specs()[2].qpos_adr;
    const double probe_mid =
        0.5 * (sustain_limiter.specs()[2].jnt_range_lo + sustain_limiter.specs()[2].jnt_range_hi);
    const double probe_hi = sustain_limiter.specs()[2].jnt_range_hi;
    for (int step = 1; step <= 49; ++step)
    {
      d->qpos[probe_qpos] = (step == 10) ? (probe_hi + 0.03) : probe_mid;
      for (int idx : {2, 5, 8, 11})
      {
        d->qvel[sustain_limiter.specs()[idx].dof_adr] = 12.0;
        d->ctrl[idx] = -20.0 / sustain_limiter.specs()[idx].gear;
      }
      if (sustain_limiter.Apply(d.get(), 0.002, true) || sustain_limiter.bus_tripped())
      {
        throw std::runtime_error("Must not trip sustained regen before 50 consecutive substeps");
      }
      if (sustain_limiter.last_telemetry().regen_overcurrent_substeps != step)
      {
        throw std::runtime_error("Unexpected regen_overcurrent_substeps count before 50");
      }
    }
    CheckNear(sustain_limiter.last_telemetry().max_limit_penetration_rad, 0.03, 1e-6,
              "max_limit_penetration_rad");
    if (!sustain_limiter.last_telemetry().has_limit_clearance)
    {
      throw std::runtime_error("Expected has_limit_clearance=true for limited Go2 joints");
    }
    CheckNear(sustain_limiter.last_telemetry().min_limit_clearance_rad, -0.03, 1e-6,
              "min_limit_clearance_rad");
    if (sustain_limiter.last_telemetry().step_min_limit_clearance_rad <= 0.5)
    {
      throw std::runtime_error("Expected positive interior step_min_limit_clearance_rad at mid-range");
    }
    CheckNear(sustain_limiter.last_telemetry().limit_violation_rate, 1.0 / 49.0, 1e-6,
              "limit_violation_rate");
    // Step 50 resets regen streak to 0 when load drops below 15 A
    for (const auto& spec : sustain_limiter.specs())
    {
      d->qvel[spec.dof_adr] = 0.0;
      d->ctrl[spec.actuator_id] = 0.0;
    }
    if (sustain_limiter.Apply(d.get(), 0.002, true) ||
        sustain_limiter.last_telemetry().regen_overcurrent_substeps != 0)
    {
      throw std::runtime_error("Expected sub-threshold step to reset sustained regen counter");
    }
    // Now run 50 consecutive steps -> trips cleanly on step 50
    for (int step = 1; step <= 49; ++step)
    {
      for (int idx : {2, 5, 8, 11})
      {
        d->qvel[sustain_limiter.specs()[idx].dof_adr] = 12.0;
        d->ctrl[idx] = -20.0 / sustain_limiter.specs()[idx].gear;
      }
      if (sustain_limiter.Apply(d.get(), 0.002, true))
      {
        throw std::runtime_error("Unexpected early sustained regen trip");
      }
    }
    for (int idx : {2, 5, 8, 11})
    {
      d->qvel[sustain_limiter.specs()[idx].dof_adr] = 12.0;
      d->ctrl[idx] = -20.0 / sustain_limiter.specs()[idx].gear;
    }
    if (!sustain_limiter.Apply(d.get(), 0.002, true) || !sustain_limiter.bus_tripped() ||
        sustain_limiter.last_telemetry().trip_reason != "regen_sustained_current")
    {
      throw std::runtime_error("Expected step 50 to trigger regen_sustained_current trip");
    }
  }
}

void TestTrampolineVfsAssembly(const std::filesystem::path& trampoline_scene_path)
{
  auto load_bed = [&](const std::string& bed_arg) {
    const param::Go2BedSpec spec = param::ResolveGo2Bed(bed_arg);
    const std::string xml = param::BuildGo2TrampolineSceneXml(trampoline_scene_path, spec);
    param::ScopedMjVfs vfs;
    vfs.AddBuffer(trampoline_scene_path.string(), xml);
    char error[2048]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
        mj_loadXML(trampoline_scene_path.c_str(), vfs.get(), error, sizeof(error)), mj_deleteModel);
    if (!m)
    {
      throw std::runtime_error(
          "VFS mj_loadXML failed for '" + bed_arg + "': " + std::string(error));
    }
    return m;
  };
  auto check_foot_tc = [&](const mjModel* m, double expected_tc, const char* label) {
    const int gid = mj_name2id(m, mjOBJ_GEOM, "FL");
    if (gid < 0)
    {
      throw std::runtime_error(std::string(label) + ": FL geom not found");
    }
    CheckNear(m->geom_solref[gid * 2], expected_tc, 1e-9, label);
  };
  auto check_hip_limit = [&](const mjModel* m, double expected_abs_rad, const char* label) {
    for (const char* leg : {"FL", "FR", "RL", "RR"})
    {
      const std::string jname = std::string(leg) + "_hip_joint";
      const int jid = mj_name2id(m, mjOBJ_JOINT, jname.c_str());
      if (jid < 0)
      {
        throw std::runtime_error(std::string(label) + ": " + jname + " not found");
      }
      CheckNear(m->jnt_range[jid * 2], -expected_abs_rad, 1e-5, (std::string(label) + " lo").c_str());
      CheckNear(m->jnt_range[jid * 2 + 1], expected_abs_rad, 1e-5, (std::string(label) + " hi").c_str());
    }
  };

  {
    auto m = load_bed((trampoline_scene_path.parent_path() / "beds/disc3_3x3.xml").string());
    if (m->nflex != 1 || m->neq != 1 || m->opt.ls_iterations != 40)
    {
      throw std::runtime_error("Unexpected bed scene nflex, neq, or ls_iterations");
    }
    check_foot_tc(m.get(), 0.01, "bed scene FL solref tc");
    check_hip_limit(m.get(), 0.83776, "bed scene hip +-48 deg");
  }
  {
    const std::filesystem::path ground_scene_path =
        trampoline_scene_path.parent_path() / "scene.xml";
    const param::Go2BedSpec spec = param::ResolveGo2Bed("ground_001");
    const std::string xml = param::BuildGo2GroundSceneXml(ground_scene_path, spec.robot_xml);
    param::ScopedMjVfs vfs;
    vfs.AddBuffer(ground_scene_path.string(), xml);
    char error[2048]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
        mj_loadXML(ground_scene_path.c_str(), vfs.get(), error, sizeof(error)), mj_deleteModel);
    if (!m)
    {
      throw std::runtime_error("VFS ground_001 mj_loadXML failed: " + std::string(error));
    }
    check_foot_tc(m.get(), 0.01, "ground_001 FL solref tc");
    check_hip_limit(m.get(), 0.83776, "ground_001 hip +-48 deg");
    const int base_geom = mj_name2id(m.get(), mjOBJ_GEOM, "torso");
    if (base_geom >= 0)
    {
      CheckNear(m->geom_solref[base_geom * 2], 0.02, 1e-9, "ground_001 torso solref tc");
    }
  }
}
}  // namespace

void TestMechEfficiency(const std::filesystem::path& scene_path, const std::filesystem::path& config_path)
{
  // Pure formula: eta = 1 is the identity; only motoring (sign(tau) == sign(dq)) is reduced.
  CheckNear(MotorCurveLimiter::ApplyMechEfficiency(10.0, 5.0, 1.0, 0.5), 10.0, 1e-12, "eta=1 identity");
  CheckNear(MotorCurveLimiter::ApplyMechEfficiency(10.0, 0.0, 0.8, 0.5), 10.0, 1e-12, "static hold");
  CheckNear(MotorCurveLimiter::ApplyMechEfficiency(10.0, -5.0, 0.8, 0.5), 10.0, 1e-12, "braking");
  CheckNear(MotorCurveLimiter::ApplyMechEfficiency(-10.0, 5.0, 0.8, 0.5), -10.0, 1e-12, "braking neg");
  CheckNear(MotorCurveLimiter::ApplyMechEfficiency(10.0, 5.0, 0.8, 0.5),
            10.0 * (1.0 - 0.2 * std::tanh(10.0)), 1e-12, "motoring fast");
  CheckNear(MotorCurveLimiter::ApplyMechEfficiency(-10.0, -0.25, 0.8, 0.5),
            -10.0 * (1.0 - 0.2 * std::tanh(0.5)), 1e-12, "motoring slow neg");

  // In the limiter: the joint torque written to ctrl is reduced, the bus current is not.
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(scene_path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!m)
  {
    throw std::runtime_error(std::string("mj_loadXML failed: ") + error);
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
  param::config = param::SimulationConfig{};
  param::config.load_from_yaml(config_path, std::nullopt, std::nullopt);
  param::MotorCurveConfig cfg = param::config.motor_curve;
  cfg.bus_limit.enabled = true;
  cfg.bus_limit.action = "trip";
  cfg.bus_limit.max_current_a = 200.0;  // high enough not to trip; R_batt * I < V_bus
  cfg.bus_limit.instant_max_current_a = 0.0;
  cfg.bus_limit.max_voltage_v = 100.0;
  cfg.bus_limit.max_regen_current_a = 200.0;
  cfg.bus_limit.battery_internal_resistance_ohm = 0.036;
  double current[2]{};
  std::vector<double> ctrl[2];
  const double etas[2] = {1.0, 0.8};
  for (int k = 0; k < 2; ++k)
  {
    cfg.eta_mech = etas[k];
    MotorCurveLimiter lim = MotorCurveLimiter::FromModel(m.get(), cfg);
    CheckNear(lim.eta_mech(), etas[k], 1e-12, "eta_mech plumbed");
    mj_resetData(m.get(), d.get());
    int j = 0;
    for (const auto& spec : lim.specs())
    {
      const double sgn = (j % 3 == 0) ? -1.0 : 1.0;  // mix of motoring and braking joints
      d->qvel[spec.dof_adr] = 3.0 * ((j % 2 == 0) ? 1.0 : -1.0);
      d->ctrl[spec.actuator_id] = sgn * 0.5 * spec.effort_limit / spec.gear;
      ++j;
    }
    lim.Apply(d.get(), 0.002);
    current[k] = lim.last_telemetry().total_current_a;
    for (const auto& spec : lim.specs())
    {
      ctrl[k].push_back(d->ctrl[spec.actuator_id] * spec.gear);
    }
  }
  CheckNear(current[1], current[0], 1e-9, "bus current independent of eta");
  for (std::size_t i = 0; i < ctrl[0].size(); ++i)
  {
    const double dq = 3.0 * ((i % 2 == 0) ? 1.0 : -1.0);
    CheckNear(ctrl[1][i], MotorCurveLimiter::ApplyMechEfficiency(ctrl[0][i], dq, 0.8, 0.5), 1e-9,
              "joint torque = eta(motor torque)");
  }
}

int main(int argc, char** argv)
{
  if (argc < 3)
  {
    std::fprintf(stderr, "Usage: %s <go2_scene.xml> <go2.yaml>\n", argv[0]);
    return 2;
  }
  try
  {
    TestYamlLoading(argv[2]);
    TestReferenceEnvelopePoints();
    TestMujocoStepConsistency(argv[1], argv[2]);
    TestBusLimitTripAndClamp(argv[1], argv[2]);
    TestMechEfficiency(argv[1], argv[2]);
    TestTrampolineVfsAssembly(std::filesystem::path(argv[1]).parent_path() / "scene_trampoline.xml");
    std::printf("PASS motor_curve_test (%s, %s)\n", argv[1], argv[2]);
    return 0;
  }
  catch (const std::exception& exc)
  {
    std::fprintf(stderr, "FAIL motor_curve_test: %s\n", exc.what());
    return 1;
  }
}
