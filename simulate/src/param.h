#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <map>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include <boost/program_options.hpp>
#include <yaml-cpp/yaml.h>

#include "scene_builder.h"

namespace param
{

// The camera profile catalog is a shared calibration asset, not a task file.
// Look next to the selected config first (installed layout), then one level up
// (source layout: simulate/config/<task>.yaml + simulate/camera_profiles.yaml).
inline std::filesystem::path FindCameraProfiles(
    const std::filesystem::path& config_file)
{
    const auto directory = config_file.parent_path();
    for (const auto& candidate : {directory / "camera_profiles.yaml",
                                  directory.parent_path() / "camera_profiles.yaml"})
    {
        std::error_code error;
        if (std::filesystem::is_regular_file(candidate, error))
        {
            return candidate;
        }
    }
    throw std::runtime_error(
        "camera_profiles.yaml not found next to " + config_file.string() +
        " or in its parent directory");
}

struct CameraMountConfig
{
    std::array<double, 3> position_m{};
    std::array<double, 3> rpy_rad{};
};

struct CameraIntrinsics
{
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::string distortion_model;
    std::array<double, 5> distortion{};
};

struct CameraProfile
{
    int width = 0;
    int height = 0;
    double fps = 0.0;
    double depth_scale_m = 0.0;
    CameraIntrinsics intrinsics;
};

struct CameraRosConfig
{
    std::string camera_link_frame_id;
    std::string depth_frame_id;
    std::string optical_frame_id;
    std::string depth_topic;
    std::string camera_info_topic;
};

struct DepthCameraConfig
{
    bool enabled = false;
    bool exclude_self = false;
    std::string camera_name;
    std::string parent_frame;
    CameraMountConfig mount;
    std::string model;
    std::string profile_name;
    // Inline simulation noise model; an undefined node publishes clean depth.
    YAML::Node noise;
    CameraProfile profile;
    CameraRosConfig ros;
};

struct MotorGroupCurveConfig
{
    double effort_limit = 0.0;
    double saturation_effort = 0.0;
    double velocity_limit = 0.0;
    double kt = 0.0;
};

// What becomes of a commanded kd at a joint, as a factor that depends on its angle. The ankles and the
// waist of G1 have two motors behind linkages each, and their damping is not the kd of the command.
struct DampingScale
{
    double offset = 1.0;
    double slope = 0.0;              // per rad
    double range_lo = -HUGE_VAL;     // outside of the range the factor stays what it is at its ends
    double range_hi = HUGE_VAL;

    double operator()(double angle) const
    {
        return slope == 0.0 ? offset : offset + slope * std::clamp(angle, range_lo, range_hi);
    }
};

// One joint of the "drive_brake" mode, as the training repositories model it.
struct MotorJointCurveConfig
{
    double drive_torque = 0.0;       // with the motion: constant up to full_torque_speed, ...
    double full_torque_speed = 0.0;
    double no_load_speed = 0.0;      // ... then falling linearly to zero here
    double brake_torque = 0.0;       // against the motion, at any speed
    double loss_coefficient = 0.0;   // heat over squared torque: resistance / kt^2, W/(N m)^2
    DampingScale damping_scale;
};

struct BusLimitConfig
{
    bool enabled = false;
    std::string action = "trip";          // "trip" or "clamp"
    double max_current_a = 85.0;
    double trip_duration_s = 0.0;         // Sustained over-current duration (0.0 = instant; Go2 BMS = 0.10 s)
    double instant_max_current_a = 0.0;   // Optional zero-delay hard cap (0.0 = disabled; Go2 BMS = 105.0 A)
    double max_voltage_v = 33.8;          // Over-voltage trip at the terminals
    double max_regen_current_a = 15.0;    // Sustained charging limit (Go2: 10 A)
    int regen_trip_substeps = 50;         // 50 steps of 2 ms = 0.10 s
    double idle_power_w = 45.0;           // Go2: main board about 21 W, computer dock about 24 W
    double board_idle_power_w = 21.0;     // Main board only, as in /lowstate.power_a
    double motor_r_eq_ohm = 0.2290;       // Equivalent winding resistance, fitted to recordings
    double drive_efficiency = 1.0;
    double regen_efficiency = 1.0;
    double battery_internal_resistance_ohm = 0.0;
};

struct MotorCurveConfig
{
    bool enabled = false;
    bool override_xml_ctrlrange = false;
    std::string mode = "dc_motor";
    double nominal_voltage_v = 28.8;
    double bus_voltage_v = 28.8;
    MotorGroupCurveConfig hip_thigh{23.70, 66.33, 34.64, 0.63895};
    MotorGroupCurveConfig calf{45.43, 127.15, 18.07, 1.2248};
    // Used instead of the two groups by the "drive_brake" mode; keyed by joint name.
    std::map<std::string, MotorJointCurveConfig> joints;
    BusLimitConfig bus_limit;
    // Positive-work mechanical transmission efficiency (gearbox + bearings):
    //   tau_joint = tau_motor * (1 + (eta_mech - 1) * max(0, tanh(sign(tau_motor) * dq / eta_vel_scale)))
    // Only positive (motoring) work is reduced; static holding and braking stay at 100 %.
    // The electrical model keeps using the motor-side torque. 1.0 = disabled (backward compatible);
    // values near 0.8 are estimates.
    double eta_mech = 1.0;
    double eta_vel_scale = 0.5;
};

inline void load_motor_group_curve_yaml(
    const YAML::Node& node, MotorGroupCurveConfig& group, const std::string& field_name)
{
    if (!node)
    {
        return;
    }
    if (!node.IsMap())
    {
        throw std::runtime_error(field_name + " must be a YAML map");
    }
    if (node["effort_limit"])
    {
        group.effort_limit = node["effort_limit"].as<double>();
    }
    if (node["saturation_effort"])
    {
        group.saturation_effort = node["saturation_effort"].as<double>();
    }
    if (node["velocity_limit"])
    {
        group.velocity_limit = node["velocity_limit"].as<double>();
    }
    if (node["kt"])
    {
        group.kt = node["kt"].as<double>();
    }
}

inline void load_bus_limit_yaml(const YAML::Node& node, BusLimitConfig& bus)
{
    if (!node)
    {
        return;
    }
    if (!node.IsMap())
    {
        throw std::runtime_error("motor_curve.bus_limit must be a YAML map");
    }
    if (node["enabled"])
    {
        bus.enabled = node["enabled"].as<bool>();
    }
    if (node["action"])
    {
        bus.action = node["action"].as<std::string>();
    }
    if (node["max_current_a"])
    {
        bus.max_current_a = node["max_current_a"].as<double>();
    }
    if (node["trip_duration_s"])
    {
        bus.trip_duration_s = node["trip_duration_s"].as<double>();
    }
    if (node["instant_max_current_a"])
    {
        bus.instant_max_current_a = node["instant_max_current_a"].as<double>();
    }
    if (node["max_voltage_v"])
    {
        bus.max_voltage_v = node["max_voltage_v"].as<double>();
    }
    if (node["max_regen_current_a"])
    {
        bus.max_regen_current_a = node["max_regen_current_a"].as<double>();
    }
    if (node["regen_trip_substeps"])
    {
        bus.regen_trip_substeps = node["regen_trip_substeps"].as<int>();
    }
    if (node["idle_power_w"])
    {
        bus.idle_power_w = node["idle_power_w"].as<double>();
    }
    if (node["board_idle_power_w"])
    {
        bus.board_idle_power_w = node["board_idle_power_w"].as<double>();
    }
    if (node["motor_r_eq_ohm"])
    {
        bus.motor_r_eq_ohm = node["motor_r_eq_ohm"].as<double>();
    }
    if (node["drive_efficiency"])
    {
        bus.drive_efficiency = node["drive_efficiency"].as<double>();
    }
    if (node["regen_efficiency"])
    {
        bus.regen_efficiency = node["regen_efficiency"].as<double>();
    }
    if (node["battery_internal_resistance_ohm"])
    {
        bus.battery_internal_resistance_ohm =
            node["battery_internal_resistance_ohm"].as<double>();
    }
}

// `motors_file` is read first, relative to `base_dir`, so the other keys override it.
inline void load_motor_curve_yaml(
    const YAML::Node& node, MotorCurveConfig& curve, const std::filesystem::path& base_dir = {})
{
    if (!node)
    {
        return;
    }
    if (!node.IsMap())
    {
        throw std::runtime_error("motor_curve must be a YAML map");
    }
    if (node["motors_file"])
    {
        const auto file = base_dir / node["motors_file"].as<std::string>();
        load_motor_curve_yaml(YAML::LoadFile(file.string()), curve, file.parent_path());
    }
    if (node["joints"])
    {
        curve.joints.clear();
        for (const auto& item : node["joints"])
        {
            const YAML::Node& joint = item.second;
            DampingScale damping;
            if (const YAML::Node scale = joint["damping_scale"])
            {
                damping.offset = scale["offset"].as<double>();
                damping.slope = scale["slope"].as<double>();
                if (const YAML::Node range = scale["range"]; range && !range.IsNull())
                {
                    damping.range_lo = range[0].as<double>();
                    damping.range_hi = range[1].as<double>();
                }
            }
            curve.joints[item.first.as<std::string>()] = {
                joint["drive_torque"].as<double>(), joint["full_torque_speed"].as<double>(),
                joint["no_load_speed"].as<double>(), joint["brake_torque"].as<double>(),
                joint["loss_coefficient"].as<double>(), damping};
        }
    }
    if (node["enabled"])
    {
        curve.enabled = node["enabled"].as<bool>();
    }
    if (node["override_xml_ctrlrange"])
    {
        curve.override_xml_ctrlrange = node["override_xml_ctrlrange"].as<bool>();
    }
    if (node["mode"])
    {
        curve.mode = node["mode"].as<std::string>();
    }
    if (node["nominal_voltage_v"])
    {
        curve.nominal_voltage_v = node["nominal_voltage_v"].as<double>();
    }
    if (node["bus_voltage_v"])
    {
        curve.bus_voltage_v = node["bus_voltage_v"].as<double>();
    }
    if (node["hip_thigh"])
    {
        load_motor_group_curve_yaml(node["hip_thigh"], curve.hip_thigh, "motor_curve.hip_thigh");
    }
    if (node["calf"])
    {
        load_motor_group_curve_yaml(node["calf"], curve.calf, "motor_curve.calf");
    }
    if (node["eta_mech"])
    {
        curve.eta_mech = node["eta_mech"].as<double>();
    }
    if (node["eta_vel_scale"])
    {
        curve.eta_vel_scale = node["eta_vel_scale"].as<double>();
    }
    if (node["bus_limit"])
    {
        load_bus_limit_yaml(node["bus_limit"], curve.bus_limit);
    }
}

inline void validate_motor_group_curve(
    const MotorGroupCurveConfig& group, const std::string& field_name)
{
    if (!std::isfinite(group.effort_limit) || group.effort_limit <= 0.0 ||
        !std::isfinite(group.saturation_effort) || group.saturation_effort < group.effort_limit ||
        !std::isfinite(group.velocity_limit) || group.velocity_limit <= 0.0 ||
        !std::isfinite(group.kt) || group.kt < 0.0)
    {
        throw std::runtime_error(
            field_name + " must have finite positive limits, kt >= 0, and saturation_effort >= effort_limit");
    }
}

inline void validate_bus_limit_config(const MotorCurveConfig& curve)
{
    const auto& bus = curve.bus_limit;
    if (bus.action != "trip" && bus.action != "clamp")
    {
        throw std::runtime_error("motor_curve.bus_limit.action must be 'trip' or 'clamp'");
    }
    if (!std::isfinite(bus.max_current_a) || bus.max_current_a <= 0.0)
    {
        throw std::runtime_error("motor_curve.bus_limit.max_current_a must be finite and positive");
    }
    if (!std::isfinite(bus.instant_max_current_a) || bus.instant_max_current_a < 0.0 ||
        (bus.instant_max_current_a > 0.0 && bus.instant_max_current_a < bus.max_current_a))
    {
        throw std::runtime_error(
            "motor_curve.bus_limit.instant_max_current_a must be 0 (disabled) or >= max_current_a");
    }
    if (!std::isfinite(bus.max_voltage_v) || bus.max_voltage_v <= 1.0)
    {
        throw std::runtime_error("motor_curve.bus_limit.max_voltage_v must be finite and > 1.0 V");
    }
    if (!std::isfinite(bus.max_regen_current_a) || bus.max_regen_current_a <= 0.0 ||
        bus.regen_trip_substeps < 1)
    {
        throw std::runtime_error(
            "motor_curve.bus_limit.max_regen_current_a must be > 0 and regen_trip_substeps >= 1");
    }
    if (!std::isfinite(bus.trip_duration_s) || bus.trip_duration_s < 0.0 ||
        !std::isfinite(bus.idle_power_w) || bus.idle_power_w < 0.0 ||
        !std::isfinite(bus.board_idle_power_w) || bus.board_idle_power_w < 0.0 ||
        !std::isfinite(bus.motor_r_eq_ohm) || bus.motor_r_eq_ohm < 0.0 ||
        !std::isfinite(bus.battery_internal_resistance_ohm) ||
        bus.battery_internal_resistance_ohm < 0.0)
    {
        throw std::runtime_error(
            "motor_curve.bus_limit duration, idle powers, and resistances must be finite and non-negative");
    }
    if (!std::isfinite(bus.drive_efficiency) || bus.drive_efficiency <= 0.0 ||
        bus.drive_efficiency > 1.0)
    {
        throw std::runtime_error("motor_curve.bus_limit.drive_efficiency must lie in (0, 1]");
    }
    if (!std::isfinite(bus.regen_efficiency) || bus.regen_efficiency < 0.0 ||
        bus.regen_efficiency > 1.0)
    {
        throw std::runtime_error("motor_curve.bus_limit.regen_efficiency must lie in [0, 1]");
    }
    if (curve.enabled && bus.enabled)
    {
        if (curve.mode != "drive_brake" && (curve.hip_thigh.kt <= 0.0 || curve.calf.kt <= 0.0))
        {
            throw std::runtime_error(
                "motor_curve.hip_thigh.kt and motor_curve.calf.kt must be positive when bus_limit.enabled=true");
        }
        if (bus.battery_internal_resistance_ohm > 0.0 &&
            (curve.bus_voltage_v - bus.battery_internal_resistance_ohm * bus.max_current_a) <= 1.0)
        {
            throw std::runtime_error(
                "motor_curve.bus_limit battery internal resistance exceeds bus_voltage_v at max_current_a");
        }
    }
}

inline void validate_motor_curve_config(const MotorCurveConfig& curve)
{
    if (curve.mode != "dc_motor" && curve.mode != "motoring_only" && curve.mode != "drive_brake")
    {
        throw std::runtime_error("motor_curve.mode must be 'dc_motor', 'motoring_only' or 'drive_brake'");
    }
    if (curve.enabled && curve.mode == "drive_brake" && curve.joints.empty())
    {
        throw std::runtime_error("motor_curve.mode 'drive_brake' needs motors_file or joints");
    }
    for (const auto& [name, joint] : curve.joints)
    {
        if (!(joint.drive_torque > 0.0) || !(joint.brake_torque > 0.0) ||
            !(joint.full_torque_speed > 0.0) || !(joint.no_load_speed > joint.full_torque_speed) ||
            !(joint.loss_coefficient >= 0.0) || !std::isfinite(joint.drive_torque + joint.brake_torque +
                joint.no_load_speed + joint.loss_coefficient))
        {
            throw std::runtime_error("motor_curve.joints." + name + " has invalid values");
        }
        const DampingScale& damping = joint.damping_scale;
        if (!(damping.range_lo < damping.range_hi) || !(damping(-HUGE_VAL) >= 0.0) ||
            !(damping(HUGE_VAL) >= 0.0) || !std::isfinite(damping(-HUGE_VAL) + damping(HUGE_VAL)))
        {
            throw std::runtime_error("motor_curve.joints." + name + ".damping_scale has invalid values");
        }
    }
    if (!std::isfinite(curve.nominal_voltage_v) || curve.nominal_voltage_v <= 0.0 ||
        !std::isfinite(curve.bus_voltage_v) || curve.bus_voltage_v <= 0.0)
    {
        throw std::runtime_error("motor_curve voltages must be finite and positive");
    }
    if (!std::isfinite(curve.eta_mech) || curve.eta_mech <= 0.0 || curve.eta_mech > 1.0)
    {
        throw std::runtime_error("motor_curve.eta_mech must lie in (0, 1]");
    }
    if (!std::isfinite(curve.eta_vel_scale) || curve.eta_vel_scale <= 0.0)
    {
        throw std::runtime_error("motor_curve.eta_vel_scale must be finite and positive");
    }
    validate_motor_group_curve(curve.hip_thigh, "motor_curve.hip_thigh");
    validate_motor_group_curve(curve.calf, "motor_curve.calf");
    validate_bus_limit_config(curve);
}

inline void ApplyMotorBoost(
    MotorCurveConfig& curve,
    const MotorGroupCurveConfig& base_hip_thigh,
    const MotorGroupCurveConfig& base_calf)
{
    if (curve.mode == "drive_brake")
    {
        throw std::runtime_error("boost supports only the hip_thigh and calf groups");
    }
    curve.enabled = true;
    curve.override_xml_ctrlrange = true;
    curve.hip_thigh.effort_limit = 2.0 * base_hip_thigh.effort_limit;
    curve.hip_thigh.saturation_effort = 2.0 * base_hip_thigh.saturation_effort;
    curve.hip_thigh.velocity_limit = 2.0 * base_hip_thigh.velocity_limit;
    curve.hip_thigh.kt = base_hip_thigh.kt;
    curve.calf.effort_limit = 2.0 * base_calf.effort_limit;
    curve.calf.saturation_effort = 2.0 * base_calf.saturation_effort;
    curve.calf.velocity_limit = 2.0 * base_calf.velocity_limit;
    curve.calf.kt = base_calf.kt;
    curve.bus_limit.enabled = false;
    curve.bus_limit.battery_internal_resistance_ohm = 0.0;
}

template <std::size_t N>
std::array<double, N> read_array(const YAML::Node& node, const std::string& field_name)
{
    if (!node || !node.IsSequence() || node.size() != N)
    {
        throw std::runtime_error(field_name + " must contain exactly " + std::to_string(N) + " values");
    }

    std::array<double, N> values{};
    for (std::size_t i = 0; i < N; ++i)
    {
        values[i] = node[i].as<double>();
        if (!std::isfinite(values[i]))
        {
            throw std::runtime_error(field_name + " contains a non-finite value");
        }
    }
    return values;
}

// Opt-in evaluation-only aerial disturbance, selected with --aerial-disturbance <spec.yaml>.
// Without that flag nothing is constructed and no physics code path changes.
//
// One pure angular impulse (a couple: no net force, so the centre-of-mass path is untouched) acts
// on `body` the first time, after /start_episode, that the robot has touched nothing but itself for
// `airborne_delay_s` while `body` spins faster than `min_spin_rate_rad_s`. The impulse is spread
// over round(duration_s / timestep) physics steps as a constant torque in `frame` ("body": turns
// with the body; "world": fixed in space) and is cut short if the robot touches the environment
// again. At most one impulse per episode; /reset_episode re-arms it. There is no randomness.
//
// It is a sim2sim stress diagnostic, not a model of a calibrated physical effect: it never changes
// the robot, bed, solver, timestep or motor model. Every numeric value, including the sanity caps
// below, is an estimate.
struct AerialDisturbanceConfig
{
    bool enabled = false;
    std::string label;                  // free text echoed in the simulator log
    std::string body = "base_link";
    std::string frame = "body";         // "body" or "world"
    std::array<double, 3> angular_impulse_nms{};
    double duration_s = 0.02;
    double airborne_delay_s = 0.02;
    double min_spin_rate_rad_s = 6.0;
    double contact_force_threshold_n = 1.0;
};

inline constexpr double kAerialDisturbanceMaxImpulseNms = 20.0;
inline constexpr double kAerialDisturbanceMaxDurationS = 0.2;
inline constexpr double kAerialDisturbanceMaxAirborneDelayS = 2.0;

inline void validate_aerial_disturbance_config(const AerialDisturbanceConfig& cfg)
{
    const auto is_name = [](const std::string& text) {
        return text.size() <= 64 && std::all_of(text.begin(), text.end(), [](unsigned char ch) {
            return std::isalnum(ch) || ch == '_' || ch == '-' || ch == '.' || ch == '+';
        });
    };
    if (!is_name(cfg.label) || cfg.body.empty() || !is_name(cfg.body))
    {
        throw std::runtime_error(
            "aerial_disturbance.label and .body may only use [A-Za-z0-9_.+-] (at most 64 characters; body non-empty)");
    }
    if (cfg.frame != "body" && cfg.frame != "world")
    {
        throw std::runtime_error("aerial_disturbance.frame must be 'body' or 'world'");
    }
    double norm_sq = 0.0;
    for (const double value : cfg.angular_impulse_nms)
    {
        if (!std::isfinite(value))
        {
            throw std::runtime_error("aerial_disturbance.angular_impulse_nms contains a non-finite value");
        }
        norm_sq += value * value;
    }
    const double norm = std::sqrt(norm_sq);
    if (norm > kAerialDisturbanceMaxImpulseNms || (cfg.enabled && norm <= 0.0))
    {
        throw std::runtime_error(
            "aerial_disturbance.angular_impulse_nms must be non-zero when enabled and at most " +
            std::to_string(kAerialDisturbanceMaxImpulseNms) + " N m s");
    }
    if (!std::isfinite(cfg.duration_s) || cfg.duration_s <= 0.0 ||
        cfg.duration_s > kAerialDisturbanceMaxDurationS)
    {
        throw std::runtime_error(
            "aerial_disturbance.duration_s must lie in (0, " +
            std::to_string(kAerialDisturbanceMaxDurationS) + "] s");
    }
    if (!std::isfinite(cfg.airborne_delay_s) || cfg.airborne_delay_s < 0.0 ||
        cfg.airborne_delay_s > kAerialDisturbanceMaxAirborneDelayS)
    {
        throw std::runtime_error(
            "aerial_disturbance.airborne_delay_s must lie in [0, " +
            std::to_string(kAerialDisturbanceMaxAirborneDelayS) + "] s");
    }
    if (!std::isfinite(cfg.min_spin_rate_rad_s) || cfg.min_spin_rate_rad_s < 0.0 ||
        !std::isfinite(cfg.contact_force_threshold_n) || cfg.contact_force_threshold_n < 0.0)
    {
        throw std::runtime_error(
            "aerial_disturbance.min_spin_rate_rad_s and .contact_force_threshold_n must be finite and non-negative");
    }
}

// Strict: `enabled` is required and unknown keys are rejected, so a typo cannot silently fall back
// to a default.
inline void load_aerial_disturbance_yaml(const YAML::Node& node, AerialDisturbanceConfig& cfg)
{
    if (!node || !node.IsMap())
    {
        throw std::runtime_error("aerial_disturbance must be a YAML map");
    }
    static constexpr std::array<const char*, 9> kKeys{
        "enabled", "label", "body", "frame", "angular_impulse_nms", "duration_s",
        "airborne_delay_s", "min_spin_rate_rad_s", "contact_force_threshold_n"};
    for (const auto& item : node)
    {
        const std::string key = item.first.as<std::string>();
        if (std::none_of(kKeys.begin(), kKeys.end(), [&key](const char* known) { return key == known; }))
        {
            throw std::runtime_error("aerial_disturbance: unknown key '" + key + "'");
        }
    }
    if (!node["enabled"])
    {
        throw std::runtime_error("aerial_disturbance.enabled is required");
    }
    AerialDisturbanceConfig loaded;
    loaded.enabled = node["enabled"].as<bool>();
    if (node["label"]) loaded.label = node["label"].as<std::string>();
    if (node["body"]) loaded.body = node["body"].as<std::string>();
    if (node["frame"]) loaded.frame = node["frame"].as<std::string>();
    if (node["angular_impulse_nms"])
    {
        loaded.angular_impulse_nms =
            read_array<3>(node["angular_impulse_nms"], "aerial_disturbance.angular_impulse_nms");
    }
    if (node["duration_s"]) loaded.duration_s = node["duration_s"].as<double>();
    if (node["airborne_delay_s"]) loaded.airborne_delay_s = node["airborne_delay_s"].as<double>();
    if (node["min_spin_rate_rad_s"]) loaded.min_spin_rate_rad_s = node["min_spin_rate_rad_s"].as<double>();
    if (node["contact_force_threshold_n"])
    {
        loaded.contact_force_threshold_n = node["contact_force_threshold_n"].as<double>();
    }
    validate_aerial_disturbance_config(loaded);
    cfg = loaded;
}

inline struct SimulationConfig
{
    std::string robot;
    std::filesystem::path robot_xml;  // empty: robots/<robot>/<robot>.xml
    std::string scene;                // a name in scenes/ or a path to an .xml file
    std::string scene_without_bed;
    std::filesystem::path scene_xml;
    std::filesystem::path model;      // a complete MJCF file; replaces robot, scene and bed
    std::string bed;
    std::filesystem::path bed_xml;
    bool boost = false;

    void ApplyBed(const std::string& bed_value, const std::filesystem::path& base_dir)
    {
        bed_xml = ResolveBed(bed_value, base_dir);
        bed = bed_value;
        scene = bed_xml.empty() ? scene_without_bed : kBedScene;
    }

    void SetScene(const std::string& value)
    {
        scene = scene_without_bed = value;
        ClearBed();
    }

    // Turns the names into files of `share_directory`.
    void ResolveModel(const std::filesystem::path& share_directory)
    {
        if (!model.empty())
        {
            return;
        }
        if (robot_xml.is_relative())
        {
            robot_xml = share_directory / "robots" / robot /
                        (robot_xml.empty() ? std::filesystem::path(robot + ".xml") : robot_xml);
        }
        scene_xml = std::filesystem::path(scene).extension() == ".xml"
                        ? std::filesystem::absolute(scene)
                        : share_directory / "scenes" / (scene + ".xml");
        for (const auto& file : {robot_xml, scene_xml})
        {
            if (!std::filesystem::is_regular_file(file))
            {
                throw std::runtime_error("No such robot or scene: " + file.string());
            }
        }
        BuildSceneXml(robot_xml, scene_xml, bed_xml);  // fail before the window opens
    }

    void ClearBed()
    {
        bed.clear();
        bed_xml.clear();
    }

    int use_joystick;
    std::string joystick_type;
    std::string joystick_device;
    int joystick_bits;

    int print_scene_information;

    int enable_elastic_band;
    int band_attached_link = 0;
    // Eval-only elastic band schedule (opt-in through the eval overlay `elastic_band:` map):
    // each /reset_episode re-enables the band at `reset_length`; /start_episode ramps the band
    // force linearly to zero over `release_s` seconds of sim time and then disables it.
    std::optional<double> elastic_band_reset_length;
    double elastic_band_release_s = -1.0;

    bool no_viewer = false;
    bool no_joystick = false;
    // "" disables the in-simulator monitor; "beam" selects the bridge monitor.
    std::string episode_monitor;
    bool episode_services = false;
    bool inertial_gt = false;
    double episode_timeout_s = 20.0;
    std::optional<int> max_payload_count;
    std::string payload_mode = "fixed";
    std::int64_t payload_seed = 42;

    MotorCurveConfig motor_curve;
    AerialDisturbanceConfig aerial_disturbance;
    DepthCameraConfig depth_camera;

    std::filesystem::path record_video;
    int record_width = 1280;
    int record_height = 720;
    double record_fps = 50.0;

    void load_from_yaml(const std::filesystem::path& filename,
                        std::optional<bool> depth_camera_override,
                        std::optional<std::filesystem::path> eval_override =
                            std::nullopt,
                        std::optional<std::string> bed_override = std::nullopt,
                        std::optional<bool> boost_override = std::nullopt)
    {
        try
        {
            auto cfg = YAML::LoadFile(filename.string());
            robot = cfg["robot"].as<std::string>();
            if (cfg["robot_scene"])
            {
                throw std::runtime_error("robot_scene is now scene: flat, terrain, bridge or trampoline");
            }
            robot_xml = cfg["robot_xml"].as<std::string>("");
            SetScene(cfg["scene"].as<std::string>());
            if (cfg["bed"])
            {
                const std::string bed_value = cfg["bed"].as<std::string>();
                if (!bed_value.empty())
                {
                    ApplyBed(bed_value, std::filesystem::absolute(filename).parent_path());
                }
            }
            if (cfg["boost"])
            {
                boost = cfg["boost"].as<bool>();
            }
            use_joystick = cfg["use_joystick"].as<int>();
            joystick_type = cfg["joystick_type"].as<std::string>();
            joystick_device = cfg["joystick_device"].as<std::string>();
            joystick_bits = cfg["joystick_bits"].as<int>();
            print_scene_information = cfg["print_scene_information"].as<int>();
            enable_elastic_band = cfg["enable_elastic_band"].as<int>();
            no_viewer = cfg["no_viewer"].as<bool>();
            episode_services = cfg["episode_services"].as<bool>(false);
            inertial_gt = cfg["inertial_gt"].as<bool>(false);
            load_motor_curve_yaml(
                cfg["motor_curve"], motor_curve, std::filesystem::absolute(filename).parent_path());
            // Never read from the robot config or the task overlay: only --aerial-disturbance sets it.
            aerial_disturbance = AerialDisturbanceConfig{};

            // The YAML `eval` field is relative to the config file; a CLI
            // --eval path keeps normal command-line semantics (current dir).
            std::filesystem::path eval_path;
            if (eval_override)
            {
                eval_path = *eval_override;
            }
            else
            {
                eval_path = cfg["eval"].as<std::string>();
                if (!eval_path.empty() && eval_path.is_relative())
                {
                    eval_path = filename.parent_path() / eval_path;
                }
            }
            if (!eval_path.empty())
            {
                const auto eval = YAML::LoadFile(eval_path.string());
                if (eval["scene"])
                {
                    SetScene(eval["scene"].as<std::string>());
                }
                if (eval["bed"])
                {
                    const std::string bed_value = eval["bed"].as<std::string>();
                    if (!bed_value.empty())
                    {
                        ApplyBed(bed_value, std::filesystem::absolute(eval_path).parent_path());
                    }
                    else
                    {
                        ClearBed();
                    }
                }
                if (eval["boost"])
                {
                    boost = eval["boost"].as<bool>();
                }
                // Deprecated boolean alias for episode_monitor: beam.
                if (eval["beam_monitor"].as<bool>(false))
                {
                    episode_monitor = "beam";
                }
                if (eval["episode_monitor"])
                {
                    episode_monitor = eval["episode_monitor"].as<std::string>();
                }
                if (eval["episode_services"])
                {
                    episode_services = eval["episode_services"].as<bool>();
                }
                if (eval["inertial_gt"])
                {
                    inertial_gt = eval["inertial_gt"].as<bool>();
                }
                if (eval["elastic_band"])
                {
                    const YAML::Node band = eval["elastic_band"];
                    if (!band.IsMap())
                    {
                        throw std::runtime_error("eval elastic_band must be a map {reset_length, release_s}");
                    }
                    if (band["reset_length"])
                    {
                        elastic_band_reset_length = band["reset_length"].as<double>();
                    }
                    elastic_band_release_s = band["release_s"].as<double>(-1.0);
                }
                if (eval["episode_timeout_s"])
                {
                    episode_timeout_s = eval["episode_timeout_s"].as<double>();
                }
                if (eval["max_payload_count"])
                {
                    max_payload_count = eval["max_payload_count"].as<int>();
                }
                if (eval["payload_mode"])
                {
                    payload_mode = eval["payload_mode"].as<std::string>();
                }
                if (eval["payload_seed"])
                {
                    payload_seed = eval["payload_seed"].as<std::int64_t>();
                }
                if (eval["motor_curve"])
                {
                    load_motor_curve_yaml(
                        eval["motor_curve"], motor_curve,
                        std::filesystem::absolute(eval_path).parent_path());
                }
                // A task may toggle the camera and its noise model, but the
                // mount, profile, frames and topics stay with the robot config.
                if (eval["depth_camera"])
                {
                    YAML::Node camera = cfg["depth_camera"];
                    if (!camera || !camera.IsMap())
                    {
                        camera = YAML::Node(YAML::NodeType::Map);
                    }
                    for (const auto& item : eval["depth_camera"])
                    {
                        camera[item.first.as<std::string>()] = item.second;
                    }
                    cfg["depth_camera"] = camera;
                }
            }

            const MotorGroupCurveConfig base_hip_thigh = motor_curve.hip_thigh;
            const MotorGroupCurveConfig base_calf = motor_curve.calf;
            if (bed_override && !bed_override->empty())
            {
                ApplyBed(*bed_override, std::filesystem::current_path());
            }
            if (boost_override)
            {
                boost = *boost_override;
            }
            if (boost)
            {
                ApplyMotorBoost(motor_curve, base_hip_thigh, base_calf);
            }

            validate_motor_curve_config(motor_curve);

            YAML::Node camera = cfg["depth_camera"];
            depth_camera.enabled = depth_camera_override
                ? *depth_camera_override : camera["enabled"].as<bool>();
            if (!depth_camera.enabled)
            {
                return;
            }
            // `camera_file`, relative to the robot config, holds the keys that come from legged_models.
            if (camera["camera_file"])
            {
                const auto file = std::filesystem::absolute(filename).parent_path() /
                                  camera["camera_file"].as<std::string>();
                for (const auto& item : YAML::LoadFile(file.string()))
                {
                    const auto key = item.first.as<std::string>();
                    if (key == "noise" && camera[key].IsDefined())
                    {
                        continue; // The robot config or the task replaces the noise.
                    }
                    if (camera[key])
                    {
                        throw std::runtime_error("depth_camera." + key + " is already in " + file.string());
                    }
                    camera[key] = item.second;
                }
            }
            depth_camera.exclude_self = camera["exclude_self"].as<bool>();
            depth_camera.camera_name = camera["camera_name"].as<std::string>();
            depth_camera.parent_frame = camera["parent_frame"].as<std::string>();
            depth_camera.mount.position_m =
                read_array<3>(camera["mount"]["position_m"], "depth_camera.mount.position_m");
            depth_camera.mount.rpy_rad =
                read_array<3>(camera["mount"]["rpy_rad"], "depth_camera.mount.rpy_rad");
            depth_camera.model = camera["sensor"]["model"].as<std::string>();
            // A profile is a name in the catalogue or, from legged_models, the values themselves.
            YAML::Node profile = camera["sensor"]["profile"];
            depth_camera.profile_name =
                profile.IsMap() ? "legged_models" : profile.as<std::string>();
            depth_camera.noise = camera["noise"];
            depth_camera.ros.camera_link_frame_id =
                camera["ros"]["camera_link_frame_id"].as<std::string>();
            depth_camera.ros.depth_frame_id = camera["ros"]["depth_frame_id"].as<std::string>();
            depth_camera.ros.optical_frame_id = camera["ros"]["optical_frame_id"].as<std::string>();
            depth_camera.ros.depth_topic = camera["ros"]["depth_topic"].as<std::string>();
            depth_camera.ros.camera_info_topic = camera["ros"]["camera_info_topic"].as<std::string>();

            if (!profile.IsMap())
            {
                const auto catalog = YAML::LoadFile(FindCameraProfiles(filename).string());
                const auto model = catalog["models"][depth_camera.model];
                if (!model)
                {
                    throw std::runtime_error("unknown depth camera model: " + depth_camera.model);
                }
                profile.reset(model["profiles"][depth_camera.profile_name]);
                if (!profile)
                {
                    throw std::runtime_error(
                        "unknown depth camera profile: " + depth_camera.model + "/" + depth_camera.profile_name);
                }
            }

            depth_camera.profile.width = profile["width"].as<int>();
            depth_camera.profile.height = profile["height"].as<int>();
            depth_camera.profile.fps = profile["fps"].as<double>();
            depth_camera.profile.depth_scale_m = profile["depth_scale_m"].as<double>();
            depth_camera.profile.intrinsics.fx = profile["fx"].as<double>();
            depth_camera.profile.intrinsics.fy = profile["fy"].as<double>();
            depth_camera.profile.intrinsics.cx = profile["cx"].as<double>();
            depth_camera.profile.intrinsics.cy = profile["cy"].as<double>();
            depth_camera.profile.intrinsics.distortion_model = profile["distortion_model"].as<std::string>();
            depth_camera.profile.intrinsics.distortion =
                read_array<5>(profile["distortion"], "camera profile distortion");

            const auto& p = depth_camera.profile;
            if (p.width <= 0 || p.height <= 0 || !std::isfinite(p.fps) || p.fps <= 0.0 ||
                !std::isfinite(p.depth_scale_m) || p.depth_scale_m <= 0.0)
            {
                throw std::runtime_error("depth camera profile has invalid resolution, fps, or depth scale");
            }
            if (!std::isfinite(p.intrinsics.fx) || !std::isfinite(p.intrinsics.fy) ||
                !std::isfinite(p.intrinsics.cx) || !std::isfinite(p.intrinsics.cy) ||
                p.intrinsics.fx <= 0.0 || p.intrinsics.fy <= 0.0 ||
                p.intrinsics.cx < 0.0 || p.intrinsics.cx > p.width ||
                p.intrinsics.cy < 0.0 || p.intrinsics.cy > p.height)
            {
                throw std::runtime_error("depth camera profile has invalid intrinsics");
            }
            if (depth_camera.camera_name.empty() || depth_camera.parent_frame.empty() ||
                depth_camera.ros.camera_link_frame_id.empty() ||
                depth_camera.ros.depth_frame_id.empty() || depth_camera.ros.optical_frame_id.empty() ||
                depth_camera.ros.depth_topic.empty() || depth_camera.ros.camera_info_topic.empty())
            {
                throw std::runtime_error("depth camera names, frame, and topics must not be empty");
            }
            if (depth_camera.parent_frame == depth_camera.ros.camera_link_frame_id ||
                depth_camera.ros.camera_link_frame_id == depth_camera.ros.depth_frame_id ||
                depth_camera.ros.depth_frame_id == depth_camera.ros.optical_frame_id)
            {
                throw std::runtime_error("depth camera TF frames must be distinct");
            }
        }
        catch (const std::exception& e)
        {
            std::cerr << "Failed to load " << filename << ": " << e.what() << '\n';
            std::exit(EXIT_FAILURE);
        }
    }
} config;

/* ---------- Command Line Parameters ---------- */
namespace po = boost::program_options;

// This function must be called at the beginning of main().
inline po::variables_map helper(int argc, char** argv, const std::filesystem::path& default_config)
{
    po::options_description desc("Unitree Mujoco");
    desc.add_options()
        ("help,h", "Show help message")
        ("config", po::value<std::filesystem::path>(), "Simulator YAML configuration file")
        ("eval", po::value<std::filesystem::path>(),
         "Task overlay YAML applied after --config (path relative to the current directory)")
        ("robot,r", po::value<std::string>(&config.robot), "Robot: go2, g1 or r1")
        ("robot-xml", po::value<std::filesystem::path>(),
         "Another model of the robot (default robots/<robot>/<robot>.xml)")
        ("scene,s", po::value<std::string>(), "Scene: flat, terrain, bridge, trampoline, or a path to an .xml file")
        ("model", po::value<std::filesystem::path>(),
         "Complete MJCF file with robot and scene; replaces --robot-xml, --scene and --bed")
        ("bed", po::value<std::string>(),
         "Trampoline: path to a bed .xml file (selects the trampoline scene), or ground for none")
        ("boost", po::value<bool>()->implicit_value(true),
         "Enable simulation-only 2.0x motor envelope (disables 85 A bus_limit and R_batt sag unless overridden)")
        ("depth-camera", po::value<bool>(&config.depth_camera.enabled)->implicit_value(true),
         "Enable the configured ROS 2 depth camera")
        ("no-viewer", po::value<bool>(&config.no_viewer)->implicit_value(true),
         "Run without the interactive MuJoCo viewer")
        ("no-joystick", po::value<bool>(&config.no_joystick)->implicit_value(true),
         "Disable the configured physical joystick publisher")
        ("episode-monitor", po::value<std::string>(&config.episode_monitor),
         "In-simulator episode monitor: empty (none) or 'beam'")
        ("inertial-gt", po::value<bool>(&config.inertial_gt)->implicit_value(true),
         "Publish base-link inertial ground truth (beam observation)")
        ("max-payload-count", po::value<int>(),
         "Add a basket and sample a payload count uniformly from 0 through N")
        ("payload-mode", po::value<std::string>(&config.payload_mode),
         "Payload sampling: fixed or resample on ResetEpisode")
        ("payload-seed", po::value<std::int64_t>(&config.payload_seed),
         "Payload random seed in [0, 4294967295]")
        ("episode-timeout", po::value<double>(&config.episode_timeout_s),
         "Episode timeout in simulation seconds")
        ("motor-curve", po::value<bool>(&config.motor_curve.enabled)->implicit_value(true),
         "Enable physical motor torque-speed (T-omega) curve")
        ("motor-curve-mode", po::value<std::string>(&config.motor_curve.mode),
         "Motor T-omega mode: dc_motor or motoring_only")
        ("motor-bus-voltage", po::value<double>(&config.motor_curve.bus_voltage_v),
         "DC bus voltage in Volts for motor T-omega scaling")
        ("eta-mech", po::value<double>(&config.motor_curve.eta_mech),
         "Positive-work mechanical transmission efficiency in (0, 1] (1.0 = off)")
        ("eta-vel-scale", po::value<double>(&config.motor_curve.eta_vel_scale),
         "Joint-speed scale (rad/s) of the tanh gate of --eta-mech (default 0.5)")
        ("aerial-disturbance", po::value<std::filesystem::path>(),
         "Opt-in evaluation-only spec YAML: one angular impulse on the trunk in the first spinning flight of each episode (default: none)")
        ("motor-override-xml-ctrlrange",
         po::value<bool>(&config.motor_curve.override_xml_ctrlrange)->implicit_value(true),
         "Allow motor_curve effort_limit to override XML actuator ctrlrange/forcerange")
        ("motor-bus-limit",
         po::value<bool>(&config.motor_curve.bus_limit.enabled)->implicit_value(true),
         "Enable physical DC-bus current limit inside MotorCurveLimiter")
        ("motor-bus-limit-action",
         po::value<std::string>(&config.motor_curve.bus_limit.action),
         "DC-bus over-current action: trip (cutoff latch until reset) or clamp (analytic scaling)")
        ("motor-bus-current-limit",
         po::value<double>(&config.motor_curve.bus_limit.max_current_a),
         "Maximum allowed DC-bus current in Amperes before trip or clamp")
        ("motor-bus-trip-duration",
         po::value<double>(&config.motor_curve.bus_limit.trip_duration_s),
         "Continuous over-current duration in seconds before DC-bus trip (0 = instant)")
        ("motor-bus-instant-current-limit",
         po::value<double>(&config.motor_curve.bus_limit.instant_max_current_a),
         "Instantaneous zero-delay DC-bus discharge current hard cap in Amperes (0 = disabled)")
        ("motor-bus-max-voltage",
         po::value<double>(&config.motor_curve.bus_limit.max_voltage_v),
         "Maximum DC-bus terminal voltage in Volts before the over-voltage trip")
        ("motor-bus-regen-current-limit",
         po::value<double>(&config.motor_curve.bus_limit.max_regen_current_a),
         "Maximum sustained net regeneration current magnitude in Amperes before a trip")
        ("motor-bus-regen-trip-substeps",
         po::value<int>(&config.motor_curve.bus_limit.regen_trip_substeps),
         "Consecutive substeps exceeding max_regen_current_a before the regeneration trip")
        ("motor-battery-internal-resistance",
         po::value<double>(&config.motor_curve.bus_limit.battery_internal_resistance_ohm),
         "Battery + harness internal resistance in Ohms for dynamic V_eff sag")
        ("record-video",
         po::value<std::filesystem::path>(&config.record_video),
         "Optional MP4 path for offscreen tracking video recording via ffmpeg")
        ("record-width",
         po::value<int>(&config.record_width),
         "Recorded video width in pixels (default 1280)")
        ("record-height",
         po::value<int>(&config.record_height),
         "Recorded video height in pixels (default 720)")
        ("record-fps",
         po::value<double>(&config.record_fps),
         "Recorded video framerate in Hz (default 50.0)");

    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);
    if (vm.count("help"))
    {
        std::cout << desc << std::endl;
        std::exit(0);
    }
    config.load_from_yaml(
        vm.count("config") ? vm["config"].as<std::filesystem::path>() : default_config,
        vm.count("depth-camera") ? std::optional<bool>(vm["depth-camera"].as<bool>())
                                 : std::nullopt,
        vm.count("eval") ? std::optional<std::filesystem::path>(
                               vm["eval"].as<std::filesystem::path>())
                         : std::nullopt,
        vm.count("bed") ? std::optional<std::string>(vm["bed"].as<std::string>())
                        : std::nullopt,
        vm.count("boost") ? std::optional<bool>(vm["boost"].as<bool>())
                          : std::nullopt);
    po::notify(vm);
    if (vm.count("scene") && vm.count("bed"))
    {
        config.scene = vm["scene"].as<std::string>();
    }
    else if (vm.count("scene"))
    {
        config.SetScene(vm["scene"].as<std::string>());
    }
    if (vm.count("robot"))
    {
        config.robot_xml.clear();
    }
    if (vm.count("robot-xml"))
    {
        config.robot_xml = std::filesystem::absolute(vm["robot-xml"].as<std::filesystem::path>());
    }
    if (vm.count("model"))
    {
        config.model = std::filesystem::absolute(vm["model"].as<std::filesystem::path>());
        config.ClearBed();
    }
    // The hip_thigh and calf groups describe Go2 only.
    if (vm.count("robot") && config.robot != "go2" && config.motor_curve.mode != "drive_brake" &&
        !vm.count("motor-curve"))
    {
        config.motor_curve.enabled = false;
    }
    validate_motor_curve_config(config.motor_curve);
    if (vm.count("max-payload-count"))
    {
        config.max_payload_count = vm["max-payload-count"].as<int>();
    }

    if (!std::isfinite(config.episode_timeout_s) || config.episode_timeout_s <= 0.0)
    {
        throw std::runtime_error("episode_timeout_s must be finite and positive");
    }
    if (config.max_payload_count &&
        (*config.max_payload_count < 0 || *config.max_payload_count > 36))
    {
        throw std::runtime_error("max_payload_count must lie in [0, 36]");
    }
    if (config.payload_mode != "fixed" && config.payload_mode != "resample")
    {
        throw std::runtime_error("payload_mode must be fixed or resample");
    }
    if (config.episode_monitor != "" && config.episode_monitor != "beam")
    {
        throw std::runtime_error("episode_monitor must be empty or 'beam'");
    }
    if (vm.count("aerial-disturbance"))
    {
        const auto spec_path = vm["aerial-disturbance"].as<std::filesystem::path>();
        try
        {
            load_aerial_disturbance_yaml(YAML::LoadFile(spec_path.string()), config.aerial_disturbance);
        }
        catch (const std::exception& error)
        {
            throw std::runtime_error(
                "--aerial-disturbance " + spec_path.string() + ": " + error.what());
        }
    }
    if (config.aerial_disturbance.enabled && !config.episode_services &&
        config.episode_monitor.empty())
    {
        throw std::runtime_error(
            "aerial_disturbance needs episode services (episode_services: true): "
            "/reset_episode arms it and /start_episode lets it fire");
    }
    if (config.payload_mode == "resample" &&
        (!config.max_payload_count || config.episode_monitor != "beam"))
    {
        throw std::runtime_error(
            "payload_mode resample requires max_payload_count and episode_monitor: beam");
    }
    if (config.payload_seed < 0 ||
        config.payload_seed > std::numeric_limits<std::uint32_t>::max())
    {
        throw std::runtime_error("payload_seed must lie in [0, 4294967295]");
    }
    if (config.no_joystick)
    {
        config.use_joystick = 0;
    }
    if (!config.record_video.empty() &&
        (config.record_width <= 0 || config.record_height <= 0 ||
         !std::isfinite(config.record_fps) || config.record_fps <= 0.0))
    {
        throw std::runtime_error("record_width, record_height, and record_fps must be positive");
    }

    return vm;
}

}  // namespace param
