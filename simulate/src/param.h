#pragma once

#include <array>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include <boost/program_options.hpp>
#include <yaml-cpp/yaml.h>

#include "bed_scene.h"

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
};

struct MotorCurveConfig
{
    bool enabled = false;
    std::string mode = "dc_motor";
    double nominal_voltage_v = 28.8;
    double bus_voltage_v = 28.8;
    MotorGroupCurveConfig hip_thigh{23.70, 66.33, 34.64};
    MotorGroupCurveConfig calf{45.43, 127.15, 18.07};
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
}

inline void load_motor_curve_yaml(const YAML::Node& node, MotorCurveConfig& curve)
{
    if (!node)
    {
        return;
    }
    if (!node.IsMap())
    {
        throw std::runtime_error("motor_curve must be a YAML map");
    }
    if (node["enabled"])
    {
        curve.enabled = node["enabled"].as<bool>();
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
}

inline void validate_motor_group_curve(
    const MotorGroupCurveConfig& group, const std::string& field_name)
{
    if (!std::isfinite(group.effort_limit) || group.effort_limit <= 0.0 ||
        !std::isfinite(group.saturation_effort) || group.saturation_effort < group.effort_limit ||
        !std::isfinite(group.velocity_limit) || group.velocity_limit <= 0.0)
    {
        throw std::runtime_error(
            field_name + " must have finite positive limits and saturation_effort >= effort_limit");
    }
}

inline void validate_motor_curve_config(const MotorCurveConfig& curve)
{
    if (curve.mode != "dc_motor" && curve.mode != "motoring_only")
    {
        throw std::runtime_error("motor_curve.mode must be 'dc_motor' or 'motoring_only'");
    }
    if (!std::isfinite(curve.nominal_voltage_v) || curve.nominal_voltage_v <= 0.0 ||
        !std::isfinite(curve.bus_voltage_v) || curve.bus_voltage_v <= 0.0)
    {
        throw std::runtime_error("motor_curve voltages must be finite and positive");
    }
    validate_motor_group_curve(curve.hip_thigh, "motor_curve.hip_thigh");
    validate_motor_group_curve(curve.calf, "motor_curve.calf");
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

inline struct SimulationConfig
{
    std::string robot;
    std::filesystem::path robot_scene;
    std::string bed;
    std::filesystem::path bed_xml;
    std::string trampoline_robot_xml;
    bool ground_foot_001 = false;

    void ApplyBed(const std::string& bed_value, const std::filesystem::path& base_dir)
    {
        const Go2BedSpec spec = ResolveGo2Bed(bed_value, base_dir);
        bed = bed_value;
        robot_scene = spec.robot_scene;
        bed_xml = spec.bed_xml;
        trampoline_robot_xml = spec.robot_xml;
    }

    void ClearBed()
    {
        bed.clear();
        bed_xml.clear();
        trampoline_robot_xml.clear();
    }

    int use_joystick;
    std::string joystick_type;
    std::string joystick_device;
    int joystick_bits;

    int print_scene_information;

    int enable_elastic_band;
    int band_attached_link = 0;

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
    DepthCameraConfig depth_camera;

    std::filesystem::path record_video;
    int record_width = 1280;
    int record_height = 720;
    double record_fps = 50.0;

    void load_from_yaml(const std::filesystem::path& filename,
                        std::optional<bool> depth_camera_override,
                        std::optional<std::filesystem::path> eval_override =
                            std::nullopt,
                        std::optional<std::string> bed_override = std::nullopt)
    {
        try
        {
            auto cfg = YAML::LoadFile(filename.string());
            robot = cfg["robot"].as<std::string>();
            robot_scene = cfg["robot_scene"].as<std::string>();
            ClearBed();
            if (cfg["bed"])
            {
                const std::string bed_value = cfg["bed"].as<std::string>();
                if (!bed_value.empty())
                {
                    ApplyBed(bed_value, std::filesystem::absolute(filename).parent_path());
                }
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
            load_motor_curve_yaml(cfg["motor_curve"], motor_curve);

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
                if (eval["robot_scene"])
                {
                    robot_scene = eval["robot_scene"].as<std::string>();
                    ClearBed();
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
                    load_motor_curve_yaml(eval["motor_curve"], motor_curve);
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

            validate_motor_curve_config(motor_curve);

            if (bed_override && !bed_override->empty())
            {
                ApplyBed(*bed_override, std::filesystem::current_path());
            }

            const auto camera = cfg["depth_camera"];
            depth_camera.enabled = depth_camera_override
                ? *depth_camera_override : camera["enabled"].as<bool>();
            if (!depth_camera.enabled)
            {
                return;
            }
            depth_camera.exclude_self = camera["exclude_self"].as<bool>();
            depth_camera.camera_name = camera["camera_name"].as<std::string>();
            depth_camera.parent_frame = camera["parent_frame"].as<std::string>();
            depth_camera.mount.position_m =
                read_array<3>(camera["mount"]["position_m"], "depth_camera.mount.position_m");
            depth_camera.mount.rpy_rad =
                read_array<3>(camera["mount"]["rpy_rad"], "depth_camera.mount.rpy_rad");
            depth_camera.model = camera["sensor"]["model"].as<std::string>();
            depth_camera.profile_name = camera["sensor"]["profile"].as<std::string>();
            depth_camera.noise = camera["noise"];
            depth_camera.ros.camera_link_frame_id =
                camera["ros"]["camera_link_frame_id"].as<std::string>();
            depth_camera.ros.depth_frame_id = camera["ros"]["depth_frame_id"].as<std::string>();
            depth_camera.ros.optical_frame_id = camera["ros"]["optical_frame_id"].as<std::string>();
            depth_camera.ros.depth_topic = camera["ros"]["depth_topic"].as<std::string>();
            depth_camera.ros.camera_info_topic = camera["ros"]["camera_info_topic"].as<std::string>();

            const auto catalog = YAML::LoadFile(FindCameraProfiles(filename).string());
            const auto model = catalog["models"][depth_camera.model];
            if (!model)
            {
                throw std::runtime_error("unknown depth camera model: " + depth_camera.model);
            }
            const auto profile = model["profiles"][depth_camera.profile_name];
            if (!profile)
            {
                throw std::runtime_error(
                    "unknown depth camera profile: " + depth_camera.model + "/" + depth_camera.profile_name);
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
        ("robot,r", po::value<std::string>(&config.robot), "Robot type; -r go2")
        ("scene,s", po::value<std::filesystem::path>(&config.robot_scene), "Robot scene file; -s scene_terrain.xml")
        ("bed", po::value<std::string>(),
         "Go2 surface: path to a bed .xml file, ground, or ground_001")
        ("ground-foot-001", po::value<bool>(&config.ground_foot_001)->implicit_value(true),
         "Use go2_trampoline.xml on a rigid ground scene")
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
    if (vm.count("bed") && vm.count("scene"))
    {
        throw std::runtime_error("Specify at most one of --bed and --scene (-s)");
    }
    config.load_from_yaml(
        vm.count("config") ? vm["config"].as<std::filesystem::path>() : default_config,
        vm.count("depth-camera") ? std::optional<bool>(vm["depth-camera"].as<bool>())
                                 : std::nullopt,
        vm.count("eval") ? std::optional<std::filesystem::path>(
                               vm["eval"].as<std::filesystem::path>())
                         : std::nullopt,
        vm.count("bed") ? std::optional<std::string>(vm["bed"].as<std::string>())
                        : std::nullopt);
    po::notify(vm);
    if (vm.count("scene"))
    {
        config.ClearBed();
    }
    if (config.ground_foot_001 && config.bed_xml.empty())
    {
        config.trampoline_robot_xml = "go2_trampoline.xml";
    }
    if (vm.count("robot") && config.robot != "go2" && !vm.count("motor-curve"))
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
