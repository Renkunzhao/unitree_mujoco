// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// !!! hack code: make glfw_adapter members/methods accessible for chaining callbacks
#define private public
#define protected public
#include "glfw_adapter.h"
#undef private
#undef protected

#include <algorithm>
#include <chrono>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include "simulate.h"
#include "aerial_disturbance.h"
#include "array_safety.h"
#include "depth_camera.h"
#include "episode_manager.h"
#include "episode_monitor.h"
#include "inertial_gt.h"
#include "motor_curve.h"
#include "param.h"
#include "payload.h"
#include "ros2_bridge.h"
#include "video_recorder.h"

#define MUJOCO_PLUGIN_DIR "mujoco_plugin"
extern "C"
{
#if defined(_WIN32) || defined(__CYGWIN__)
#include <windows.h>
#else
#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif
#include <sys/errno.h>
#include <unistd.h>
#endif
}

class ElasticBand
{
public:
  ElasticBand(){};
  void Advance(std::vector<double> x, std::vector<double> dx)
  {
    std::vector<double> delta_x = {0.0, 0.0, 0.0};
    delta_x[0] = point_[0] - x[0];
    delta_x[1] = point_[1] - x[1];
    delta_x[2] = point_[2] - x[2];
    double distance = sqrt(delta_x[0] * delta_x[0] + delta_x[1] * delta_x[1] + delta_x[2] * delta_x[2]);

    std::vector<double> direction = {0.0, 0.0, 0.0};
    direction[0] = delta_x[0] / distance;
    direction[1] = delta_x[1] / distance;
    direction[2] = delta_x[2] / distance;

    double v = dx[0] * direction[0] + dx[1] * direction[1] + dx[2] * direction[2];

    f_[0] = (stiffness_ * (distance - length_) - damping_ * v) * direction[0];
    f_[1] = (stiffness_ * (distance - length_) - damping_ * v) * direction[1];
    f_[2] = (stiffness_ * (distance - length_) - damping_ * v) * direction[2];
  }


  double stiffness_ = 200;
  double damping_ = 100;
  std::vector<double> point_ = {0, 0, 3};
  double length_ = 0.0;
  bool enable_ = true;
  std::vector<double> f_ = {0, 0, 0};
};
inline ElasticBand elastic_band;
// Sim time at which an eval /start_episode began releasing the band; < 0 when idle.
inline double elastic_band_release_t0 = -1.0;


namespace
{
  namespace mj = ::mujoco;
  namespace mju = ::mujoco::sample_util;

  // constants
  const double syncMisalign = 0.1;       // maximum mis-alignment before re-sync (simulation seconds)
  const double simRefreshFraction = 0.7; // fraction of refresh available for simulation
  const int kErrorLength = 1024;         // load error string length

  // model and data
  mjModel *m = nullptr;
  mjData *d = nullptr;

  // control noise variables
  mjtNum *ctrlnoise = nullptr;

  rclcpp::Node::SharedPtr robot_node;
  rclcpp::Node::SharedPtr camera_node;
  std::unique_ptr<Ros2BridgeBase> robot_bridge;
  std::unique_ptr<DepthCameraPublisher> depth_camera;
  std::unique_ptr<VideoRecorder> video_recorder;
  std::unique_ptr<EpisodeMonitor> episode_monitor;
  std::unique_ptr<EpisodeManager> episode_manager;
  std::unique_ptr<inertial_gt::Publisher> inertial_gt_publisher;
  std::unique_ptr<MotorCurveLimiter> motor_curve;
  // Null unless --aerial-disturbance selected an enabled spec (evaluation-only, see param.h).
  std::unique_ptr<AerialDisturbance> aerial_disturbance;
  std::mutex model_mutex;
  std::mt19937 payload_random;
  std::optional<payload::Sample> current_payload;
  std::atomic_bool physics_failed{false};
  bool reset_frame0_guard = true;
  double last_physics_time_s = -1.0;
  // Settle grace after startup or a GUI/Backspace mj_resetData so teleporting from
  // standing/flip to XML qpos=0 at z=1.0 m does not false-trip the 85 A bus breaker before
  // the robot lands and settles (建议值，未经用户确认). It also applies with --eval: only
  // service-driven episode resets (/reset_episode) clear it, so those keep the strict
  // frame-0-only exemption of the sim2sim trip contract.
  constexpr double kInteractiveResetGraceS = 2.0;
  bool manual_reset_grace = true;

  using Seconds = std::chrono::duration<double>;

  //---------------------------------------- plugin handling -----------------------------------------

  // return the path to the directory containing the current executable
  // used to determine the location of auto-loaded plugin libraries
  std::string getExecutableDir()
  {
#if defined(_WIN32) || defined(__CYGWIN__)
    constexpr char kPathSep = '\\';
    std::string realpath = [&]() -> std::string
    {
      std::unique_ptr<char[]> realpath(nullptr);
      DWORD buf_size = 128;
      bool success = false;
      while (!success)
      {
        realpath.reset(new (std::nothrow) char[buf_size]);
        if (!realpath)
        {
          std::cerr << "cannot allocate memory to store executable path\n";
          return "";
        }

        DWORD written = GetModuleFileNameA(nullptr, realpath.get(), buf_size);
        if (written < buf_size)
        {
          success = true;
        }
        else if (written == buf_size)
        {
          // realpath is too small, grow and retry
          buf_size *= 2;
        }
        else
        {
          std::cerr << "failed to retrieve executable path: " << GetLastError() << "\n";
          return "";
        }
      }
      return realpath.get();
    }();
#else
    constexpr char kPathSep = '/';
#if defined(__APPLE__)
    std::unique_ptr<char[]> buf(nullptr);
    {
      std::uint32_t buf_size = 0;
      _NSGetExecutablePath(nullptr, &buf_size);
      buf.reset(new char[buf_size]);
      if (!buf)
      {
        std::cerr << "cannot allocate memory to store executable path\n";
        return "";
      }
      if (_NSGetExecutablePath(buf.get(), &buf_size))
      {
        std::cerr << "unexpected error from _NSGetExecutablePath\n";
      }
    }
    const char *path = buf.get();
#else
    const char *path = "/proc/self/exe";
#endif
    std::string realpath = [&]() -> std::string
    {
      std::unique_ptr<char[]> realpath(nullptr);
      std::uint32_t buf_size = 128;
      bool success = false;
      while (!success)
      {
        realpath.reset(new (std::nothrow) char[buf_size]);
        if (!realpath)
        {
          std::cerr << "cannot allocate memory to store executable path\n";
          return "";
        }

        std::size_t written = readlink(path, realpath.get(), buf_size);
        if (written < buf_size)
        {
          realpath.get()[written] = '\0';
          success = true;
        }
        else if (written == -1)
        {
          if (errno == EINVAL)
          {
            // path is already not a symlink, just use it
            return path;
          }

          std::cerr << "error while resolving executable path: " << strerror(errno) << '\n';
          return "";
        }
        else
        {
          // realpath is too small, grow and retry
          buf_size *= 2;
        }
      }
      return realpath.get();
    }();
#endif

    if (realpath.empty())
    {
      return "";
    }

    for (std::size_t i = realpath.size() - 1; i > 0; --i)
    {
      if (realpath.c_str()[i] == kPathSep)
      {
        return realpath.substr(0, i);
      }
    }

    // don't scan through the entire file system's root
    return "";
  }

  // scan for libraries in the plugin directory to load additional plugins
  void scanPluginLibraries()
  {
    // check and print plugins that are linked directly into the executable
    int nplugin = mjp_pluginCount();
    if (nplugin)
    {
      std::printf("Built-in plugins:\n");
      for (int i = 0; i < nplugin; ++i)
      {
        std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
      }
    }

    // define platform-specific strings
#if defined(_WIN32) || defined(__CYGWIN__)
    const std::string sep = "\\";
#else
    const std::string sep = "/";
#endif

    // try to open the ${EXECDIR}/plugin directory
    // ${EXECDIR} is the directory containing the simulate binary itself
    const std::string executable_dir = getExecutableDir();
    if (executable_dir.empty())
    {
      return;
    }

    const std::string plugin_dir = getExecutableDir() + sep + MUJOCO_PLUGIN_DIR;
    mj_loadAllPluginLibraries(
        plugin_dir.c_str(), +[](const char *filename, int first, int count)
                            {
        std::printf("Plugins registered by library '%s':\n", filename);
        for (int i = first; i < first + count; ++i) {
          std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
        } });
  }

  //------------------------------------------- simulation -------------------------------------------

  void LogPayload(std::uint64_t episode_id)
  {
    const auto& sample = *current_payload;
    const auto& heights = sample.column_heights;
    RCLCPP_INFO(
        robot_node->get_logger(),
        "Payload episode=%llu mode=%s seed=%lld count=%d max=%d added_mass_kg=%.2f "
        "column_heights=[%d,%d,%d,%d,%d,%d]",
        static_cast<unsigned long long>(episode_id), param::config.payload_mode.c_str(),
        static_cast<long long>(param::config.payload_seed), sample.count,
        *param::config.max_payload_count, sample.total_added_mass_kg,
        heights[0], heights[1], heights[2], heights[3], heights[4], heights[5]);
  }

  mjModel *LoadModel(const char *file, mj::Simulate &sim)
  {
    // this copy is needed so that the mju::strlen call below compiles
    char filename[mj::Simulate::kMaxFilenameLength];
    mju::strcpy_arr(filename, file);

    // make sure filename is not empty
    if (!filename[0])
    {
      return nullptr;
    }

    // load and compile
    char loadError[kErrorLength] = "";
    mjModel *mnew = 0;
    if (mju::strlen_arr(filename) > 4 &&
        !std::strncmp(filename + mju::strlen_arr(filename) - 4, ".mjb",
                      mju::sizeof_arr(filename) - mju::strlen_arr(filename) + 4))
    {
      if (param::config.max_payload_count)
      {
        mju::strcpy_arr(
            loadError,
            "--max-payload-count requires an XML scene, not an MJB model");
      }
      else
      {
        mnew = mj_loadModel(filename, nullptr);
        if (!mnew)
        {
          mju::strcpy_arr(loadError, "could not load binary model");
        }
      }
    }
    else
    {
      std::unique_ptr<param::ScopedMjVfs> bed_vfs;
      const mjVFS* vfs_ptr = nullptr;
      if (!param::config.bed_xml.empty() &&
          std::filesystem::path(filename) == param::config.robot_scene)
      {
        try
        {
          param::Go2BedSpec bed_spec;
          bed_spec.robot_scene = param::config.robot_scene;
          bed_spec.bed_xml = param::config.bed_xml;
          bed_spec.robot_xml = param::config.trampoline_robot_xml;
          const std::string scene_xml =
              param::BuildGo2TrampolineSceneXml(param::config.robot_scene, bed_spec);
          bed_vfs = std::make_unique<param::ScopedMjVfs>();
          bed_vfs->AddBuffer(filename, scene_xml);
          vfs_ptr = bed_vfs->get();
        }
        catch (const std::exception& error)
        {
          mju::strcpy_arr(loadError, error.what());
        }
      }
      else if (param::config.bed_xml.empty() &&
               !param::config.trampoline_robot_xml.empty() &&
               param::config.trampoline_robot_xml != "go2.xml" &&
               std::filesystem::path(filename) == param::config.robot_scene)
      {
        try
        {
          const std::string scene_xml = param::BuildGo2GroundSceneXml(
              param::config.robot_scene, param::config.trampoline_robot_xml);
          bed_vfs = std::make_unique<param::ScopedMjVfs>();
          bed_vfs->AddBuffer(filename, scene_xml);
          vfs_ptr = bed_vfs->get();
        }
        catch (const std::exception& error)
        {
          mju::strcpy_arr(loadError, error.what());
        }
      }
      if (!loadError[0])
      {
        if (!param::config.max_payload_count)
        {
          mnew = mj_loadXML(filename, vfs_ptr, loadError, kErrorLength);
        }
        else
        {
          mjSpec* spec = mj_parseXML(filename, vfs_ptr, loadError, kErrorLength);
          if (spec)
          {
            try
            {
              payload::AddPayloadSlots(spec);
            }
            catch (const std::exception& error)
            {
              mju::strcpy_arr(loadError, error.what());
            }
          }
          if (spec && !loadError[0])
          {
            mnew = mj_compile(spec, vfs_ptr);
            const char* compile_error = mjs_getError(spec);
            if (compile_error && compile_error[0])
            {
              mju::strcpy_arr(loadError, compile_error);
            }
          }
          if (spec)
          {
            mj_deleteSpec(spec);
          }
          if (mnew)
          {
            try
            {
              current_payload = payload::SamplePayload(*param::config.max_payload_count, payload_random);
              payload::ApplyPayload(mnew, *current_payload);
              const std::unique_ptr<mjData, decltype(&mj_deleteData)> scratch(
                  mj_makeData(mnew), mj_deleteData);
              if (!scratch)
              {
                throw std::runtime_error("Failed to allocate payload initialization data");
              }
              mj_setConst(mnew, scratch.get());
              LogPayload(0);
            }
            catch (const std::exception& error)
            {
              mju::strcpy_arr(loadError, error.what());
              mj_deleteModel(mnew);
              mnew = nullptr;
            }
          }
        }
      }
      // remove trailing newline character from loadError
      if (loadError[0])
      {
        int error_length = mju::strlen_arr(loadError);
        if (loadError[error_length - 1] == '\n')
        {
          loadError[error_length - 1] = '\0';
        }
      }
    }

    if (!mnew)
    {
      mju::strcpy_arr(sim.load_error, loadError);
      std::printf("%s\n", loadError);
      return nullptr;
    }

    if (depth_camera)
    {
      std::string camera_error;
      if (!depth_camera->ConfigureModel(mnew, &camera_error))
      {
        mju::strcpy_arr(loadError, camera_error.c_str());
        mju::strcpy_arr(sim.load_error, loadError);
        std::fprintf(stderr, "Depth camera configuration failed: %s\n", loadError);
        mj_deleteModel(mnew);
        return nullptr;
      }
    }

    if (video_recorder)
    {
      std::string video_error;
      if (!video_recorder->ConfigureModel(mnew, &video_error))
      {
        mju::strcpy_arr(loadError, video_error.c_str());
        mju::strcpy_arr(sim.load_error, loadError);
        std::fprintf(stderr, "Video recorder configuration failed: %s\n", loadError);
        mj_deleteModel(mnew);
        return nullptr;
      }
    }

    mju::strcpy_arr(sim.load_error, loadError);

    // compiler warning: print and pause
    if (loadError[0])
    {
      // mj_forward() below will print the warning message
      std::printf("Model compiled, but simulation warning (paused):\n  %s\n", loadError);
      sim.run = 0;
    }

    return mnew;
  }

  bool ProcessPendingEpisodeOperations(mj::Simulate& sim)
  {
    bool reset_applied = false;
    if (const auto request = episode_manager->TakeResetRequest())
    {
      try
      {
        // Physics/viewer already hold sim.mtx; also exclude the depth renderer.
        std::lock_guard<std::mutex> model_lock(model_mutex);
        if (param::config.payload_mode == "resample")
        {
          current_payload = payload::SamplePayload(*param::config.max_payload_count, payload_random);
          payload::ApplyPayload(m, *current_payload);
          mj_setConst(m, d);
          inertial_gt_publisher->Update(m);
        }
        mj_resetData(m, d);
        const int base_qpos_address = episode_manager->base_qpos_address();
        d->qpos[base_qpos_address] += request->base_x_offset;
        d->qpos[base_qpos_address + 1] += request->base_y_offset;

        if (request->base_yaw_offset != 0.0)
        {
          const mjtNum yaw_quaternion[4]{
              std::cos(0.5 * request->base_yaw_offset), 0.0, 0.0,
              std::sin(0.5 * request->base_yaw_offset)};
          mjtNum rotated_quaternion[4]{};
          mju_mulQuat(
              rotated_quaternion, yaw_quaternion, d->qpos + base_qpos_address + 3);
          mju_normalize4(rotated_quaternion);
          mju_copy(d->qpos + base_qpos_address + 3, rotated_quaternion, 4);
        }

        if (ctrlnoise)
        {
          mju_zero(ctrlnoise, m->nu);
        }
        sim.pert.active = 0;
        sim.pert.select = 0;
        elastic_band.f_ = {0.0, 0.0, 0.0};
        elastic_band_release_t0 = -1.0;
        if (param::config.elastic_band_reset_length)
        {
          elastic_band.enable_ = true;
          elastic_band.length_ = *param::config.elastic_band_reset_length;
        }
        robot_bridge->ClearForReset();
        if (motor_curve)
        {
          motor_curve->Reset();
        }
        reset_frame0_guard = true;
        manual_reset_grace = false;
        last_physics_time_s = -1.0;

        mj_forward(m, d);
        if (motor_curve)
        {
          robot_bridge->SetBusTelemetry(motor_curve->last_telemetry());
        }
        robot_bridge->CaptureState();
        const builtin_interfaces::msg::Time reset_stamp = robot_node->now();
        const std::uint64_t depth_generation =
            depth_camera ? depth_camera->ResetAndCapture(d, reset_stamp) : 0;
        const std::uint64_t episode_id =
            episode_manager->Reset(d, reset_stamp, depth_generation);
        if (aerial_disturbance)
        {
          aerial_disturbance->Reset(d, episode_id);
        }
        if (current_payload)
        {
          LogPayload(episode_id);
        }
        episode_manager->CompleteReset(true, "episode reset complete", episode_id, reset_stamp);
        sim.speed_changed = true;
        reset_applied = true;
      }
      catch (const std::exception& error)
      {
        const builtin_interfaces::msg::Time failure_stamp = robot_node->now();
        episode_manager->CompleteReset(
            false, error.what(), episode_manager->episode_id(), failure_stamp);
      }
    }

    if (episode_manager->TakeStartRequest())
    {
      const builtin_interfaces::msg::Time start_stamp = robot_node->now();
      try
      {
        std::string error;
        const bool success = episode_manager->Start(d, start_stamp, &error);
        if (success && param::config.enable_elastic_band == 1 &&
            param::config.elastic_band_release_s >= 0.0 && elastic_band.enable_)
        {
          elastic_band_release_t0 = d->time;
          std::printf("[eval] elastic band release started at sim t=%.3f s (%.3f s ramp)\n",
                      d->time, param::config.elastic_band_release_s);
        }
        episode_manager->CompleteStart(
            success, success ? "episode started" : std::move(error),
            episode_manager->episode_id());
      }
      catch (const std::exception& error)
      {
        episode_manager->CompleteStart(
            false, error.what(), episode_manager->episode_id());
      }
    }
    return reset_applied;
  }

  void PrepareControlsForStep(bool add_ctrl_noise, bool advance_bus_state)
  {
    const bool external_time_rewind =
        (m && d && last_physics_time_s >= 0.0 && d->time + 1.0e-12 < last_physics_time_s);
    if (external_time_rewind)
    {
      if (robot_bridge)
      {
        robot_bridge->ClearForReset();
      }
      if (motor_curve)
      {
        motor_curve->Reset();
      }
      if (aerial_disturbance)
      {
        aerial_disturbance->Disarm(d);
      }
      reset_frame0_guard = true;
      manual_reset_grace = true;
      last_physics_time_s = d->time;
      if (robot_node)
      {
        RCLCPP_INFO(
            robot_node->get_logger(),
            "Manual simulation reset detected; cleared bus trip latch and guarding bus trip until t=%.2fs%s",
            kInteractiveResetGraceS,
            episode_manager ? " (not an /reset_episode reset: any eval episode in progress is invalid)" : "");
      }
    }
    else if (d && advance_bus_state)
    {
      last_physics_time_s = d->time;
    }

    if (robot_bridge)
    {
      robot_bridge->ApplyCommand();
    }
    if (add_ctrl_noise && ctrlnoise)
    {
      for (int i = 0; i < m->nu; ++i)
      {
        d->ctrl[i] += ctrlnoise[i];
      }
    }
    if (motor_curve)
    {
      const double dt_s = (advance_bus_state && m) ? m->opt.timestep : 0.0;
      const bool waiting = (episode_manager && episode_manager->waiting_after_reset());
      const bool interactive_reset_grace =
          (manual_reset_grace && d && d->time + 1.0e-12 < kInteractiveResetGraceS);
      const bool allow_bus_trip =
          advance_bus_state && !waiting && !reset_frame0_guard && !interactive_reset_grace;
      const bool tripped_now = motor_curve->Apply(d, dt_s, allow_bus_trip);
      if (advance_bus_state && !waiting && !interactive_reset_grace)
      {
        reset_frame0_guard = false;
      }
      if (tripped_now && robot_node)
      {
        const auto& telemetry = motor_curve->last_telemetry();
        const auto& bus_cfg = motor_curve->bus_limit_config();
        RCLCPP_WARN(
            robot_node->get_logger(),
            "DC bus TRIP (%s) at t=%.4fs: I_raw=%.2fA V_pre=%.2fV (max_I=%.2fA x %.3fs, inst_I=%.2fA, max_V=%.2fV, regen_I=%.2fA x %d/%d); zeroing all motor torques until reset",
            telemetry.trip_reason.empty() ? "unknown" : telemetry.trip_reason.c_str(),
            d->time, telemetry.raw_current_a, telemetry.pre_trip_voltage_v,
            bus_cfg.max_current_a, bus_cfg.trip_duration_s, bus_cfg.instant_max_current_a,
            bus_cfg.max_voltage_v, bus_cfg.max_regen_current_a,
            telemetry.regen_overcurrent_substeps, bus_cfg.regen_trip_substeps);
      }
      if (robot_bridge)
      {
        robot_bridge->SetBusTelemetry(motor_curve->last_telemetry());
      }
    }
  }

  // Evaluation-only: advances the aerial disturbance right before a physics step and logs the
  // start and end of its impulse window. A no-op unless --aerial-disturbance enabled it.
  void ApplyAerialDisturbanceForStep()
  {
    if (!aerial_disturbance)
    {
      return;
    }
    const auto transition = aerial_disturbance->BeforeStep(
        m, d, episode_manager && episode_manager->running());
    if (transition == AerialDisturbance::Transition::kStarted)
    {
      RCLCPP_INFO(
          robot_node->get_logger(), "[aerial_disturbance] %s",
          aerial_disturbance->StartJson().c_str());
    }
    else if (transition == AerialDisturbance::Transition::kFinished)
    {
      RCLCPP_INFO(
          robot_node->get_logger(), "[aerial_disturbance] %s",
          aerial_disturbance->EndJson().c_str());
    }
  }

  void UpdateEpisodeState()
  {
    if (!episode_manager)
    {
      return;
    }
    if (depth_camera)
    {
      const auto frame_status = depth_camera->GetFrameStatus();
      episode_manager->UpdateDepthStatus(frame_status.generation, frame_status.stamp);
    }
    std::optional<TerminalResult> terminal_result;
    if (episode_manager->running() && episode_monitor)
    {
      terminal_result = episode_monitor->Update(d);
    }
    episode_manager->Update(d, std::move(terminal_result));
  }

  // simulate in background thread (while rendering in main thread)
  void PhysicsLoop(mj::Simulate &sim, bool viewer_enabled)
  {
    // cpu-sim syncronization point
    std::chrono::time_point<mj::Simulate::Clock> syncCPU;
    mjtNum syncSim = 0;

    // run until asked to exit
    while (!sim.exitrequest.load() && rclcpp::ok())
    {
      if (sim.droploadrequest.load() && robot_bridge)
      {
        std::fprintf(stderr, "Runtime model reload is disabled while the ROS 2 bridge is active.\n");
        sim.droploadrequest.store(false);
      }
      else if (sim.droploadrequest.load())
      {
        sim.LoadMessage(sim.dropfilename);
        mjModel *mnew = LoadModel(sim.dropfilename, sim);
        sim.droploadrequest.store(false);

        mjData *dnew = nullptr;
        if (mnew)
          dnew = mj_makeData(mnew);
        if (dnew)
        {
          sim.Load(mnew, dnew, sim.dropfilename);

          mj_deleteData(d);
          mj_deleteModel(m);

          m = mnew;
          d = dnew;
          mj_forward(m, d);

          // allocate ctrlnoise
          free(ctrlnoise);
          ctrlnoise = (mjtNum *)malloc(sizeof(mjtNum) * m->nu);
          mju_zero(ctrlnoise, m->nu);
          motor_curve = std::make_unique<MotorCurveLimiter>(
              MotorCurveLimiter::FromModel(m, param::config.motor_curve));
        }
        else
        {
          sim.LoadMessageClear();
        }
      }

      if (sim.uiloadrequest.load() && robot_bridge)
      {
        std::fprintf(stderr, "Runtime model reload is disabled while the ROS 2 bridge is active.\n");
        sim.uiloadrequest.store(0);
      }
      else if (sim.uiloadrequest.load())
      {
        sim.uiloadrequest.fetch_sub(1);
        sim.LoadMessage(sim.filename);
        mjModel *mnew = LoadModel(sim.filename, sim);
        mjData *dnew = nullptr;
        if (mnew)
          dnew = mj_makeData(mnew);
        if (dnew)
        {
          sim.Load(mnew, dnew, sim.filename);

          mj_deleteData(d);
          mj_deleteModel(m);

          m = mnew;
          d = dnew;
          mj_forward(m, d);

          // allocate ctrlnoise
          free(ctrlnoise);
          ctrlnoise = static_cast<mjtNum *>(malloc(sizeof(mjtNum) * m->nu));
          mju_zero(ctrlnoise, m->nu);
          motor_curve = std::make_unique<MotorCurveLimiter>(
              MotorCurveLimiter::FromModel(m, param::config.motor_curve));
        }
        else
        {
          sim.LoadMessageClear();
        }
      }

      // sleep for 1 ms or yield, to let main thread run
      //  yield results in busy wait - which has better timing but kills battery life
      if (sim.run && sim.busywait)
      {
        std::this_thread::yield();
      }
      else
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      {
        // lock the sim mutex
        const std::unique_lock<std::recursive_mutex> lock(sim.mtx);

        // run only if model is present
        if (m)
        {
          if (episode_manager && ProcessPendingEpisodeOperations(sim))
          {
            continue;
          }

          // running
          if (sim.run)
          {
            bool stepped = false;

            // record cpu time at start of iteration
            const auto startCPU = mj::Simulate::Clock::now();

            // elapsed CPU and simulation time since last sync
            const auto elapsedCPU = startCPU - syncCPU;
            double elapsedSim = d->time - syncSim;

            // inject noise
            if (sim.ctrl_noise_std)
            {
              // convert rate and scale to discrete time (Ornstein–Uhlenbeck)
              mjtNum rate = mju_exp(-m->opt.timestep / mju_max(sim.ctrl_noise_rate, mjMINVAL));
              mjtNum scale = sim.ctrl_noise_std * mju_sqrt(1 - rate * rate);

              for (int i = 0; i < m->nu; i++)
              {
                // update noise
                ctrlnoise[i] = rate * ctrlnoise[i] + scale * mju_standardNormal(nullptr);

              }
            }

            // requested slow-down factor
            double slowdown = 100 / sim.percentRealTime[sim.real_time_index];

            // misalignment condition: distance from target sim time is bigger than syncmisalign
            bool misaligned =
                mju_abs(Seconds(elapsedCPU).count() / slowdown - elapsedSim) > syncMisalign;

            // out-of-sync (for any reason): reset sync times, step
            if (elapsedSim < 0 || elapsedCPU.count() < 0 || syncCPU.time_since_epoch().count() == 0 ||
                misaligned || sim.speed_changed)
            {
              // re-sync
              syncCPU = startCPU;
              syncSim = d->time;
              sim.speed_changed = false;

              PrepareControlsForStep(sim.ctrl_noise_std != 0, true);
              ApplyAerialDisturbanceForStep();

              // run single step, let next iteration deal with timing
              mj_step(m, d);
              if (robot_bridge)
              {
                robot_bridge->CaptureState();
              }
              UpdateEpisodeState();
              stepped = true;
            }

            // in-sync: step until ahead of cpu
            else
            {
              bool measured = false;
              mjtNum prevSim = d->time;

              double refreshTime = simRefreshFraction / sim.refresh_rate;

              // step while sim lags behind cpu and within refreshTime
              while (Seconds((d->time - syncSim) * slowdown) < mj::Simulate::Clock::now() - syncCPU &&
                     mj::Simulate::Clock::now() - startCPU < Seconds(refreshTime))
              {
                // measure slowdown before first step
                if (!measured && elapsedSim)
                {
                  sim.measured_slowdown =
                      std::chrono::duration<double>(elapsedCPU).count() / elapsedSim;
                  measured = true;
                }

                // elastic band on base link
                if (param::config.enable_elastic_band == 1)
                {
                  if (elastic_band.enable_)
                  {
                    std::vector<double> x = {d->qpos[0], d->qpos[1], d->qpos[2]};
                    std::vector<double> dx = {d->qvel[0], d->qvel[1], d->qvel[2]};

                    elastic_band.Advance(x, dx);
                    if (elastic_band_release_t0 >= 0.0)
                    {
                      const double release_s = param::config.elastic_band_release_s;
                      const double scale = release_s > 0.0
                          ? std::clamp(1.0 - (d->time - elastic_band_release_t0) / release_s, 0.0, 1.0)
                          : 0.0;
                      for (double& f : elastic_band.f_)
                      {
                        f *= scale;
                      }
                      if (scale <= 0.0)
                      {
                        elastic_band.enable_ = false;
                        elastic_band_release_t0 = -1.0;
                        std::printf("[eval] elastic band released at sim t=%.3f s\n", d->time);
                      }
                    }

                    d->xfrc_applied[param::config.band_attached_link] = elastic_band.f_[0];
                    d->xfrc_applied[param::config.band_attached_link + 1] = elastic_band.f_[1];
                    d->xfrc_applied[param::config.band_attached_link + 2] = elastic_band.f_[2];
                  }
                }

                PrepareControlsForStep(sim.ctrl_noise_std != 0, true);
                ApplyAerialDisturbanceForStep();

                // call mj_step
                mj_step(m, d);
                if (robot_bridge)
                {
                  robot_bridge->CaptureState();
                }
                UpdateEpisodeState();
                stepped = true;

                // break if reset
                if (d->time < prevSim)
                {
                  break;
                }
              }
            }

            // save current state to history buffer
            if (stepped)
            {
              if (viewer_enabled)
              {
                sim.AddToHistory();
              }
              if (depth_camera)
              {
                depth_camera->CaptureIfDue(d);
              }
              if (video_recorder)
              {
                video_recorder->CaptureIfDue(d);
              }
            }
          }

          // paused
          else
          {
            // run mj_forward, to update rendering and joint sliders
            PrepareControlsForStep(false, false);
            mj_forward(m, d);
            if (robot_bridge)
            {
              robot_bridge->CaptureState();
            }
            UpdateEpisodeState();
            if (depth_camera)
            {
              depth_camera->CaptureIfDue(d);
            }
            sim.speed_changed = true;
          }
        }
      } // release std::lock_guard<std::mutex>
    }
  }
} // namespace

//-------------------------------------- physics_thread --------------------------------------------

void PhysicsThread(mj::Simulate *sim, const char *filename, bool viewer_enabled)
{
  // request loadmodel if file given (otherwise drag-and-drop)
  if (filename != nullptr)
  {
    if (viewer_enabled)
    {
      sim->LoadMessage(filename);
    }
    m = LoadModel(filename, *sim);
    if (m)
      d = mj_makeData(m);
    if (d)
    {
      if (viewer_enabled)
      {
        sim->Load(m, d, filename);
      }
      mj_forward(m, d);

      // allocate ctrlnoise
      free(ctrlnoise);
      ctrlnoise = static_cast<mjtNum *>(malloc(sizeof(mjtNum) * m->nu));
      mju_zero(ctrlnoise, m->nu);

      try
      {
        int body_id = mj_name2id(m, mjOBJ_BODY, "torso_link");
        if (body_id < 0)
        {
          body_id = mj_name2id(m, mjOBJ_BODY, "base_link");
        }
        if (body_id < 0)
        {
          throw std::runtime_error("MuJoCo model has neither torso_link nor base_link");
        }
        param::config.band_attached_link = 6 * body_id;
        if (!param::config.bed_xml.empty())
        {
          RCLCPP_INFO(
              robot_node->get_logger(),
              "Bed scene assembled in memory: robot=%s bed=%s sha1=%s",
              param::config.trampoline_robot_xml.c_str(),
              param::config.bed_xml.c_str(),
              param::FileSha1(param::config.bed_xml).c_str());
        }
        motor_curve = std::make_unique<MotorCurveLimiter>(
            MotorCurveLimiter::FromModel(m, param::config.motor_curve));
        if (motor_curve->enabled())
        {
          const auto& bus_cfg = motor_curve->bus_limit_config();
          RCLCPP_INFO(
              robot_node->get_logger(),
              "Motor T-omega curve enabled: mode=%s boost=%s bus_voltage=%.2fV (nominal=%.2fV, override_xml_ctrlrange=%s, actuators=%zu, bus_limit=%s action=%s max_current=%.1fA trip_duration=%.4fs instant_max_current=%.1fA max_regen=%.1fAx%d idle_power=%.1fW r_eq=%.4fOhm r_batt=%.4fOhm)",
              param::config.motor_curve.mode.c_str(),
              param::config.boost ? "true" : "false",
              motor_curve->bus_voltage_v(),
              motor_curve->nominal_voltage_v(),
              motor_curve->override_xml_ctrlrange() ? "true" : "false",
              motor_curve->specs().size(),
              bus_cfg.enabled ? "on" : "off",
              bus_cfg.action.c_str(),
              bus_cfg.max_current_a,
              bus_cfg.trip_duration_s,
              bus_cfg.instant_max_current_a,
              bus_cfg.max_regen_current_a,
              bus_cfg.regen_trip_substeps,
              bus_cfg.idle_power_w,
              bus_cfg.motor_r_eq_ohm,
              bus_cfg.battery_internal_resistance_ohm);
        }
        else
        {
          RCLCPP_INFO(robot_node->get_logger(), "Motor T-omega curve disabled (XML ctrlrange only)");
        }
        robot_bridge = CreateRos2Bridge(robot_node, m, d);
        if (motor_curve)
        {
          robot_bridge->SetBusTelemetry(motor_curve->last_telemetry());
        }
        if (param::config.inertial_gt &&
            mj_name2id(m, mjOBJ_BODY, "base_link") >= 0)
        {
          inertial_gt_publisher =
              std::make_unique<inertial_gt::Publisher>(robot_node, m);
        }
        if (!param::config.episode_monitor.empty() ||
            param::config.episode_services)
        {
          episode_monitor =
              CreateEpisodeMonitor(param::config.episode_monitor, m);
          auto manager = std::make_unique<EpisodeManager>(
              robot_node, m, param::config.episode_timeout_s);
          episode_manager = std::move(manager);
        }
        if (param::config.aerial_disturbance.enabled)
        {
          aerial_disturbance =
              std::make_unique<AerialDisturbance>(m, param::config.aerial_disturbance);
          RCLCPP_INFO(
              robot_node->get_logger(), "[aerial_disturbance] %s",
              aerial_disturbance->ConfigJson().c_str());
        }
      }
      catch (const std::exception& error)
      {
        std::fprintf(stderr, "Failed to start ROS 2 bridge: %s\n", error.what());
        physics_failed.store(true);
        sim->exitrequest.store(true);
      }

      if (!sim->exitrequest.load() && depth_camera)
      {
        std::string camera_error;
        if (!depth_camera->Start(m, &camera_error))
        {
          std::fprintf(stderr, "Failed to start depth camera: %s\n", camera_error.c_str());
          physics_failed.store(true);
          sim->exitrequest.store(true);
        }
      }
      if (!sim->exitrequest.load() && video_recorder)
      {
        std::string video_error;
        if (!video_recorder->Start(m, &video_error))
        {
          std::fprintf(stderr, "Failed to start video recorder: %s\n", video_error.c_str());
          physics_failed.store(true);
          sim->exitrequest.store(true);
        }
      }
    }
    else
    {
      sim->LoadMessageClear();
      physics_failed.store(true);
      sim->exitrequest.store(true);
    }
  }

  PhysicsLoop(*sim, viewer_enabled);

  // delete everything we allocated
  sim->exitrequest.store(true);
  const std::unique_lock<std::recursive_mutex> lock(sim->mtx);
  if (video_recorder)
  {
    video_recorder->Stop();
    video_recorder.reset();
  }
  if (depth_camera)
  {
    depth_camera->Stop();
    depth_camera.reset();
  }
  free(ctrlnoise);
  ctrlnoise = nullptr;
  motor_curve.reset();
  aerial_disturbance.reset();
  inertial_gt_publisher.reset();
  episode_monitor.reset();
  mj_deleteData(d);
  mj_deleteModel(m);
  d = nullptr;
  m = nullptr;
}
//------------------------------------------ main --------------------------------------------------

// machinery for replacing command line error by a macOS dialog box when running under Rosetta
#if defined(__APPLE__) && defined(__AVX__)
extern void DisplayErrorDialogBox(const char *title, const char *msg);
static const char *rosetta_error_msg = nullptr;
__attribute__((used, visibility("default"))) extern "C" void _mj_rosettaError(const char *msg)
{
  rosetta_error_msg = msg;
}
#endif

// user keyboard callback (chains to Simulate's internal key handler to preserve default controls)
void user_key_cb(GLFWwindow* window, int key, int scancode, int act, int mods) {
  if (act==GLFW_PRESS)
  {
    if(param::config.enable_elastic_band == 1) {
      if (key==GLFW_KEY_9) {
        elastic_band.enable_ = !elastic_band.enable_;
      } else if (key==GLFW_KEY_7 || key==GLFW_KEY_UP) {
        elastic_band.length_ -= 0.1;
      } else if (key==GLFW_KEY_8 || key==GLFW_KEY_DOWN) {
        elastic_band.length_ += 0.1;
      }
    }
    if(key==GLFW_KEY_BACKSPACE && m && d) {
      mj_resetData(m, d);
      if (motor_curve)
      {
        motor_curve->Reset();
      }
      reset_frame0_guard = true;
      mj_forward(m, d);
    }
  }

  // forward to internal handler so that default UI/camera shortcuts still work
  if (window) {
    void* ptr = glfwGetWindowUserPointer(window);
    if (ptr) {
      auto* adapter = static_cast<mj::GlfwAdapter*>(ptr);
      // call underlying handler to keep MuJoCo viewer controls
      if (adapter) {
        adapter->OnKey(key, scancode, act);
      }
    }
  }
}

// run event loop
int main(int argc, char **argv)
{
  // display an error if running on macOS under Rosetta 2
#if defined(__APPLE__) && defined(__AVX__)
  if (rosetta_error_msg)
  {
    DisplayErrorDialogBox("Rosetta 2 is not supported", rosetta_error_msg);
    std::exit(1);
  }
#endif

  // print version, check compatibility
  std::printf("MuJoCo version %s\n", mj_versionString());
  if (mjVERSION_HEADER != mj_version())
  {
    mju_error("Headers and library have different versions");
  }

  // scan for libraries in the plugin directory to load additional plugins
  scanPluginLibraries();

  mjvCamera cam;
  mjv_defaultCamera(&cam);

  mjvOption opt;
  mjv_defaultOption(&opt);

  mjvPerturb pert;
  mjv_defaultPerturb(&pert);

  std::vector<std::string> arguments;
  try
  {
    arguments = rclcpp::init_and_remove_ros_arguments(argc, argv);
    const auto share_directory = std::filesystem::path(
        ament_index_cpp::get_package_share_directory("unitree_mujoco"));

    std::vector<char*> argument_pointers;
    argument_pointers.reserve(arguments.size());
    for (auto& argument : arguments)
    {
      argument_pointers.push_back(argument.data());
    }
    param::helper(static_cast<int>(argument_pointers.size()), argument_pointers.data(),
                  share_directory / "config" / "config.yaml");
    payload_random.seed(static_cast<std::uint32_t>(param::config.payload_seed));
    if (param::config.robot_scene.is_relative())
    {
      param::config.robot_scene = share_directory / "unitree_robots" /
                                  param::config.robot / param::config.robot_scene;
    }

    robot_node = std::make_shared<rclcpp::Node>("unitree_mujoco");
    if (param::config.depth_camera.enabled)
    {
      const auto camera_options = rclcpp::NodeOptions().use_global_arguments(false);
      camera_node = std::make_shared<rclcpp::Node>("camera", "/camera", camera_options);
      depth_camera =
          std::make_unique<DepthCameraPublisher>(camera_node, param::config.depth_camera, model_mutex);
    }
    if (!param::config.record_video.empty())
    {
      VideoRecorder::Config rec_cfg;
      rec_cfg.output_path = param::config.record_video;
      rec_cfg.width = param::config.record_width;
      rec_cfg.height = param::config.record_height;
      rec_cfg.fps = param::config.record_fps;
      video_recorder = std::make_unique<VideoRecorder>(rec_cfg, model_mutex);
    }
  }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "Failed to initialize unitree_mujoco: %s\n", error.what());
    video_recorder.reset();
    depth_camera.reset();
    camera_node.reset();
    robot_node.reset();
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
    return EXIT_FAILURE;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(robot_node);
  if (camera_node)
  {
    executor.add_node(camera_node);
  }
  std::thread executor_thread([&executor]() { executor.spin(); });

  // Simulate still owns synchronization state in no-viewer mode, but its GLFW
  // window is hidden and its render loop is never entered.
  auto platform_ui = std::make_unique<mj::GlfwAdapter>();
  if (param::config.no_viewer)
  {
    glfwHideWindow(platform_ui->window_);
  }
  auto sim = std::make_unique<mj::Simulate>(
      std::move(platform_ui), &cam, &opt, &pert, /* is_passive = */ false);

  // start physics thread
  std::thread physicsthreadhandle(
      &PhysicsThread, sim.get(), param::config.robot_scene.c_str(), !param::config.no_viewer);
  if (param::config.no_viewer)
  {
    physicsthreadhandle.join();
  }
  else
  {
    // start simulation UI loop (blocking call)
    glfwSetKeyCallback(
        static_cast<mj::GlfwAdapter*>(sim->platform_ui.get())->window_, user_key_cb);
    sim->RenderLoop();
    sim->exitrequest.store(true);
    physicsthreadhandle.join();
  }

  if (episode_manager)
  {
    episode_manager->Shutdown();
  }
  executor.cancel();
  if (rclcpp::ok())
  {
    rclcpp::shutdown();
  }
  executor_thread.join();
  episode_manager.reset();
  robot_bridge.reset();
  camera_node.reset();
  robot_node.reset();
  return physics_failed.load() ? EXIT_FAILURE : EXIT_SUCCESS;
}
