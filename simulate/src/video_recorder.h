#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <mujoco/mujoco.h>

// Offscreen MuJoCo + ffmpeg MP4 recorder running in a dedicated hidden GL thread.
class VideoRecorder
{
public:
  struct Config
  {
    std::filesystem::path output_path;
    int width = 1280;
    int height = 720;
    double fps = 50.0;
    std::string track_body_name = "base_link";
  };

  VideoRecorder(Config config, std::mutex& model_mutex);
  ~VideoRecorder();

  VideoRecorder(const VideoRecorder&) = delete;
  VideoRecorder& operator=(const VideoRecorder&) = delete;

  bool ConfigureModel(mjModel* model, std::string* error);
  bool Start(const mjModel* model, std::string* error);

  // Caller must hold the simulation mutex around access to `data`.
  void CaptureIfDue(const mjData* data);
  void Stop();

private:
  void RenderingLoop();
  void RenderFrame(mjData* data);
  void CompleteInitialization(bool success, std::string error = {});

  Config config_;
  const mjModel* model_ = nullptr;
  std::mutex& model_mutex_;
  int track_body_id_ = -1;

  mjData* pending_data_ = nullptr;
  mjData* render_data_ = nullptr;
  mjvCamera render_camera_{};
  mjvOption render_option_{};
  mjvScene render_scene_{};
  mjrContext render_context_{};
  mjrRect viewport_{};

  std::vector<unsigned char> rgb_raw_;
  std::vector<unsigned char> rgb_flipped_;
  void* ffmpeg_pipe_ = nullptr;

  double last_captured_sim_time_ = -1.0;

  std::thread rendering_thread_;
  std::atomic_bool running_{false};
  mutable std::mutex data_mutex_;
  std::condition_variable data_cv_;
  std::condition_variable initialization_cv_;
  bool stop_requested_ = false;
  bool frame_pending_ = false;
  bool initialization_complete_ = false;
  bool initialization_success_ = false;
  std::string initialization_error_;
};
