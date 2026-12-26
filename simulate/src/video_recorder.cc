#include "video_recorder.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <utility>

#include <GLFW/glfw3.h>

VideoRecorder::VideoRecorder(Config config, std::mutex& model_mutex)
    : config_(std::move(config)), model_mutex_(model_mutex)
{
}

VideoRecorder::~VideoRecorder()
{
  Stop();
}

bool VideoRecorder::ConfigureModel(mjModel* model, std::string* error)
{
  if (!model)
  {
    *error = "VideoRecorder requires a compiled MuJoCo model";
    return false;
  }
  if (config_.width <= 0 || config_.height <= 0 || config_.fps <= 0.0)
  {
    *error = "VideoRecorder width, height, and fps must be positive";
    return false;
  }
  if (model->vis.global.offwidth < config_.width)
  {
    model->vis.global.offwidth = config_.width;
  }
  if (model->vis.global.offheight < config_.height)
  {
    model->vis.global.offheight = config_.height;
  }
  track_body_id_ = mj_name2id(model, mjOBJ_BODY, config_.track_body_name.c_str());
  model_ = model;
  return true;
}

bool VideoRecorder::Start(const mjModel* model, std::string* error)
{
  if (model_ != model || !model_)
  {
    *error = "VideoRecorder model must be configured before Start";
    return false;
  }
  if (running_.load() || rendering_thread_.joinable())
  {
    *error = "VideoRecorder is already running";
    return false;
  }

  std::error_code ec;
  if (config_.output_path.has_parent_path())
  {
    std::filesystem::create_directories(config_.output_path.parent_path(), ec);
    if (ec)
    {
      *error = "failed to create video output directory: " + ec.message();
      return false;
    }
  }

  pending_data_ = mj_makeData(model_);
  render_data_ = mj_makeData(model_);
  if (!pending_data_ || !render_data_)
  {
    *error = "failed to allocate VideoRecorder snapshot buffers";
    Stop();
    return false;
  }

  const std::size_t row_bytes = static_cast<std::size_t>(config_.width) * 3U;
  const std::size_t buf_bytes = row_bytes * static_cast<std::size_t>(config_.height);
  rgb_raw_.resize(buf_bytes);
  rgb_flipped_.resize(buf_bytes);

  const std::string quoted_out = config_.output_path.string();
  if (quoted_out.find('\'') != std::string::npos)
  {
    *error = "record_video path cannot contain single quotes";
    Stop();
    return false;
  }
  std::ostringstream cmd;
  cmd << "ffmpeg -loglevel error -y -f rawvideo -pixel_format rgb24 -video_size "
      << config_.width << "x" << config_.height << " -framerate " << config_.fps
      << " -i - -c:v libx264 -preset fast -crf 18 -pix_fmt yuv420p '" << quoted_out << "'";
  FILE* pipe = popen(cmd.str().c_str(), "w");
  if (!pipe)
  {
    *error = "failed to launch ffmpeg pipe for VideoRecorder";
    Stop();
    return false;
  }
  ffmpeg_pipe_ = pipe;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    stop_requested_ = false;
    frame_pending_ = false;
    initialization_complete_ = false;
    initialization_success_ = false;
    initialization_error_.clear();
  }
  last_captured_sim_time_ = -1.0;

  rendering_thread_ = std::thread(&VideoRecorder::RenderingLoop, this);
  std::unique_lock<std::mutex> lock(data_mutex_);
  initialization_cv_.wait(lock, [this] { return initialization_complete_; });
  if (!initialization_success_)
  {
    *error = initialization_error_;
    lock.unlock();
    Stop();
    return false;
  }
  return true;
}

void VideoRecorder::CompleteInitialization(bool success, std::string error)
{
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    initialization_success_ = success;
    initialization_error_ = std::move(error);
    initialization_complete_ = true;
    running_.store(success);
  }
  initialization_cv_.notify_one();
}

void VideoRecorder::CaptureIfDue(const mjData* data)
{
  if (!running_.load() || !data)
  {
    return;
  }
  const double sim_t = static_cast<double>(data->time);
  const double period = 1.0 / config_.fps;
  if (last_captured_sim_time_ >= 0.0 && sim_t >= last_captured_sim_time_)
  {
    if (sim_t - last_captured_sim_time_ < period - 1.0e-6)
    {
      return;
    }
    last_captured_sim_time_ += period;
    if (sim_t - last_captured_sim_time_ > 2.0 * period)
    {
      last_captured_sim_time_ = sim_t;
    }
  }
  else
  {
    last_captured_sim_time_ = sim_t;
  }

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (stop_requested_)
    {
      return;
    }
    mjv_copyData(pending_data_, model_, data);
    frame_pending_ = true;
  }
  data_cv_.notify_one();
}

void VideoRecorder::RenderingLoop()
{
  if (!glfwInit())
  {
    CompleteInitialization(false, "GLFW initialization failed for VideoRecorder");
    return;
  }

  glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  GLFWwindow* window = glfwCreateWindow(1, 1, "unitree_mujoco_video_recorder", nullptr, nullptr);
  glfwDefaultWindowHints();
  if (!window)
  {
    const char* description = nullptr;
    const int code = glfwGetError(&description);
    CompleteInitialization(
        false,
        "failed to create hidden GLFW video context (" + std::to_string(code) + "): " +
            (description ? description : "unknown error"));
    return;
  }

  glfwMakeContextCurrent(window);
  glfwSwapInterval(0);

  mjv_defaultCamera(&render_camera_);
  render_camera_.type = mjCAMERA_FREE;
  render_camera_.distance = 3.15;
  render_camera_.azimuth = 130.0;
  render_camera_.elevation = -15.0;
  render_camera_.orthographic = 0;

  mjv_defaultOption(&render_option_);
  for (int i = 0; i < mjNGROUP; ++i)
  {
    render_option_.geomgroup[i] = 0;
    render_option_.sitegroup[i] = 0;
    render_option_.tendongroup[i] = 0;
  }
  render_option_.geomgroup[0] = 1;
  render_option_.geomgroup[2] = 1;
  render_option_.tendongroup[2] = 1;
  render_option_.flags[mjVIS_TENDON] = 1;
  render_option_.flags[mjVIS_RANGEFINDER] = 0;

  mjv_defaultScene(&render_scene_);
  mjr_defaultContext(&render_context_);
  mjv_makeScene(model_, &render_scene_, 4000);
  mjr_makeContext(model_, &render_context_, mjFONTSCALE_150);
  mjr_resizeOffscreen(config_.width, config_.height, &render_context_);
  mjr_setBuffer(mjFB_OFFSCREEN, &render_context_);
  viewport_ = {0, 0, config_.width, config_.height};

  if (!render_context_.glInitialized || render_context_.currentBuffer != mjFB_OFFSCREEN ||
      render_context_.offWidth < config_.width || render_context_.offHeight < config_.height)
  {
    mjr_freeContext(&render_context_);
    mjv_freeScene(&render_scene_);
    glfwDestroyWindow(window);
    CompleteInitialization(false, "MuJoCo failed to initialize VideoRecorder offscreen framebuffer");
    return;
  }

  CompleteInitialization(true);

  while (true)
  {
    {
      std::unique_lock<std::mutex> lock(data_mutex_);
      data_cv_.wait(lock, [this] { return frame_pending_ || stop_requested_; });
      if (stop_requested_)
      {
        break;
      }
      std::swap(pending_data_, render_data_);
      frame_pending_ = false;
    }
    RenderFrame(render_data_);
  }

  running_.store(false);
  mjr_freeContext(&render_context_);
  mjv_freeScene(&render_scene_);
  glfwDestroyWindow(window);
}

void VideoRecorder::RenderFrame(mjData* data)
{
  double bx = 0.0;
  double by = 0.0;
  double bz = 0.30;
  if (track_body_id_ >= 0)
  {
    bx = static_cast<double>(data->xpos[3 * track_body_id_ + 0]);
    by = static_cast<double>(data->xpos[3 * track_body_id_ + 1]);
    bz = static_cast<double>(data->xpos[3 * track_body_id_ + 2]);
  }
  render_camera_.lookat[0] = 0.55 * bx;
  render_camera_.lookat[1] = 0.55 * by;
  render_camera_.lookat[2] = 0.32 + 0.50 * std::max(0.0, bz - 0.30);

  {
    std::lock_guard<std::mutex> lock(model_mutex_);
    mjv_updateScene(
        model_, data, &render_option_, nullptr, &render_camera_, mjCAT_ALL, &render_scene_);
  }
  mjr_render(viewport_, &render_scene_, &render_context_);
  mjr_readPixels(rgb_raw_.data(), nullptr, viewport_, &render_context_);

  const std::size_t row_bytes = static_cast<std::size_t>(config_.width) * 3U;
  for (int y = 0; y < config_.height; ++y)
  {
    const unsigned char* src =
        rgb_raw_.data() + static_cast<std::size_t>(config_.height - 1 - y) * row_bytes;
    unsigned char* dst = rgb_flipped_.data() + static_cast<std::size_t>(y) * row_bytes;
    std::memcpy(dst, src, row_bytes);
  }
  FILE* pipe = static_cast<FILE*>(ffmpeg_pipe_);
  if (pipe)
  {
    std::fwrite(rgb_flipped_.data(), 1U, rgb_flipped_.size(), pipe);
  }
}

void VideoRecorder::Stop()
{
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    stop_requested_ = true;
    frame_pending_ = false;
  }
  data_cv_.notify_one();
  initialization_cv_.notify_one();

  if (rendering_thread_.joinable())
  {
    rendering_thread_.join();
  }
  running_.store(false);

  if (ffmpeg_pipe_)
  {
    FILE* pipe = static_cast<FILE*>(ffmpeg_pipe_);
    std::fflush(pipe);
    pclose(pipe);
    ffmpeg_pipe_ = nullptr;
  }
  if (pending_data_)
  {
    mj_deleteData(pending_data_);
    pending_data_ = nullptr;
  }
  if (render_data_)
  {
    mj_deleteData(render_data_);
    render_data_ = nullptr;
  }
}
