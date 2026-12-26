#pragma once

#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include <mujoco/mujoco.h>

#include "scene_builder.h"

using ScenePtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;

// Compiles a robot in a scene the way the simulator does.
inline ScenePtr LoadScene(
    const std::filesystem::path& robot_xml,
    const std::filesystem::path& scene_xml,
    const std::filesystem::path& bed_xml = {})
{
  param::ScopedMjVfs vfs;
  vfs.AddBuffer(scene_xml.string(), param::BuildSceneXml(robot_xml, scene_xml, bed_xml));
  char error[2048]{};
  ScenePtr model(mj_loadXML(scene_xml.c_str(), vfs.get(), error, sizeof(error)), mj_deleteModel);
  if (!model)
  {
    throw std::runtime_error("cannot load " + scene_xml.string() + ": " + error);
  }
  return model;
}
