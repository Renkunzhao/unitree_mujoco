#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>

#include "bed_scene.h"

namespace
{
int RunSmoke(const char* label, const char* file, const mjVFS* vfs)
{
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(file, vfs, error, sizeof(error)), mj_deleteModel);
  if (!m)
  {
    std::fprintf(stderr, "FAIL %s: %s\n", label, error);
    return 1;
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
  if (!d)
  {
    return 2;
  }
  for (int step = 0; step < 1000; ++step)
  {
    const double previous = d->time;
    mj_step(m.get(), d.get());
    if (d->time <= previous)
    {
      std::fprintf(stderr, "Time reset: %s\n", label);
      return 3;
    }
    for (int i = 0; i < m->nq; ++i)
    {
      if (!std::isfinite(d->qpos[i]))
      {
        return 4;
      }
    }
    for (int i = 0; i < m->nv; ++i)
    {
      if (!std::isfinite(d->qvel[i]))
      {
        return 5;
      }
    }
    for (int i = 0; i < mjNWARNING; ++i)
    {
      if (d->warning[i].number)
      {
        std::fprintf(stderr, "Warning %d: %s\n", i, label);
        return 6;
      }
    }
  }
  std::printf(
      "PASS MuJoCo %s nq=%lld nv=%lld flex=%lld time=%.3f %s\n",
      mj_versionString(),
      (long long)m->nq,
      (long long)m->nv,
      (long long)m->nflex,
      d->time,
      label);
  return 0;
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc == 4 && std::string(argv[1]) == "--trampoline-bed")
  {
    try
    {
      const std::filesystem::path scene_path(argv[2]);
      const std::string bed_arg(argv[3]);
      const param::Go2BedSpec spec = param::ResolveGo2Bed(bed_arg);
      const std::string xml = param::BuildGo2TrampolineSceneXml(scene_path, spec);
      param::ScopedMjVfs vfs;
      vfs.AddBuffer(scene_path.string(), xml);
      return RunSmoke(bed_arg.c_str(), scene_path.c_str(), vfs.get());
    }
    catch (const std::exception& exc)
    {
      std::fprintf(stderr, "FAIL %s: %s\n", argv[3], exc.what());
      return 1;
    }
  }
  for (int arg = 1; arg < argc; ++arg)
  {
    const int rc = RunSmoke(argv[arg], argv[arg], nullptr);
    if (rc != 0)
    {
      return rc;
    }
  }
  return 0;
}
