#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>

#include "load_scene.h"

namespace
{
// The ROS 2 bridge reads joint positions, velocities and torques by position in sensordata.
bool JointSensorsComeFirst(const mjModel* m)
{
  const int types[] = {mjSENS_JOINTPOS, mjSENS_JOINTVEL, mjSENS_JOINTACTFRC};
  if (m->nsensor < 3 * m->nu)
  {
    return false;
  }
  for (int i = 0; i < 3 * m->nu; ++i)
  {
    if (m->sensor_type[i] != types[i / m->nu] || m->sensor_adr[i] != i ||
        m->sensor_objid[i] != m->actuator_trnid[2 * (i % m->nu)])
    {
      return false;
    }
  }
  return true;
}

int RunSmoke(const char* label, const mjModel* m)
{
  if (!JointSensorsComeFirst(m))
  {
    std::fprintf(stderr, "Joint sensors are not in motor order: %s\n", label);
    return 7;
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m), mj_deleteData);
  if (!d)
  {
    return 2;
  }
  for (int step = 0; step < 1000; ++step)
  {
    const double previous = d->time;
    mj_step(m, d.get());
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
  if (argc != 3 && argc != 4)
  {
    std::fprintf(stderr, "Usage: %s <robot.xml> <scene.xml> [bed.xml]\n", argv[0]);
    return 2;
  }
  try
  {
    return RunSmoke(argv[2], LoadScene(argv[1], argv[2], argc == 4 ? argv[3] : "").get());
  }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "FAIL %s: %s\n", argv[2], error.what());
    return 1;
  }
}
