#include <mujoco/mujoco.h>

#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include "aerial_disturbance.h"
#include "param.h"

namespace
{
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
using Transition = AerialDisturbance::Transition;
using Phase = AerialDisturbance::Phase;
using Vec3 = std::array<double, 3>;

void Check(bool condition, const std::string& label)
{
  if (!condition)
  {
    throw std::runtime_error(label);
  }
}

void CheckNear(double actual, double expected, double tol, const std::string& label)
{
  if (!std::isfinite(actual) || std::abs(actual - expected) > tol)
  {
    throw std::runtime_error(
        label + ": expected " + std::to_string(expected) + ", got " + std::to_string(actual));
  }
}

template <typename Fn>
void CheckThrows(Fn&& fn, const std::string& needle, const std::string& label)
{
  try
  {
    fn();
  }
  catch (const std::exception& error)
  {
    if (std::string(error.what()).find(needle) == std::string::npos)
    {
      throw std::runtime_error(label + ": unexpected message: " + error.what());
    }
    return;
  }
  throw std::runtime_error(label + ": expected an exception");
}

ModelPtr LoadModel(const std::filesystem::path& path, const mjVFS* vfs = nullptr)
{
  char error[1024]{};
  ModelPtr model(mj_loadXML(path.c_str(), vfs, error, sizeof(error)), mj_deleteModel);
  if (!model)
  {
    throw std::runtime_error("cannot load " + path.string() + ": " + error);
  }
  return model;
}

DataPtr MakeData(const mjModel* m)
{
  DataPtr data(mj_makeData(m), mj_deleteData);
  if (!data)
  {
    throw std::runtime_error("mj_makeData failed");
  }
  return data;
}

param::AerialDisturbanceConfig Spec(const std::string& yaml)
{
  param::AerialDisturbanceConfig cfg;
  param::load_aerial_disturbance_yaml(YAML::Load(yaml), cfg);
  return cfg;
}

int BaseBody(const mjModel* m)
{
  const int body = mj_name2id(m, mjOBJ_BODY, "base_link");
  Check(body > 0, "model has no base_link");
  return body;
}

int FreeJoint(const mjModel* m)
{
  const int joint = m->body_jntadr[BaseBody(m)];
  Check(joint >= 0 && m->jnt_type[joint] == mjJNT_FREE, "base_link must carry the free joint");
  return joint;
}

// Free flight at `height_m` in the nominal stand pose (inside every joint limit) with the trunk
// spinning at `spin_body` (rad/s, trunk frame). The motors are off, so the legs swing freely.
void SetFlight(const mjModel* m, mjData* d, double height_m, const Vec3& spin_body)
{
  mj_resetData(m, d);
  const int joint = FreeJoint(m);
  d->qpos[m->jnt_qposadr[joint] + 2] = height_m;
  for (int i = 0; i < 3; ++i)
  {
    d->qvel[m->jnt_dofadr[joint] + 3 + i] = spin_body[i];
  }
  for (const char* leg : {"FR", "FL", "RR", "RL"})
  {
    const double hip = leg[1] == 'R' ? -0.1 : 0.1;
    const std::array<std::pair<const char*, double>, 3> pose{{{"hip", hip}, {"thigh", 0.9}, {"calf", -1.8}}};
    for (const auto& [name, angle] : pose)
    {
      const int id = mj_name2id(m, mjOBJ_JOINT, (std::string(leg) + "_" + name + "_joint").c_str());
      Check(id >= 0, std::string("missing joint ") + leg + "_" + name + "_joint");
      d->qpos[m->jnt_qposadr[id]] = angle;
    }
  }
  mj_forward(m, d);
}

// Trunk angular speed straight from the free joint (not through the code under test).
double TrunkSpin(const mjModel* m, const mjData* d)
{
  return mju_norm3(d->qvel + m->jnt_dofadr[FreeJoint(m)] + 3);
}

bool SameState(const mjModel* m, const mjData* a, const mjData* b)
{
  return a->time == b->time && std::memcmp(a->qpos, b->qpos, sizeof(mjtNum) * m->nq) == 0 &&
         std::memcmp(a->qvel, b->qvel, sizeof(mjtNum) * m->nv) == 0;
}

const mjtNum* Torque(const mjData* d, int body)
{
  return d->xfrc_applied + 6 * body + 3;
}

bool IsZero3(const mjtNum* v)
{
  return v[0] == 0.0 && v[1] == 0.0 && v[2] == 0.0;
}

struct Momentum
{
  Vec3 angular{};  // about the robot's centre of mass, world frame
  Vec3 linear_velocity{};
};

Momentum WholeBody(const mjModel* m, const mjData* d)
{
  DataPtr copy = MakeData(m);
  mj_copyData(copy.get(), m, d);
  mj_forward(m, copy.get());
  mj_subtreeVel(m, copy.get());
  const int root = BaseBody(m);
  Momentum out;
  for (int i = 0; i < 3; ++i)
  {
    out.angular[i] = copy->subtree_angmom[3 * root + i];
    out.linear_velocity[i] = copy->subtree_linvel[3 * root + i];
  }
  return out;
}

double Norm(const Vec3& v)
{
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

const char kBodyYawSpec[] =
    "enabled: true\n"
    "label: unit_body_yaw\n"
    "frame: body\n"
    "angular_impulse_nms: [0.0, 0.0, 0.3]\n"
    "duration_s: 0.02\n"
    "airborne_delay_s: 0.02\n"
    "min_spin_rate_rad_s: 6.0\n"
    "contact_force_threshold_n: 1.0\n";

void TestConfigParsingAndValidation(const std::filesystem::path& config_path)
{
  Check(!param::AerialDisturbanceConfig{}.enabled, "default spec must be disabled");
  Check(!param::SimulationConfig{}.aerial_disturbance.enabled, "default simulation config must be disabled");

  // The standard Go2 robot config and evaluation overlay never turn it on.
  const auto eval_go2 = config_path.parent_path() / "eval_go2.yaml";
  param::config = param::SimulationConfig{};
  param::config.aerial_disturbance.enabled = true;
  param::config.load_from_yaml(config_path, std::nullopt, eval_go2);
  Check(!param::config.aerial_disturbance.enabled, "go2.yaml + eval_go2.yaml must leave it disabled");
  Check(param::config.episode_services, "eval_go2.yaml provides episode services");

  const auto full = Spec(kBodyYawSpec);
  Check(full.enabled && full.label == "unit_body_yaw" && full.frame == "body" &&
            full.body == "base_link",
        "full spec strings");
  CheckNear(full.angular_impulse_nms[2], 0.3, 0.0, "full spec impulse z");
  CheckNear(full.duration_s, 0.02, 0.0, "full spec duration");
  CheckNear(full.airborne_delay_s, 0.02, 0.0, "full spec airborne delay");
  CheckNear(full.min_spin_rate_rad_s, 6.0, 0.0, "full spec spin gate");
  CheckNear(full.contact_force_threshold_n, 1.0, 0.0, "full spec contact threshold");

  const auto minimal = Spec("enabled: true\nangular_impulse_nms: [0.1, 0, 0]\n");
  const param::AerialDisturbanceConfig defaults;
  Check(minimal.body == defaults.body && minimal.frame == defaults.frame &&
            minimal.duration_s == defaults.duration_s &&
            minimal.airborne_delay_s == defaults.airborne_delay_s &&
            minimal.min_spin_rate_rad_s == defaults.min_spin_rate_rad_s &&
            minimal.contact_force_threshold_n == defaults.contact_force_threshold_n,
        "omitted keys keep the documented defaults");

  Check(!Spec("enabled: false\n").enabled, "enabled: false stays disabled");
  Check(!Spec("enabled: false\nangular_impulse_nms: [0, 0, 0]\n").enabled, "disabled zero impulse is legal");

  const std::string ok = "enabled: true\nangular_impulse_nms: [0, 0, 0.3]\n";
  CheckThrows([] { Spec("[1, 2, 3]"); }, "must be a YAML map", "non-map");
  CheckThrows([] { Spec("angular_impulse_nms: [0, 0, 0.3]\n"); }, "enabled is required", "missing enabled");
  CheckThrows([&] { Spec(ok + "duration: 0.02\n"); }, "unknown key 'duration'", "unknown key");
  CheckThrows([] { Spec("enabled: true\n"); }, "non-zero when enabled", "enabled without impulse");
  CheckThrows([] { Spec("enabled: true\nangular_impulse_nms: [0, 0, 0]\n"); }, "non-zero when enabled",
              "enabled zero impulse");
  CheckThrows([] { Spec("enabled: true\nangular_impulse_nms: [0, 0.3]\n"); }, "exactly 3 values",
              "impulse with two components");
  CheckThrows([] { Spec("enabled: true\nangular_impulse_nms: [0, .nan, 0.3]\n"); }, "non-finite",
              "NaN impulse");
  CheckThrows([] { Spec("enabled: true\nangular_impulse_nms: [0, 0, 25.0]\n"); }, "at most", "impulse above the cap");
  CheckThrows([&] { Spec(ok + "duration_s: 0\n"); }, "duration_s", "zero duration");
  CheckThrows([&] { Spec(ok + "duration_s: -0.02\n"); }, "duration_s", "negative duration");
  CheckThrows([&] { Spec(ok + "duration_s: 0.5\n"); }, "duration_s", "duration above the cap");
  CheckThrows([&] { Spec(ok + "duration_s: .inf\n"); }, "duration_s", "infinite duration");
  CheckThrows([&] { Spec(ok + "airborne_delay_s: -0.01\n"); }, "airborne_delay_s", "negative airborne delay");
  CheckThrows([&] { Spec(ok + "airborne_delay_s: 3.0\n"); }, "airborne_delay_s", "airborne delay above the cap");
  CheckThrows([&] { Spec(ok + "min_spin_rate_rad_s: -1\n"); }, "min_spin_rate_rad_s", "negative spin gate");
  CheckThrows([&] { Spec(ok + "contact_force_threshold_n: -1\n"); }, "contact_force_threshold_n",
              "negative contact threshold");
  CheckThrows([&] { Spec(ok + "frame: local\n"); }, "'body' or 'world'", "unknown frame");
  CheckThrows([&] { Spec(ok + "body: \"\"\n"); }, "body non-empty", "empty body");
  CheckThrows([&] { Spec(ok + "label: \"a b\"\n"); }, "may only use", "label with a space");

  // A rejected spec must leave the previous value untouched.
  param::AerialDisturbanceConfig keep = full;
  CheckThrows([&] { param::load_aerial_disturbance_yaml(YAML::Load(ok + "frame: local\n"), keep); },
              "'body' or 'world'", "rejected spec");
  Check(keep.label == "unit_body_yaw" && keep.frame == "body", "rejected spec must not be half-applied");
}

void TestCommandLineOptIn(const std::filesystem::path& config_path)
{
  const auto eval_go2 = config_path.parent_path() / "eval_go2.yaml";
  const auto dir = std::filesystem::temp_directory_path() /
                   ("aerial_disturbance_test_" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir);
  const auto spec_path = dir / "spec.yaml";
  const auto off_path = dir / "off.yaml";
  std::ofstream(spec_path) << kBodyYawSpec;
  std::ofstream(off_path) << "enabled: false\n";

  const auto run = [&](std::vector<std::string> args) {
    args.insert(args.begin(), "unitree_mujoco");
    std::vector<char*> argv;
    for (auto& arg : args)
    {
      argv.push_back(arg.data());
    }
    param::config = param::SimulationConfig{};
    param::helper(static_cast<int>(argv.size()), argv.data(), config_path);
  };
  const std::string config = config_path.string();
  const std::string eval = eval_go2.string();

  run({"--config", config, "--eval", eval});
  Check(!param::config.aerial_disturbance.enabled, "no flag: disabled");

  run({"--config", config, "--eval", eval, "--aerial-disturbance", spec_path.string()});
  Check(param::config.aerial_disturbance.enabled &&
            param::config.aerial_disturbance.label == "unit_body_yaw",
        "flag: enabled with the file's values");
  CheckNear(param::config.aerial_disturbance.angular_impulse_nms[2], 0.3, 0.0, "flag: impulse z");

  run({"--config", config, "--eval", eval, "--aerial-disturbance", off_path.string()});
  Check(!param::config.aerial_disturbance.enabled, "flag with enabled: false stays disabled");

  // go2.yaml alone has no episode services, so nothing could ever arm the disturbance.
  CheckThrows([&] { run({"--config", config, "--aerial-disturbance", spec_path.string()}); },
              "needs episode services", "enabled without episode services");
  run({"--config", config, "--aerial-disturbance", off_path.string()});
  CheckThrows(
      [&] { run({"--config", config, "--eval", eval, "--aerial-disturbance", (dir / "missing.yaml").string()}); },
      "missing.yaml", "missing spec file");

  std::filesystem::remove_all(dir);
  param::config = param::SimulationConfig{};
}

struct ScenarioResult
{
  std::vector<mjtNum> qpos;
  std::vector<mjtNum> qvel;
  AerialDisturbance::Record first;
  AerialDisturbance::Record second;
};

// Twin free-flight runs: `dut` carries the disturbance, `ref` never does.
ScenarioResult RunFlightScenario(const mjModel* m, const std::string& yaml, bool verbose)
{
  const int body = BaseBody(m);
  const Vec3 spin{0.0, 12.0, 0.0};
  DataPtr ref = MakeData(m);
  DataPtr dut = MakeData(m);
  SetFlight(m, ref.get(), 3.0, spin);
  SetFlight(m, dut.get(), 3.0, spin);
  const auto cfg = Spec(yaml);
  AerialDisturbance dist(m, cfg);
  Check(dist.body_id() == body, "disturbance targets base_link");
  Check(dist.steps_planned() == 10, "0.02 s at 2 ms is 10 steps");

  // Force slots of the trunk and every slot of another body belong to someone else.
  const Vec3 band_force{1.5, -2.5, 3.5};
  const std::array<double, 6> other_wrench{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  const int other = body + 1;
  const auto others_intact = [&](const mjData* d) {
    return std::memcmp(d->xfrc_applied + 6 * body, band_force.data(), sizeof(band_force)) == 0 &&
           std::memcmp(d->xfrc_applied + 6 * other, other_wrench.data(), sizeof(other_wrench)) == 0;
  };
  for (mjData* d : {ref.get(), dut.get()})
  {
    std::memcpy(d->xfrc_applied + 6 * body, band_force.data(), sizeof(band_force));
    std::memcpy(d->xfrc_applied + 6 * other, other_wrench.data(), sizeof(other_wrench));
  }

  const auto step_both = [&]() {
    mj_step(m, ref.get());
    mj_step(m, dut.get());
  };

  // 1. Before any /reset_episode the object is inert, even airborne, spinning and "running".
  Check(dist.phase() == Phase::kDisarmed, "starts disarmed");
  for (int k = 0; k < 20; ++k)
  {
    Check(dist.BeforeStep(m, dut.get(), true) == Transition::kNone, "disarmed: no transition");
    Check(IsZero3(Torque(dut.get(), body)), "disarmed: torque slots stay zero");
    step_both();
    Check(SameState(m, ref.get(), dut.get()), "disarmed: bit-identical to the undisturbed twin");
  }

  // 2. Armed by /reset_episode but the episode has not started: still inert.
  dist.Reset(dut.get(), 1);
  Check(dist.phase() == Phase::kArmed && dist.record().episode_id == 1, "Reset arms episode 1");
  for (int k = 0; k < 30; ++k)
  {
    Check(dist.BeforeStep(m, dut.get(), false) == Transition::kNone, "not running: no transition");
    Check(IsZero3(Torque(dut.get(), body)), "not running: torque slots stay zero");
    step_both();
    Check(SameState(m, ref.get(), dut.get()), "not running: bit-identical to the undisturbed twin");
  }
  Check(dist.phase() == Phase::kArmed, "still armed");
  Check(dist.RobotEnvironmentForce(m, dut.get()) == 0.0, "free flight has no environment contact");

  // 3. Episode running, airborne long enough, spinning: the window opens on this very call.
  const double t_trigger = dut->time;
  const Momentum before = WholeBody(m, dut.get());
  const double spin_at_trigger = TrunkSpin(m, dut.get());
  Check(spin_at_trigger > cfg.min_spin_rate_rad_s, "scenario keeps spinning above the gate");
  Check(dist.BeforeStep(m, dut.get(), true) == Transition::kStarted, "trigger");
  Check(dist.phase() == Phase::kActive && dist.record().triggered, "active after the trigger");
  CheckNear(dist.record().trigger_time_s, t_trigger, 0.0, "trigger time");
  Check(dist.record().airborne_s >= cfg.airborne_delay_s - 1e-12, "airborne long enough at the trigger");
  // The recorded rate comes from the last solved step, one timestep behind the state.
  CheckNear(dist.record().spin_rate_rad_s, spin_at_trigger, 0.5, "spin rate at the trigger");
  const double torque_norm = Norm(dist.torque_frame_nm());
  CheckNear(torque_norm, Norm(cfg.angular_impulse_nms) / 0.02, 1e-9, "torque = impulse / window");
  for (int k = 0; k < 10; ++k)
  {
    if (k > 0)
    {
      Check(dist.BeforeStep(m, dut.get(), true) == Transition::kNone, "inside the window");
    }
    const mjtNum* torque = Torque(dut.get(), body);
    CheckNear(std::sqrt(torque[0] * torque[0] + torque[1] * torque[1] + torque[2] * torque[2]),
              torque_norm, 1e-9, "torque magnitude inside the window");
    Check(others_intact(dut.get()), "inside the window: foreign slots untouched");
    step_both();
  }
  Check(!SameState(m, ref.get(), dut.get()), "the impulse must change the motion");

  // 4. The window closes after exactly 10 steps and the slots return to exactly zero.
  Check(dist.BeforeStep(m, dut.get(), true) == Transition::kFinished, "window end");
  Check(dist.phase() == Phase::kDone && dist.record().finished && !dist.record().aborted_on_contact,
        "finished cleanly");
  Check(dist.record().steps_applied == 10, "10 steps applied");
  CheckNear(dist.record().end_time_s, t_trigger + 0.02, 1e-9, "window length");
  Check(IsZero3(Torque(dut.get(), body)) && others_intact(dut.get()), "after the window: torque zero, foreign slots untouched");
  const AerialDisturbance::Record first = dist.record();

  // 5. The robot's angular momentum about its centre of mass changed by the delivered impulse,
  //    and its centre-of-mass velocity did not change (pure couple).
  const Momentum after = WholeBody(m, dut.get());
  const Momentum after_ref = WholeBody(m, ref.get());
  double worst_angular = 0.0;
  double worst_linear = 0.0;
  for (int i = 0; i < 3; ++i)
  {
    worst_angular = std::max(
        worst_angular,
        std::abs((after.angular[i] - after_ref.angular[i]) - first.delivered_world_nms[i]));
    worst_linear = std::max(
        worst_linear, std::abs(after.linear_velocity[i] - after_ref.linear_velocity[i]));
    CheckNear(first.delivered_frame_nms[i], cfg.angular_impulse_nms[i], 1e-12,
              "impulse delivered in the configured frame");
  }
  if (verbose)
  {
    std::printf(
        "  %s: |L| before %.4f, delivered world [%.5f %.5f %.5f], momentum mismatch %.2e N m s, "
        "CoM velocity mismatch %.2e m/s\n",
        cfg.frame.c_str(), Norm(before.angular), first.delivered_world_nms[0],
        first.delivered_world_nms[1], first.delivered_world_nms[2], worst_angular, worst_linear);
  }
  // The 2 ms semi-implicit integrator realises a torque on a trunk spinning at w with a relative
  // error of about w * dt * |1 - I_spin / I_axis|: 0.1 % (body yaw) and 4 % (world x) here at
  // 12 rad/s, and it moves the centre of mass by 3e-4 m/s. Writing the 15 N m torque into the
  // force slots instead would show up as 2e-2 m/s.
  Check(worst_angular < 0.05 * Norm(cfg.angular_impulse_nms),
        "angular momentum change equals the delivered impulse");
  Check(worst_linear < 2e-3, "a pure couple must not change the centre-of-mass velocity");
  if (cfg.frame == "world")
  {
    for (int i = 0; i < 3; ++i)
    {
      CheckNear(first.delivered_world_nms[i], cfg.angular_impulse_nms[i], 1e-12, "world frame: fixed direction");
    }
  }
  else
  {
    // The trunk pitched ~0.24 rad during the window, so the world-frame sum is a chord, not an arc.
    const double ratio = Norm(first.delivered_world_nms) / Norm(cfg.angular_impulse_nms);
    Check(ratio > 0.99 && ratio < 1.0, "body frame: the torque direction turns with the trunk");
  }

  // 6. One impulse per episode: still airborne and spinning, nothing more happens.
  for (int k = 0; k < 50; ++k)
  {
    Check(dist.BeforeStep(m, dut.get(), true) == Transition::kNone, "done: no second impulse");
    Check(IsZero3(Torque(dut.get(), body)), "done: torque slots stay zero");
    mj_step(m, dut.get());
  }
  Check(dist.record().steps_applied == 10, "record frozen after the window");

  // 7. /reset_episode re-arms it; the airborne clock restarts, so it fires on the 10th call.
  dist.Reset(dut.get(), 2);
  for (int k = 0; k < 9; ++k)
  {
    Check(dist.BeforeStep(m, dut.get(), true) == Transition::kNone, "re-armed: airborne clock restarted");
    mj_step(m, dut.get());
  }
  Check(dist.BeforeStep(m, dut.get(), true) == Transition::kStarted, "re-armed: fires again");
  Check(dist.record().episode_id == 2, "second record belongs to episode 2");
  CheckNear(dist.record().airborne_s, 0.02, 1e-12, "re-armed: airborne time at the trigger");

  // 8. A manual reset in the middle of a window clears the torque and disarms.
  mj_step(m, dut.get());
  Check(dist.BeforeStep(m, dut.get(), true) == Transition::kNone, "second window running");
  Check(!IsZero3(Torque(dut.get(), body)), "second window applies torque");
  dist.Disarm(dut.get());
  Check(dist.phase() == Phase::kDisarmed && IsZero3(Torque(dut.get(), body)) && others_intact(dut.get()),
        "Disarm clears the torque only");
  for (int k = 0; k < 20; ++k)
  {
    Check(dist.BeforeStep(m, dut.get(), true) == Transition::kNone, "disarmed after a manual reset");
    mj_step(m, dut.get());
  }
  Check(IsZero3(Torque(dut.get(), body)), "disarmed: torque stays zero");

  ScenarioResult result;
  result.qpos.assign(dut->qpos, dut->qpos + m->nq);
  result.qvel.assign(dut->qvel, dut->qvel + m->nv);
  result.first = first;
  result.second = dist.record();
  return result;
}

void TestFlightWindowImpulseAndDeterminism(const mjModel* m)
{
  const std::string world_spec =
      "enabled: true\nframe: world\nangular_impulse_nms: [0.3, 0.0, 0.0]\n";
  const ScenarioResult body_a = RunFlightScenario(m, kBodyYawSpec, true);
  const ScenarioResult body_b = RunFlightScenario(m, kBodyYawSpec, false);
  RunFlightScenario(m, world_spec, true);
  Check(body_a.qpos == body_b.qpos && body_a.qvel == body_b.qvel, "repeat run: bit-identical state");
  Check(body_a.first.trigger_time_s == body_b.first.trigger_time_s &&
            body_a.first.delivered_world_nms == body_b.first.delivered_world_nms &&
            body_a.second.trigger_time_s == body_b.second.trigger_time_s,
        "repeat run: identical records");
}

void TestSpinGate(const mjModel* m)
{
  DataPtr d = MakeData(m);
  // Airborne but turning slower than the 6 rad/s gate (a pump hop): never fires.
  SetFlight(m, d.get(), 3.0, {0.0, 2.0, 0.0});
  AerialDisturbance gated(m, Spec(kBodyYawSpec));
  gated.Reset(d.get(), 1);
  for (int k = 0; k < 100; ++k)
  {
    Check(TrunkSpin(m, d.get()) < 5.0, "scenario stays below the gate");
    Check(gated.BeforeStep(m, d.get(), true) == Transition::kNone, "below the spin gate");
    mj_step(m, d.get());
  }
  Check(gated.phase() == Phase::kArmed && IsZero3(Torque(d.get(), gated.body_id())), "spin gate holds");

  // A zero gate fires on air time alone.
  SetFlight(m, d.get(), 3.0, {0.0, 0.0, 0.0});
  AerialDisturbance ungated(
      m, Spec("enabled: true\nangular_impulse_nms: [0, 0, 0.3]\nmin_spin_rate_rad_s: 0\n"));
  ungated.Reset(d.get(), 1);
  int fired_at = -1;
  for (int k = 0; k < 30 && fired_at < 0; ++k)
  {
    if (ungated.BeforeStep(m, d.get(), true) == Transition::kStarted)
    {
      fired_at = k;
    }
    mj_step(m, d.get());
  }
  Check(fired_at == 9, "zero spin gate: fires on the 10th airborne step");
}

void TestGroundContactBlocksAndAborts(const mjModel* m)
{
  DataPtr d = MakeData(m);
  mj_resetData(m, d.get());
  for (int k = 0; k < 1500; ++k)  // drop from the XML height and come to rest on the floor
  {
    mj_step(m, d.get());
  }
  AerialDisturbance dist(
      m, Spec("enabled: true\nangular_impulse_nms: [0.3, 0, 0]\nduration_s: 0.2\n"
              "airborne_delay_s: 0.004\nmin_spin_rate_rad_s: 0\n"));
  const int body = dist.body_id();
  double weight = 0.0;
  for (int b = 1; b < m->nbody; ++b)
  {
    weight += m->body_mass[b] * 9.81;
  }
  const double resting_force = dist.RobotEnvironmentForce(m, d.get());
  std::printf("  resting on the floor: contact force %.1f N for a %.1f N robot\n", resting_force, weight);
  Check(resting_force > 0.7 * weight && resting_force < 1.3 * weight, "resting contact force is about the weight");

  dist.Reset(d.get(), 1);
  for (int k = 0; k < 200; ++k)
  {
    Check(dist.BeforeStep(m, d.get(), true) == Transition::kNone, "in contact: never fires");
    Check(IsZero3(Torque(d.get(), body)), "in contact: torque slots stay zero");
    mj_step(m, d.get());
  }
  Check(dist.phase() == Phase::kArmed, "in contact: still armed");

  // Lift the robot 5 cm: it is airborne for ~0.1 s, shorter than the 0.2 s window, so the
  // window must be cut at touchdown.
  const int joint = m->body_jntadr[body];
  d->qpos[m->jnt_qposadr[joint] + 2] += 0.05;
  mju_zero(d->qvel, m->nv);
  mj_forward(m, d.get());
  dist.Reset(d.get(), 2);
  bool started = false;
  bool finished = false;
  for (int k = 0; k < 150 && !finished; ++k)
  {
    const Transition transition = dist.BeforeStep(m, d.get(), true);
    started = started || transition == Transition::kStarted;
    finished = transition == Transition::kFinished;
    mj_step(m, d.get());
  }
  const auto& record = dist.record();
  std::printf("  touchdown inside the window: %d of %d steps applied\n", record.steps_applied, dist.steps_planned());
  Check(started && finished && record.aborted_on_contact, "window aborted at touchdown");
  Check(record.steps_applied > 2 && record.steps_applied < dist.steps_planned(), "aborted window is shorter");
  Check(dist.phase() == Phase::kDone && IsZero3(Torque(d.get(), body)), "aborted window clears the torque");
  CheckNear(record.delivered_frame_nms[0], 0.3 * record.steps_applied / dist.steps_planned(), 1e-12,
            "aborted window reports the impulse actually delivered");
}

void TestFlexCountsAsEnvironment(
    const std::filesystem::path& trampoline_scene, const std::filesystem::path& bed)
{
  param::ScopedMjVfs vfs;
  vfs.AddBuffer(trampoline_scene.string(), param::BuildBedSceneXml(trampoline_scene, bed));
  const ModelPtr m = LoadModel(trampoline_scene, vfs.get());
  DataPtr d = MakeData(m.get());
  mj_resetData(m.get(), d.get());
  mj_forward(m.get(), d.get());
  AerialDisturbance dist(m.get(), Spec(kBodyYawSpec));
  Check(dist.RobotEnvironmentForce(m.get(), d.get()) == 0.0, "above the bed: no contact");
  double peak = 0.0;
  bool flex_contact = false;
  bool airborne_again = false;
  for (int k = 0; k < 700; ++k)
  {
    mj_step(m.get(), d.get());
    const double force = dist.RobotEnvironmentForce(m.get(), d.get());
    airborne_again = airborne_again || (peak > 100.0 && force == 0.0);
    peak = std::max(peak, force);
    for (int i = 0; i < d->ncon && force > 0.0; ++i)
    {
      flex_contact = flex_contact || d->contact[i].geom[0] < 0 || d->contact[i].geom[1] < 0;
    }
  }
  std::printf("  passive drop onto the bed: peak force %.0f N, flex contact %s, rebound %s\n", peak,
              flex_contact ? "yes" : "no", airborne_again ? "yes" : "no");
  Check(peak > 100.0, "landing on the bed registers as environment contact");
  Check(m->nflex == 0 || flex_contact, "flex contacts must be counted");
  Check(airborne_again, "the rebound off the bed registers as airborne again");
}

void TestConstructorGuards(const mjModel* m)
{
  const auto build = [](const mjModel* model, const param::AerialDisturbanceConfig& cfg) {
    const AerialDisturbance built(model, cfg);
    (void)built;
  };
  CheckThrows([&] { build(m, param::AerialDisturbanceConfig{}); }, "disabled", "disabled spec");
  CheckThrows([&] { build(m, Spec("enabled: true\nangular_impulse_nms: [0,0,0.3]\nbody: no_such_body\n")); },
              "is not a body", "unknown body");
  CheckThrows([&] { build(nullptr, Spec(kBodyYawSpec)); }, "loaded MuJoCo model", "null model");

  const AerialDisturbance dist(m, Spec(kBodyYawSpec));
  const std::string config = dist.ConfigJson();
  for (const char* needle : {"\"event\":\"config\"", "\"label\":\"unit_body_yaw\"", "\"frame\":\"body\"",
                             "\"angular_impulse_nms\":[0,0,0.3]", "\"steps\":10", "\"torque_nm\":[0,0,15]"})
  {
    Check(config.find(needle) != std::string::npos, std::string("config JSON lacks ") + needle + ": " + config);
  }
  // The evaluator counts simulator log lines containing these words as failures.
  for (const std::string& line : {config, dist.StartJson(), dist.EndJson()})
  {
    std::string upper = line;
    for (char& ch : upper)
    {
      ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    Check(upper.find("ERROR") == std::string::npos && upper.find("WARNING") == std::string::npos,
          "log payload must not look like a failure line: " + line);
  }
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc < 5)
  {
    std::fprintf(stderr, "Usage: %s <go2_scene.xml> <go2.yaml> <go2_scene_trampoline.xml> <bed.xml>\n", argv[0]);
    return 2;
  }
  try
  {
    TestConfigParsingAndValidation(argv[2]);
    TestCommandLineOptIn(argv[2]);
    const ModelPtr ground = LoadModel(argv[1]);
    TestConstructorGuards(ground.get());
    TestFlightWindowImpulseAndDeterminism(ground.get());
    TestSpinGate(ground.get());
    TestGroundContactBlocksAndAborts(ground.get());
    TestFlexCountsAsEnvironment(argv[3], argv[4]);
    std::printf("PASS aerial_disturbance_test (%s, %s, %s)\n", argv[1], argv[2], argv[3]);
    return 0;
  }
  catch (const std::exception& exc)
  {
    std::fprintf(stderr, "FAIL aerial_disturbance_test: %s\n", exc.what());
    return 1;
  }
}
