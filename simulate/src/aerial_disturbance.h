#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <mujoco/mujoco.h>

#include "param.h"

// Runtime half of param::AerialDisturbanceConfig (read that comment first).
//
// The object owns the three torque slots of its body in mjData::xfrc_applied: it writes them on
// every physics step of the impulse window and zeroes them when the window ends, on Reset() and on
// Disarm(). It never touches the force slots (the elastic band uses those) or any other body, and
// it only reads the rest of mjData, so a run in which it never fires is bit-identical to a run
// without it.
class AerialDisturbance
{
public:
  enum class Phase
  {
    kDisarmed,  // before the first /reset_episode, or after a manual reset
    kArmed,     // waiting for the trigger
    kActive,    // inside the impulse window
    kDone,      // this episode has had its impulse
  };

  enum class Transition
  {
    kNone,
    kStarted,
    kFinished,
  };

  struct Record
  {
    std::uint64_t episode_id = 0;
    bool triggered = false;
    bool finished = false;
    bool aborted_on_contact = false;
    double trigger_time_s = 0.0;
    double end_time_s = 0.0;
    double airborne_s = 0.0;       // contact-free time when the impulse started
    double spin_rate_rad_s = 0.0;  // body angular speed when the impulse started
    int steps_applied = 0;
    std::array<double, 3> delivered_frame_nms{};  // sum of torque * dt in the configured frame
    std::array<double, 3> delivered_world_nms{};  // same in the world frame: the change of the
                                                  // robot's angular momentum about its centre of mass
  };

  // Throws when the config is disabled or its body is not in the model.
  AerialDisturbance(const mjModel* model, const param::AerialDisturbanceConfig& config);

  // /reset_episode: clear our torque slots and arm one impulse for the new episode.
  void Reset(mjData* data, std::uint64_t episode_id);
  // Manual (non-service) reset: clear our torque slots; nothing fires until the next Reset().
  void Disarm(mjData* data);
  // Call right before every mj_step. The trigger only fires while `episode_running`.
  Transition BeforeStep(const mjModel* model, mjData* data, bool episode_running);

  // Sum of the normal forces of every contact between the robot and anything that is not the robot
  // (flex, floor, frame). Self-contacts are excluded. Reads the last solved step.
  double RobotEnvironmentForce(const mjModel* model, const mjData* data) const;

  Phase phase() const { return phase_; }
  const Record& record() const { return record_; }
  int body_id() const { return body_id_; }
  int steps_planned() const { return steps_planned_; }
  const std::array<double, 3>& torque_frame_nm() const { return torque_frame_nm_; }

  // One-line JSON payloads for the simulator log ("[aerial_disturbance] {...}"); the evaluator
  // reads them back to prove which disturbance a run actually received.
  std::string ConfigJson() const;
  std::string StartJson() const;
  std::string EndJson() const;

private:
  void ApplyStep(const mjModel* model, mjData* data);
  void ClearTorque(mjData* data) const;

  param::AerialDisturbanceConfig config_;
  int body_id_ = -1;
  int robot_root_ = -1;
  bool body_frame_ = true;
  double timestep_s_ = 0.0;
  int steps_planned_ = 0;
  int airborne_steps_required_ = 0;
  std::array<double, 3> torque_frame_nm_{};

  Phase phase_ = Phase::kDisarmed;
  int airborne_steps_ = 0;
  Record record_{};
};
