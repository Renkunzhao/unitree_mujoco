// The "drive_brake" motor curve and the battery of the G1, as configured by config/g1.yaml.
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include "load_scene.h"
#include "motor_curve.h"
#include "param.h"

namespace
{
void Check(bool ok, const std::string& what)
{
  if (!ok)
  {
    throw std::runtime_error(what);
  }
}

void CheckNear(double actual, double expected, double tol, const std::string& what)
{
  Check(std::isfinite(actual) && std::abs(actual - expected) <= tol,
        what + ": expected " + std::to_string(expected) + ", got " + std::to_string(actual));
}

struct Robot
{
  explicit Robot(const std::filesystem::path& source)
      : model(LoadScene(source / "robots/g1/g1.xml", source / "scenes/flat.xml")),
        data(mj_makeData(model.get()), mj_deleteData),
        motors(MotorCurveLimiter::FromModel(model.get(), param::config.motor_curve))
  {
  }

  int Actuator(const char* name) const
  {
    return mj_name2id(model.get(), mjOBJ_ACTUATOR, name);
  }

  void Set(const char* name, double torque, double speed)
  {
    const auto& spec = motors.specs()[Actuator(name)];
    data->ctrl[spec.actuator_id] = torque;
    data->qvel[spec.dof_adr] = speed;
  }

  double Torque(const char* name) const { return data->ctrl[Actuator(name)]; }

  void Clear()
  {
    mju_zero(data->ctrl, model->nu);
    mju_zero(data->qvel, model->nv);
  }

  ScenePtr model;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data;
  MotorCurveLimiter motors;
};

void TestSpeedCurve(Robot& robot)
{
  Check(robot.motors.specs().size() == 29, "every joint has a motor");
  struct Point
  {
    const char* joint;
    double command, speed, expected;
  };
  for (const Point& p : {
           Point{"left_knee", 500.0, 0.0, 131.0}, Point{"left_knee", 500.0, 14.5, 111.0},
           Point{"left_knee", 500.0, 18.6, 55.5}, Point{"left_knee", 500.0, 25.0, 0.0},
           Point{"left_knee", -500.0, 25.0, -131.0}, Point{"left_knee", -500.0, -18.6, -55.5},
           Point{"left_knee", 30.0, 5.0, 30.0},
           // Two motors in parallel could give more; the joint is limited to 35 N m.
           Point{"right_ankle_pitch", 500.0, 1.0, 35.0},
           Point{"waist_yaw", 500.0, 1.0, 71.0}, Point{"left_elbow", 500.0, 1.0, 24.8}})
  {
    robot.motors.Reset();
    robot.Clear();
    robot.Set(p.joint, p.command, p.speed);
    robot.motors.Apply(robot.data.get());
    CheckNear(robot.Torque(p.joint), p.expected, 1e-6, std::string(p.joint) + " torque");
  }
}

void TestBatteryCurrent(Robot& robot)
{
  robot.motors.Reset();
  robot.Clear();
  robot.Set("left_knee", 60.0, 4.0);
  robot.Set("right_ankle_pitch", 20.0, -2.0);
  robot.motors.Apply(robot.data.get());
  const auto& battery = robot.motors.last_telemetry();
  const double power = 96.0 + 60.0 * 4.0 + 0.0305 * 60.0 * 60.0  // one N7520-22.5
                       - 20.0 * 2.0 + 0.154 / 2.0 * 20.0 * 20.0;  // two N5020 in parallel
  CheckNear(battery.total_power_w, power, 1e-6, "power");
  CheckNear(battery.voltage_v * battery.total_current_a, power, 1e-6, "voltage times current");
  CheckNear(battery.voltage_v, 54.6 - 0.096 * battery.total_current_a, 1e-6, "voltage sag");
}

// Returns the number of 2 ms steps until the battery trips, or -1.
int StepsToTrip(Robot& robot, double torque, double speed, int limit)
{
  robot.motors.Reset();
  for (int step = 1; step <= limit; ++step)
  {
    robot.Clear();
    for (const char* joint : {"left_knee", "right_knee", "left_hip_pitch", "right_hip_pitch"})
    {
      robot.Set(joint, torque, speed);
    }
    if (robot.motors.Apply(robot.data.get(), 0.002))
    {
      return step;
    }
  }
  return -1;
}

void TestTrips(Robot& robot)
{
  Check(StepsToTrip(robot, 100.0, 13.0, 200) == 50, "85 A for 0.1 s trips");
  Check(robot.motors.last_telemetry().trip_reason == "discharge_overcurrent", "discharge reason");
  Check(robot.Torque("left_knee") == 0.0, "a trip cuts the torque");
  Check(!robot.motors.Apply(robot.data.get(), 0.002) && robot.motors.bus_tripped(), "stays tripped");
  Check(StepsToTrip(robot, 100.0, 13.0, 49) == -1, "a shorter peak does not trip");
  Check(StepsToTrip(robot, -60.0, 10.0, 200) == 50, "charging with 10 A for 0.1 s trips");
  Check(robot.motors.last_telemetry().trip_reason == "regen_sustained_current", "charge reason");
}
}  // namespace

int main(int argc, char** argv)
{
  if (argc != 2)
  {
    std::fprintf(stderr, "Usage: %s <source folder>\n", argv[0]);
    return 2;
  }
  try
  {
    const std::filesystem::path source = argv[1];
    param::config = param::SimulationConfig{};
    param::config.load_from_yaml(source / "simulate/config/g1.yaml", std::nullopt);
    Check(param::config.motor_curve.enabled, "g1.yaml enables the motor curve");
    Robot robot(source);
    TestSpeedCurve(robot);
    TestBatteryCurrent(robot);
    TestTrips(robot);
    std::printf("PASS motor_curve_g1_test\n");
    return 0;
  }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "FAIL motor_curve_g1_test: %s\n", error.what());
    return 1;
  }
}
