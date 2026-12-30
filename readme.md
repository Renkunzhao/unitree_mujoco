# Introduction
## Unitree mujoco
`unitree_mujoco` is a MuJoCo simulator for Unitree robots. The C++ simulator is a native ROS 2 package and publishes the same `unitree_go` or `unitree_hg` topics used by the hardware. The Python simulator continues to use `unitree_sdk2_python`.
![](./doc/func.png)

## Directory Structure
- `simulate`: Native ROS 2 and MuJoCo simulator (C++, recommended)
- `simulate_python`: Simulator implemented based on unitree_sdk2_python and mujoco (Python)
- `robots`: one folder per robot (`go2`, `g1`, `r1`), without any scene. `go2.xml` and `g1.xml` are generated
- `scenes`: environments without a robot (`flat`, `terrain`, `bridge`, `trampoline`)
- `terrain_tool`: Tool for generating terrain in simulation scenarios
- `example`: Example programs

## Supported ROS 2 interfaces
**Current version only supports low-level development, mainly used for sim to real verification of controller**
- `/lowcmd`: Motor control commands
- `/lowstate`: Motor state information
- `/sportmodestate`: Robot position and velocity data
- `/wirelesscontroller`: Simulated Unitree gamepad state
- `/secondary_imu`: Torso IMU state (G1 only)
- `/lf/bmsstate`: Battery voltage and current (G1 only, needs the motor model)

Note:
1. The numbering of the motors corresponds to the actual robot hardware. Specific details can be found in the [Unitree documentation](https://support.unitree.com/home/zh/developer).
2. In the actual robot hardware, the `SportModeState` message is not readable after the built-in motion control service is turned off. However, the simulator retains this message to allow users to utilize the position and velocity information for analyzing the developed control programs.

## Related links
- [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)
- [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)
- [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2)
- [Unitree Doc](https://support.unitree.com/home/zh/developer)
- [Mujoco Doc](https://mujoco.readthedocs.io/en/stable/overview.html)

## Message (DDS idl) type description
- Unitree Go2, B2, H1, B2w, Go2w robots use unitree_go idl for low-level communication.
- Unitree G1, H1-2 robot uses unitree_hg idl for low-level communication.


# Installation
## C++ Simulator (simulate)
### 1. Dependencies

```bash
sudo apt install libyaml-cpp-dev libboost-all-dev libglfw3-dev \
  ros-jazzy-rclcpp ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs \
  ros-jazzy-tf2-ros ros-jazzy-rmw-cyclonedds-cpp
```

The `unitree_go` and `unitree_hg` message packages from `unitree_ros2` must be
available in the same workspace or an underlay.

#### mujoco

Download the MuJoCo [4.0.0 release](https://github.com/google-deepmind/mujoco/releases/tag/4.0.0), and extract it to the `~/.mujoco` directory.

```
cd unitree_mujoco/simulate/
ln -sfnT ~/.mujoco/mujoco-4.0.0 mujoco
```

### 2. Compile unitree_mujoco
```bash
cd /path/to/unitree_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select unitree_mujoco
source install/setup.bash
```
### 3. Test:
Run:
```bash
source src/unitree_lowlevel/scripts/setup.sh lo jazzy
ros2 run unitree_mujoco unitree_mujoco -r go2 -s scene_terrain.xml
```
You should see the mujoco simulator with the Go2 robot loaded.

## Python Simulator (simulate_python)
### 1. Dependencies
#### unitree_sdk2_python
```bash
cd ~
sudo apt install python3-pip
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python
pip3 install -e .
```
If you encounter an error during installation:
```bash
Could not locate cyclonedds. Try to set CYCLONEDDS_HOME or CMAKE_PREFIX_PATH
```
Refer to: https://github.com/unitreerobotics/unitree_sdk2_python
#### mujoco-python
```bash
pip3 install mujoco
```

#### joystick
```bash
pip3 install pygame
```

### 2. Test
```bash
cd ./simulate_python
python3 ./unitree_mujoco.py
```
You should see the mujoco simulator with the Go2 robot loaded.
In a new terminal, run:
```bash
python3 ./test/test_unitree_sdk2.py
```
The program will output the robot's pose and position information in the simulator, and each motor of the robot will continuously output 1Nm of torque.

**Note:** The testing program sends the unitree_go message. If you want to test G1 robot, you need to modify the program to use the unitree_hg message.


# Usage
## 1. Simulation Configuration
### C++ Simulator
The configuration file for the C++ simulator is located at `/simulate/config.yaml`:

Pass `--config /path/to/config_trampoline.yaml` to load a different complete YAML
instead of the installed `config/config.yaml`. Relative config paths use the current
working directory. Explicit command-line options override the selected YAML.
When the depth camera is enabled, the selected file's directory must contain
`camera_profiles.yaml` in the selected file's directory or its parent directory.
When disabled, `depth_camera: {enabled: false}` is sufficient;
the remaining camera fields and profile catalog are not read or validated. The
`--depth-camera` option overrides the YAML switch before loading camera settings.
Relative `eval` paths are also resolved from the selected file's directory.

`episode_services: true` enables `/unitree_mujoco/reset_episode`, `start_episode`,
and `episode_status` without an in-simulator monitor. Reset restores the model's
default state; start arms the episode clock. Task-specific outcomes are then evaluated
by the client.

`episode_monitor: <name>` selects a task monitor; the only built-in monitor is
`beam`, and an empty value disables monitoring. The default `config.yaml` uses
`eval: ""`, so a plain launch has no task monitor and no reset services.

The models `go2.xml` and `g1.xml` (29 joints) are not in this repository. Every build generates them from
[legged_models](https://github.com/Renkunzhao/legged_models), so clone that next to this repository or set
`LEGGED_MODELS_DIR`; the build fails without it. Edit the models there, never the generated files.

G1 follows a real robot. It wears the bases of Dex1-1 grippers without fingers, 0.48 kg each. Set `G1_HAND` when
building for other hands: `rubber_hand` for the maker's, or the end of another file name in
`legged_models/unitree_g1/xml`. Where `params.yaml` has values measured on the robot, they replace the maker's: the
torque limit of waist pitch, the heat of the arm motors, and the damping of the joints. That is not the `kd` of the
command but a multiple of it. Joints with one motor have a constant one: 0.92 for hips, knees and waist yaw, 0.86 for
shoulders, elbows and wrist roll. Two motors behind linkages drive pitch and roll of ankles and waist; there, the
multiple for pitch depends on the angle. At time steps of 2 ms, ankle pitch vibrates if the command asks for a `kd`
above 4.

For G1 on a trampoline, add `--robot-xml <path to robots/g1/g1_box_feet.xml>` to `--bed`. It is `g1.xml` with
boxes as soles; the mesh soles of `g1.xml` can fall through the net.

`motor_curve` in the robot config limits the torque by speed and models the battery: voltage sag, and a shutdown
of all motors after sustained overcurrent. `go2.yaml` describes the Go2 motors in two groups. `g1.yaml` uses the
mode `drive_brake` with one entry per joint, read from `robots/g1/motors.yaml`, which every build generates from
`legged_models`. Its battery and heat coefficients were measured on the robot while walking, up to 12.7 A; the
torque-speed curve does not follow the battery voltage. Switch it off with `--motor-curve=false`; then the damping
is the `kd` of the command, too.

Task selection is separate from the robot profile: `--config` selects the robot
(default `config.yaml`, or `config/go2.yaml` for the Go2 hardware model and camera
calibration) and `--eval` applies a task overlay. For Go2, use
`--config simulate/config/go2.yaml --eval simulate/config/eval_go2.yaml`: flat ground
with the stock motor and battery limits. Options:

- `--robot <name>` and `--scene <name or file.xml>` select the robot and the environment. They are joined in
  memory, so any robot works in any scene and no file is needed per pair. `--robot-xml` selects another model of
  the robot; `--model <file.xml>` loads a complete file instead.
- `--bed <file.xml>` selects the trampoline scene with this bed. The file contains only the bed: no robot, no
  `<option>`. A missing file is an error; the path and its `sha1sum` are logged. `test/flex_bed.xml` is a small
  example. `--bed ground` removes a bed set in the YAML.
- `--boost` doubles the motor limits and disables the battery limits.
- `--record-video <file.mp4>` records the scene offscreen (needs `ffmpeg`).
- `--aerial-disturbance <spec.yaml>` applies one angular impulse to the trunk in the first
  spinning flight of each episode. The keys are documented in `simulate/src/param.h`.
```yaml
# Robot name loaded by the simulator
# "go2", "g1" or "r1"
robot: "go2"
# Environment: a name in /scenes or a path to an .xml file
scene: "flat"
use_joystick: 1 # Simulate Unitree WirelessController using a gamepad
joystick_type: "xbox" # support "xbox" and "switch" gamepad layout
joystick_device: "/dev/input/js0" # Device path
joystick_bits: 16 # Some game controllers may only have 8-bit accuracy

# Whether to output robot link, joint, sensor information, 1 for output
print_scene_information: 1
# Whether to use virtual tape, 1 to enable
# Mainly used to hang a humanoid during initialization
enable_elastic_band: 0
```

### ROS 2 depth camera

The C++ simulator can publish the same rectified depth interface used by
`realsense-ros`:

- `/camera/depth/image_rect_raw`: `sensor_msgs/msg/Image`, `16UC1`
- `/camera/depth/camera_info`: `sensor_msgs/msg/CameraInfo`
- `/tf_static`: `base_link -> camera_link -> camera_depth_frame -> camera_depth_optical_frame`

Set the Go2 mount and ROS frame/topic names in `simulate/config.yaml`. Camera
resolution, frame rate, depth scale, and intrinsics are selected from
`simulate/camera_profiles.yaml`. `mount` is the pose of `camera_link` relative
to `base_link`.
Set `exclude_self: true` to hide the Go2 visual geoms; collision geoms are
always excluded from the depth image.

Depth image artifacts are configured inline by `depth_camera.noise`, so each task
overlay can carry the noise model that matches its training distribution. The
block uses an explicit `process_order` and supports `stereo_matching` (pixels that
stereo geometry cannot measure), `stereo_occlusion`,
`correlated_dropout`, and `pixel_dropout`. Set `depth_camera.noise` to `null` to
publish clean rendered depth. The pose, lens and noise of the G1 camera come from
`legged_models` through the generated `robots/g1/depth_camera.yaml`; a `noise` in the
robot config or the task overlay replaces the one from that file.

<!-- https://realsenseai.com/wp-content/uploads/2025/09/Intel-RealSense-D400-Series-Datasheet-October-2025.pdf P68 Table 3-52 -->
When the depth camera is enabled, the main viewer shows a non-colliding
`90 x 25 x 25 mm` D435I reference box centered on the configured mount pose.
The box is excluded from the sensor image. Its datasheet nominal mass of `75 g`
is not added to the Go2 dynamics.

```bash
cd /home/rkz/code/unitree_ws
source src/unitree_lowlevel/scripts/setup.sh lo jazzy
ros2 run unitree_mujoco unitree_mujoco \
  --config simulate/config/go2.yaml \
  --eval simulate/config/eval_beam.yaml
```

The default `config.yaml` uses `eval: ""` (no task configuration). Launch the beam
task with `--config simulate/config/go2.yaml --eval simulate/config/eval_beam.yaml`.
An `eval` field inside a YAML file is relative to that file; a CLI `--eval` path is
relative to the current directory (absolute paths also work).
`eval_beam.yaml` sets `scene`, `episode_monitor`, `episode_services`,
`inertial_gt`, `episode_timeout_s`, `max_payload_count`, `payload_mode`,
`payload_seed`, and the task's `depth_camera.enabled` / noise model.
Camera calibration (mount, sensor profile, frames, topics) stays in the robot
config (`config/go2.yaml`). Explicit CLI arguments override YAML; boolean flags
accept `=false`. Rebuild/install after changing source configuration files.

`max_payload_count: N` samples an integer payload count uniformly from `0`
through `N` when the XML model is loaded. It creates a fixed, gap-free random
stack using the same `1 kg`, `0.15 x 0.08 x 0.03 m` blocks and basket inertia as
the MJLab Beam payload configuration. The sampled blocks have no joints and do
not move relative to `base_link`. The grid has 2 x 3 columns with up to 6 layers
per column, matching training; the supported range is `0` through `36`.
The open rectangular basket mesh is identical to training: 0.30 x 0.24 x 0.15 m.

`payload_mode: fixed` retains the startup sample; `resample` draws a new count
and layout on every `ResetEpisode`, and requires `episode_monitor: beam`.
Consecutive samples may match. `payload_seed` controls a separate random stream:
startup consumes the first sample, followed by one sample per resampling reset.
`max_payload_count: 0` keeps the 0.76 kg basket; omit the count and select
`fixed` to disable the basket and blocks. Payload details are logged with each
episode id. The viewer's built-in state reset does not resample payloads.

`episode_timeout_s` counts simulation time after `StartEpisode` and reports
`TIMEOUT` if no task result occurs first. The evaluator performs the next reset.

For Go2 models, the simulator publishes the resulting base-link inertial
parameter delta at 50 Hz on `/unitree_go2/inertial_delta` as a
`std_msgs/msg/Float32MultiArray`. The 10 values use the same Log-Cholesky order
and nominal-model subtraction as the MJLab Beam GT observation. Resampling
updates the dynamics, visible blocks, and published inertial delta together.

The robot bridge and camera use the same ROS 2 context. `ROS_DOMAIN_ID`, RMW,
and network selection come only from the sourced environment; with the setup
above both use CycloneDDS on domain 0 and `lo`. The simulated sensor publishes
the depth stream only; it does not fabricate D435I color, infrared, or IMU
streams.

### Python Simulator
The configuration file for the Python simulator is located at `/simulate_python/config.py`:
```python
# Robot name loaded by the simulator
# "go2", "g1" or "r1"
ROBOT = "go2"
# Environment: a name in /scenes except "trampoline"
SCENE = "flat"
# DDS domain id, it is recommended to distinguish from the real robot (default is 0 on the real robot)
DOMAIN_ID = 1  # Domain id
# Network interface name, for simulation, it is recommended to use the local loopback "lo"
INTERFACE = "lo"  # Interface
# Whether to output robot link, joint, sensor information, True for output
PRINT_SCENE_INFORMATION = True

USE_JOYSTICK = 1 # Simulate Unitree WirelessController using a gamepad
JOYSTICK_TYPE = "xbox" # support "xbox" and "switch" gamepad layout
JOYSTICK_DEVICE = 0 # Joystick number

# Whether to use virtual tape, 1 to enable
# Mainly used to hang a humanoid during initialization
ENABLE_ELASTIC_BAND = False
# Simulation time step (unit: s)
# To ensure the reliability of the simulation, it needs to be greater than the time required for viewer.sync() to render once
SIMULATE_DT = 0.003  
# Visualization interface runtime step, 0.02 corresponds to 50fps/s
VIEWER_DT = 0.02
```
### Joystick
The simulator will use an Xbox or Switch gamepad to simulate the wireless controller of the robot. The C++ simulator publishes it on `/wirelesscontroller`. `use_joystick/USE_JOYSTICK` in `config.yaml/config.py` needs to be set to 0 when there is no gamepad. If your gamepad is not in Xbox or Switch layout, modify the mapping in the source code (button and joystick IDs can be determined using `jstest`):

In `simulate/src/physics_joystick.h`:
```C++
 if (js_type == "xbox")
{
    js_id_.axis["LX"] = 0; // Left stick axis x
    js_id_.axis["LY"] = 1; // Left stick axis y
    js_id_.axis["RX"] = 3; // Right stick axis x
    js_id_.axis["RY"] = 4; // Right stick axis y
    js_id_.axis["LT"] = 2; // Left trigger
    js_id_.axis["RT"] = 5; // Right trigger
    js_id_.axis["DX"] = 6; // Directional pad x
    js_id_.axis["DY"] = 7; // Directional pad y

    js_id_.button["X"] = 2;
    js_id_.button["Y"] = 3;
    js_id_.button["B"] = 1;
    js_id_.button["A"] = 0;
    js_id_.button["LB"] = 4;
    js_id_.button["RB"] = 5;
    js_id_.button["SELECT"] = 6;
    js_id_.button["START"] = 7;
}
```

In `simulate_python/unitree_sdk2_bridge.py`: 
```python
if js_type == "xbox":
    self.axis_id = {
        "LX": 0,  # Left stick axis x
        "LY": 1,  # Left stick axis y
        "RX": 3,  # Right stick axis x
        "RY": 4,  # Right stick axis y
        "LT": 2,  # Left trigger
        "RT": 5,  # Right trigger
        "DX": 6,  # Directional pad x
        "DY": 7,  # Directional pad y
    }

    self.button_id = {
        "X": 2,
        "Y": 3,
        "B": 1,
        "A": 0,
        "LB": 4,
        "RB": 5,
        "SELECT": 6,
        "START": 7,
    }
```

### Elastic band for humanoid 
Consider humanoid robots are not suitable for starting in ground, a virtual elastic band was designed to simulate the lifting and lowering of humanoid robots. Setting ` enable_elastic_mand/ENABLE_ELSTIC_BAND=1 ` can enable the virtual elastic band. After loading the robot, press' 9 'to activate or release the strap, press' 7' to lower the robot, and press' 8 'to lift the robot.

## 2. Terrain Generation Tool
We provide a tool to parametrically create simple terrains in the mujoco simulator, including stairs, rough ground, and height maps. The program is located in the `terrain_tool` folder. For specific usage instructions, refer to the README file in the `terrain_tool` folder.
![Terrain Generation Example](./doc/terrain.png)

## 3. Sim to Real
The `example` folder contains simple examples of using different interfaces to make the Go2 robot stand up and then lie down. These examples demonstrate how to implement the transition from simulation to reality using interfaces provided by Unitree. Here is an explanation of each folder name:
- `cpp`: Based on C++, using `unitree_sdk2` interface
- `python`: Based on Python, using  `unitree_sdk2_python` interface
- `ros2`: Based on ROS2, using `unitree_ros2` interface

### unitree_sdk2
1. Compile
```bash
cd example/cpp
mkdir build && cd build
cmake ..
make -j4
```
2. Run:
```bash
./stand_go2 # Control the robot in the simulation (make sure the Go2 simulation scene has been loaded)
./stand_go2 enp3s0 # Control the physical robot, where enp3s0 is the name of the network card connected to the robot
```
3. Sim to Real
```cpp
if (argc < 2)
{   
    // If no network card is input, use the simulated domain id and the local network card
    ChannelFactory::Instance()->Init(1, "lo");
}
else
{   
    // Otherwise, use the specified network card
    ChannelFactory::Instance()->Init(0, argv[1]);
}
```
### unitree_sdk2_python
1. Run
```bash
python3 ./stand_go2.py # Control the robot in the simulation (make sure the Go2 simulation scene has been loaded)
python3 ./stand_go2.py enp3s0 # Control the physical robot, where enp3s0 is the name of the network card connected to the robot
```
2. Sim to Real
```python
if len(sys.argv) < 2:
    // If no network card is input, use the simulated domain id and the local network card
    ChannelFactoryInitialize(1, "lo")
else:
    // Otherwise, use the specified network card
    ChannelFactoryInitialize(0, sys.argv[1])
```
### unitree_ros2

1. Compile
First, ensure that the unitree_ros2 environment has been properly configured, see [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2).

```bash
source ~/unitree_ros2/setup.sh
cd example/ros2
colcon build
```

2. Run simulation
```bash
source ~/unitree_ros2/setup_local.sh # Use the local network card
export ROS_DOMAIN_ID=1 # Modify the domain id to match the simulation
./install/stand_go2/bin/stand_go2 # Run
```

3. Run real robot
```bash
source ~/unitree_ros2/setup.sh # Use the network card connected to the robot
export ROS_DOMAIN_ID=0 # Use the default domain id
./install/stand_go2/bin/stand_go2 # Run
```
