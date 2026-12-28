# ROVC 5.0 installation

This guide covers the ROS 2 Jazzy simulation in [sid314/rovc5.0](https://github.com/sid314/rovc5.0) at `b443f80`. It uses Ubuntu 24.04, Stonefish **v1.6**, and the repository's pinned `stonefish_ros2` submodule. No other robotics workspace or ArduSub installation is required.

**Already have a working build?** Go to [Run the simulation](#run-the-simulation). The controller is an optional open-loop movement test. Starting it commands **20 N forward**.

## 1. Choose an environment

### Arch Linux with Distrobox

Run on the **host**. You need Distrobox and a working container engine such as Podman. On a machine with proprietary NVIDIA drivers, check that `nvidia-smi` works on the host first.

```bash
sudo pacman -S --needed distrobox podman git git-lfs
git lfs install
mkdir -p "$HOME/Projects"
cd "$HOME/Projects"
git clone --recurse-submodules https://github.com/sid314/rovc5.0.git rovc
cd rovc
git lfs pull
```

Create the container once. Remove `--nvidia` for AMD or Intel graphics. If you already have the project, enter its root directory before running these commands.

```bash
distrobox create --name rovc-gpu --nvidia \
  --image docker.io/osrf/ros:jazzy-desktop-full \
  --home "$HOME/.local/share/distrobox/rovc-gpu"
distrobox enter rovc-gpu
```

Run the remaining steps **inside the container**. Distrobox should preserve your working directory. Its custom home differs from the host home. If needed, use `cd /home/<host-user>/Projects/rovc` with your actual host username. Use the same project path every time you build.

### Native Ubuntu 24.04

Install [ROS 2 Jazzy Desktop and development tools](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) first. Then run:

```bash
sudo apt update
sudo apt install -y git git-lfs
git lfs install
git clone --recurse-submodules https://github.com/sid314/rovc5.0.git rovc
cd rovc
git lfs pull
```

## 2. Check the checkout and dependencies

Use **Bash** in the repository root for the commands below. If you use Zsh, start `bash` first or use the corresponding `.zsh` setup files. Start with only the Jazzy underlay sourced.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y git git-lfs build-essential cmake ninja-build \
  libgl-dev libglu1-mesa-dev libglm-dev libsdl2-dev libfreetype-dev \
  libeigen3-dev libpcl-dev ros-jazzy-pcl-conversions mesa-utils \
  python3-colcon-common-extensions python3-rosdep
git submodule update --init --recursive
git submodule status
git lfs pull
wc -c data/my_auv_vis.obj
colcon list --base-paths src
```

Expect `rovc_control` and `stonefish_ros2`. The submodule revision for this checkout starts with `96f0cbb`. The visual mesh should be many megabytes. If it is only a few hundred bytes, check Git LFS before launching.

```bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
pkg-config --modversion pcl_common
rosdep install --from-paths src --ignore-src --rosdistro jazzy --skip-keys=pcl -y
```

The ROS interface declares a `pcl` key that rosdep may fail to resolve on Ubuntu Noble. The commands install `libpcl-dev` directly. Check that the version command succeeds before skipping that key.

## 3. Build the Stonefish engine locally

The ROS interface comes with the checkout. The underlying physics engine needs a separate build. Use the release tag because some development snapshots report the same version with an incompatible API.

```bash
mkdir -p external .local
git clone --depth 1 --branch v1.6 https://github.com/patrykcieslak/stonefish.git external/stonefish
cmake -S external/stonefish -B external/stonefish-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PWD/.local/stonefish"
cmake --build external/stonefish-build --parallel 4
cmake --install external/stonefish-build
```

Skip the clone if the v1.6 source is already present. Stonefish embeds its shader path in the library. After moving the repository, reconfigure and rebuild the engine and ROS workspace at the new path.

## 4. Build the ROS packages

Run from the repository root. Restrict discovery to `src` to keep the standalone root CMake project separate.

```bash
export Stonefish_DIR="$PWD/.local/stonefish/lib/cmake/Stonefish"
export LD_LIBRARY_PATH="$PWD/.local/stonefish/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon build --base-paths src --build-base build-ros \
  --packages-select stonefish_ros2 rovc_control --symlink-install \
  --cmake-args -DStonefish_DIR="$Stonefish_DIR" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
ros2 pkg executables rovc_control
ros2 run rovc_control test_allocator
```

Expect `controller_node` and `test_allocator`. The allocator test prints eight forces for a mixed wrench, followed by a reconstruction error close to zero. It does not require a running simulator.

## Run the simulation

In **each new terminal**, enter the project directory and the container if applicable. From the repository root in Bash, run:

```bash
source /opt/ros/jazzy/setup.bash
export LD_LIBRARY_PATH="$PWD/.local/stonefish/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
source install/setup.bash
```

### Terminal 1 — simulator

On a hybrid NVIDIA laptop, run these two exports in the simulator terminal before launching. Skip them for AMD or Intel rendering.

```bash
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
glxinfo -B | grep 'OpenGL renderer'
```

Launch from the root. The scene already prefixes mesh filenames with `data/`, so the asset base is the repository root.

```bash
ros2 launch stonefish_ros2 stonefish_simulator.launch.py \
  simulation_data:="$PWD/" scenario_desc:="$PWD/rovc.scn" \
  simulation_rate:=300.0 window_res_x:=1280 window_res_y:=720 \
  rendering_quality:=medium
```

For a console-only simulation without GPU sensors, use this instead:

```bash
ros2 run stonefish_ros2 stonefish_simulator_nogpu "$PWD/" "$PWD/rovc.scn" 300.0
```

### Terminal 2 — verify communication

After sourcing the environment above:

```bash
ros2 topic list -t
ros2 topic echo /rovc/odometry --once
ros2 topic hz /rovc/odometry
```

Expect approximately 100 Hz at real-time speed. Press Ctrl+C to end the rate check.

| Topic | Message | Simulator role |
|---|---|---|
| `/rovc/odometry` | `nav_msgs/msg/Odometry` | Publishes vehicle state |
| `/rovc/thrusters` | `std_msgs/msg/Float64MultiArray` | Receives eight motor commands |
| `/rovc/thruster_state` | `stonefish_ros2/msg/ThrusterState` | Publishes actuator response |

### Optional movement test — simulation only

The checked-in controller continuously requests **20 N of forward surge** on valid odometry updates. It has no attitude or depth hold yet. Keep this test isolated from hardware. Start it in terminal 2:

```bash
ros2 run rovc_control controller_node
```

The ROV should move forward. Press Ctrl+C in terminal 2, then explicitly clear the last setpoint while Stonefish is still running:

```bash
ros2 topic pub --once /rovc/thrusters std_msgs/msg/Float64MultiArray \
  '{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}'
ros2 topic echo /rovc/thruster_state --once
```

Stop the simulator with Ctrl+C in terminal 1.

> [!NOTE]
> Run without a controller with this:
>
> ```bash
> python3 ~/rovc/keyboard_joy.py
> ```
>
> This creates a node with the name `keyboard_joy` which publishes `sensor_msgs/msg/Joy` to `/joy` topic

## Troubleshooting

- **Black water or low FPS** — Check `glxinfo -B` inside the simulator terminal. On a hybrid laptop, confirm the NVIDIA renderer appears after the exports. Check for shader link errors in the launch log.
- **Missing shader files** — Check `ldd "$(ros2 pkg prefix stonefish_ros2)/lib/stonefish_ros2/stonefish_simulator" | grep Stonefish`. The library should resolve inside this project's `.local/stonefish/lib`.
- **Invalid ThrusterState type or missing executable** — Source the local workspace in that terminal and check `ros2 pkg prefix stonefish_ros2` and `ros2 pkg executables rovc_control`.
- **Rebuilding controller changes** — Run `colcon build --base-paths src --build-base build-ros --packages-select rovc_control --symlink-install` and source the workspace again. For XML-only changes, restart the simulator.

Upstream references: [Stonefish v1.6](https://github.com/patrykcieslak/stonefish/tree/v1.6) · [ROS interface](https://github.com/patrykcieslak/stonefish_ros2/tree/96f0cbbd28622b2fc4064702e4f5eebaf2ad310d) · [Distrobox NVIDIA integration](https://distrobox.it/usage/distrobox-create/) · [NVIDIA PRIME](https://download.nvidia.com/XFree86/Linux-x86_64/495.44/README/primerenderoffload.html)
