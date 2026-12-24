# rovc

A standalone [Stonefish](https://github.com/patrykcieslak/stonefish) simulation of our eight-thruster underwater vehicle in open water. The scene is `rovc.scn`; the visual hull, collision hull, and propeller meshes are in `data/`. No ROS installation or ArduSub firmware is needed.

## Linux installation

Use a graphical desktop with OpenGL support. The commands below use Ubuntu 24.04 package names; on other distributions, install the equivalent Git LFS, C++17 compiler, CMake, OpenGL, GLM, SDL2, and FreeType development packages.

```sh
sudo apt update
sudo apt install git git-lfs build-essential cmake libgl-dev libglm-dev libsdl2-dev libfreetype-dev
git lfs install
```

### Install Stonefish

Build the **v1.6 release** in a private prefix so it can coexist with other Stonefish installations. Earlier development snapshots also identify themselves as 1.6.0 but have an incompatible API. Run these commands in the Linux environment where you will build and run `rovc`.

```sh
git clone --branch v1.6 --depth 1 https://github.com/patrykcieslak/stonefish.git
cmake -S stonefish -B stonefish/build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local/rovc/stonefish-v1.6"
cmake --build stonefish/build --parallel
cmake --install stonefish/build
```

### Download and run rovc

Replace `REPO_URL` with this repository’s clone URL. Git LFS downloads the vehicle’s visual mesh.

```sh
git clone REPO_URL rovc
cd rovc
git lfs pull
cmake -S . -B build-native -DCMAKE_BUILD_TYPE=Release \
  -DStonefish_DIR="$HOME/.local/rovc/stonefish-v1.6/lib/cmake/Stonefish"
cmake --build build-native --parallel
./build-native/rovc "$PWD"
```
