#!/usr/bin/env bash
# Builds ORB-SLAM3 on Ubuntu 20.04 (WSL2 or native).
# Usage: bash docker/orbslam3/setup_orbslam3.sh        (JOBS=2 by default; raise if you have >16 GB RAM)
set -euo pipefail

JOBS="${JOBS:-2}"
ORB_COMMIT=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4   # UZ-SLAMLab/ORB_SLAM3 master, 2022-02-10
PANGOLIN_TAG=v0.6                                      # newer Pangolin needs C++17 and breaks ORB-SLAM3

sudo apt-get update
sudo apt-get install -y build-essential cmake git pkg-config \
  libeigen3-dev libopencv-dev libboost-serialization-dev libssl-dev \
  libgl1-mesa-dev libglew-dev libepoxy-dev python3-pip unzip wget

# --- Pangolin ---
if [ ! -d "$HOME/Pangolin" ]; then
  git clone --branch "$PANGOLIN_TAG" --depth 1 https://github.com/stevenlovegrove/Pangolin.git "$HOME/Pangolin"
fi
mkdir -p "$HOME/Pangolin/build" && cd "$HOME/Pangolin/build"
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j"$JOBS"
sudo make install
sudo ldconfig

# --- ORB-SLAM3 ---
if [ ! -d "$HOME/ORB_SLAM3" ]; then
  git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$HOME/ORB_SLAM3"
fi
cd "$HOME/ORB_SLAM3"
git checkout "$ORB_COMMIT"
# Fix 1: Ubuntu 20.04 ships OpenCV 4.2, CMakeLists demands 4.4
sed -i 's/find_package(OpenCV 4.4)/find_package(OpenCV 4.2)/' CMakeLists.txt
# Fix 2: build.sh uses unbounded `make -j` -> out-of-memory on 12 GB machines
sed -i "s/make -j[0-9]*/make -j$JOBS/" build.sh
# Fix 3: mono_tum saves keyframes only -> also save the per-frame trajectory (EuRoC format, ns)
grep -q 'SaveTrajectoryEuRoC' Examples/Monocular/mono_tum.cc || \
  sed -i 's|^    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");|&\n    // Per-frame trajectory (EuRoC format: timestamp in ns); works for monocular, unlike SaveTrajectoryTUM\n    SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt");|' \
  Examples/Monocular/mono_tum.cc
./build.sh

ls -l Examples/Monocular/mono_tum Examples/RGB-D/rgbd_tum
echo "ORB-SLAM3 build OK"
