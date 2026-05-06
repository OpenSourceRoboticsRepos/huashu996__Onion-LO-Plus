# Onion-LO++: An Adaptive and Degradation-Resistant Continuous-Time LiDAR Odometry

> **Accepted by IEEE International Conference on Robotics and Automation (ICRA) 2026**

## 📌 Overview

**Onion-LO++** builds upon **Onion-LO** and aims to push the limits of single-LiDAR odometry in challenging scenarios, including aggressive motion, sparse structures, and severe geometric degeneracy.

Unlike tightly coupled multi-sensor systems, Onion-LO++ relies only on LiDAR measurements while maintaining robust and accurate pose estimation across diverse LiDAR types, motion patterns, and environmental conditions.

<div align="center">
  <img src="doc/1.png" width="800">
</div>

Onion-LO++ improves the point cloud segmentation and adaptive downsampling strategies of Onion-LO to enhance robustness in degeneration-prone environments. In addition, it introduces a continuous-time trajectory model into the back-end optimization, enabling stable operation under aggressive motion and motion distortion.

---

## ✨ Key Features

- **Single-LiDAR odometry** without relying on IMU, GNSS, or camera measurements.
- **Adaptive segmentation and downsampling** for robust operation across different LiDAR types and scene scales.
- **Degeneration-resistant optimization** for weakly constrained environments such as tunnels, corridors, vegetation, and large-scale outdoor scenes.
- **Continuous-time trajectory estimation** to handle aggressive motion and LiDAR motion distortion.
- **Generalizable performance** across multiple public datasets and real-world scenarios.

---

### ✅ 2. Demo
| Dataset | Demo | Dataset | Demo |
|-----------|--------|-----------|--------|
| Botanic Garden     | ![](doc/GRADEN.gif) | GEODE      | ![](doc/Tuunnel4.gif) |
| HILTI 2021       | ![](doc/HILTI.gif) | MARS-LIVG     | ![](doc/town03.gif) |
| FAST-LIVO2      | ![](doc/fastlivo2_culture.gif) | FAST-LIVO2      | ![](doc/fastlivo2_wall.gif) |
---
## 🎥 Video
The complete experimental demo video is available on YouTube:
👉 [Onion-LO++ Experimental Video](https://youtu.be/KeuztpNi5Vs)
---

### ✅ 4. Build

Recommended System **Ubuntu 20.04 + ROS Noetic**

### 🔧 Dependency

```bash
# 1. Livox SDK
cd livox_sdk/build
cmake ..
make -j8
sudo make install

# 2. fmt
cd fmt/build
cmake ..
make -j8
sudo make install

# 3. Eigen
cd eigen/build
cmake ..
make -j8
sudo make install

# 4. Sophus
sudo apt-get install ros-noetic-sophus

# 5. Ceres Solver
sudo apt-get install libceres-dev

# 6. PCL
sudo apt install libpcl-dev
sudo apt install pcl-tools

# 7. Others
sudo apt-get install ros-noetic-tf2-sensor-msgs
sudo apt-get install ros-noetic-eigen-conversions
sudo apt-get install liboctomap-dev
sudo apt install ros-noetic-octomap ros-noetic-octomap-rviz
```

### 🔧 Build
```bash
mkdir -p ~/onion_lo_plus_ws/src
cd ~/onion_lo_plus_ws/src
git clone git@github.com:*****/Onion-LO-Plus.git
cd..
catkin_make
source devel/setup.bash
```

### 🔧 Run
After modifying the config file for your environment, you can run Onion-LO++. Here is an example to test it with a Livox LiDAR.
```bash
roslaunch onion_lo_plus livox.launch
rosbag play your_data.bag
```

## Acknowledgement
Thanks for pioneering work [KISS-ICP](https://github.com/PRBonn/kiss-icp) (VoxelMap Management), [Traj-LO](https://github.com/kevin2431/Traj-LO) (Continuous-Time).

