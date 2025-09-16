# **Onion-LO++: An Adaptive and Degradation-Resistant Continuous-Time LiDAR Odometry**

## 📌 What is Onion-LO++
Onion-LO++ builds upon Onion-LO and aims to overcome extreme scenarios such as aggressive motion and geometric degeneracy using only LiDAR, pushing the limits of single-LiDAR odometry.

### ✅ 1. System overview
<div align="center">
  <img src="doc/1.png" width="800">
</div>
Onion-LO++ enhances the point cloud segmentation and downsampling strategies of Onion-LO to mitigate degeneracy, and introduces a continuous-time trajectory model into the back-end optimization to enable stable operation under aggressive motion.

### ✅ 2. Demo
| Dataset | Demo | Dataset | Demo |
|-----------|--------|-----------|--------|
| Botanic Garden     | ![](doc/GRADEN.gif) | GEODE      | ![](doc/Tuunnel4.gif) |
| HILTI 2021       | ![](doc/HILTI.gif) | MARS-LIVG     | ![](doc/town03.gif) |
| FAST-LIVO2      | ![](doc/fastlivo2_culture.gif) | FAST-LIVO2      | ![](doc/fastlivo2_wall.gif) |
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

