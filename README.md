# map_tools
Conversion from point clouds to grid maps, creation of cost maps, loading grid maps, etc. ...

![workflow](https://github.com/eieioF11/map_tools/actions/workflows/release.yml/badge.svg)
## pkgs
- cost_map
- map_loader
- pointcloud_removal
- pointcloud_to_grid
- pointcloud_to_scan
- scan_to_pointcloud

# Dependence
- [ros2_common_tools](https://github.com/eieioF11/ros2_common_tools)

# Installation
## Installation with apt
Go to the following site to add a repository
※Installation by rosdep is also possible by adding a repository.

https://eieiof11.github.io/ppa/

```bash
sudo apt install ros-$ROS_DISTRO-data-logger ros-$ROS_DISTRO-extension-node ros-$ROS_DISTRO-common-utils
cd ros2_ws/src
git clone https://github.com/eieioF11/map_tools.git
cd ../
colcon build --symlink-install
```
## Build Manually
```bash
cd ros2_ws/src
git clone --recursive https://github.com/eieioF11/ros2_common_tools.git
git clone https://github.com/eieioF11/map_tools.git
cd ../
colcon build --symlink-install
```
