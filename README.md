# turtlebot3-maze-flag-collector

🚩 Autonomous Capture-the-Flag Navigation for TurtleBot3 Burger using ROS Noetic

An autonomous navigation system for a real TurtleBot3 Burger that captures five user-defined flags inside a maze environment, dynamically avoids obstacles using LiDAR, and returns to its starting position after completing the mission.

---

## 🎥 Demo Video

Watch the project in action:

▶️ https://youtu.be/eRp6knNhsqI

The demo showcases:

* Interactive flag placement in RViz
* AMCL localization
* Intelligent nearest-goal selection
* Dynamic obstacle avoidance
* Automatic replanning
* Return-to-home behavior

---

## Overview

This project demonstrates autonomous navigation and decision-making with a physical TurtleBot3 Burger robot.

Five target flags are placed interactively in RViz. The robot:

1. Receives flag locations from the operator.
2. Determines the nearest reachable flag using actual planned path length.
3. Navigates toward the target.
4. Avoids unexpected obstacles using LiDAR data.
5. Captures the flag and removes its marker.
6. Repeats until all flags are collected.
7. Returns to its original position.

The entire navigation stack, tuning parameters, map files, launch files, and RViz configuration are included in this repository.

---

## Features

* 🚩 Interactive flag placement in RViz
* 🧭 AMCL localization
* 🗺️ Global path planning with move_base
* 📍 Nearest-flag selection based on planned path length
* 🚧 Real-time obstacle avoidance using LiDAR
* 🔄 Automatic replanning
* 🎯 Flag capture detection
* 🏠 Return-to-home behavior
* ⚙️ Fully tuned navigation stack
* 🤖 Tested on a real TurtleBot3 Burger robot

---

## Requirements

### Software

* Ubuntu 20.04
* ROS Noetic
* Python 3

### Hardware

* TurtleBot3 Burger
* LDS-02 LiDAR
* OpenCR firmware configured for LDS-02
* Laptop connected to the same network as the robot

---

## Installation

Install required ROS packages:

```bash
sudo apt update

sudo apt install \
ros-noetic-turtlebot3 \
ros-noetic-turtlebot3-bringup \
ros-noetic-turtlebot3-description \
ros-noetic-map-server \
ros-noetic-amcl \
ros-noetic-move-base \
ros-noetic-global-planner \
ros-noetic-teb-local-planner \
ros-noetic-dwa-local-planner \
ros-noetic-rviz
```

---

## Build

Clone the repository into your catkin workspace:

```bash
cd ~/catkin_ws/src

git clone https://github.com/YOUR_USERNAME/turtlebot3-maze-flag-collector.git

cd ~/catkin_ws

rosdep install --from-paths src --ignore-src -r -y

catkin_make

source devel/setup.bash
```

Set TurtleBot3 model:

```bash
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc

source ~/.bashrc
```

---

## Running the Project

### Step 1 — Start TurtleBot3

On the robot:

```bash
export TURTLEBOT3_MODEL=burger

roslaunch turtlebot3_bringup turtlebot3_robot.launch
```

Wait until:

```text
Calibration End
```

appears.

---

### Step 2 — Launch Navigation Stack

On the laptop:

```bash
export TURTLEBOT3_MODEL=burger

source ~/catkin_ws/devel/setup.bash

roslaunch turtlebot3_maze_flag_collector maze_navigation.launch
```

This starts:

* map_server
* AMCL localization
* move_base
* TEB local planner
* Costmaps
* RViz
* flag_collector node

---

### Step 3 — Place Flags

Inside RViz:

1. Set the initial robot pose using **2D Pose Estimate**.
2. Select **Publish Point**.
3. Click five locations on the map.

Red markers labeled 1–5 appear.

After the fifth point is placed, the mission starts automatically.

---

## Navigation Strategy

At every decision point, the robot evaluates all remaining flags.

Instead of choosing the nearest target by straight-line distance, it computes the path to every flag using:

```text
/move_base/make_plan
```

The flag with the shortest planned path is selected.

Unreachable goals are ignored.

---

## Dynamic Obstacle Avoidance

The local costmap subscribes to:

```text
/scan
```

using LiDAR measurements.

Objects not present in the map are inserted into the costmap in real time, allowing the robot to safely replan around unexpected obstacles.

---

## Return-to-Home Behavior

Once all five flags are captured:

* The final target is cleared.
* The robot navigates back to its recorded starting pose.
* Mission execution finishes.

---

## Project Structure

```text
turtlebot3-maze-flag-collector/
│
├── launch/
│   ├── amcl.launch
│   ├── maze_navigation.launch
│   └── move_base.launch
│
├── maps/
│   ├── my_map.pgm
│   └── my_map.yaml
│
├── param/
│   ├── base_local_planner_params.yaml
│   ├── costmap_common_params.yaml
│   ├── dwa_local_planner_params.yaml
│   ├── global_costmap_params.yaml
│   ├── global_planner_params.yaml
│   ├── local_costmap_params.yaml
│   ├── move_base_params.yaml
│   └── teb_local_planner_params.yaml
│
├── rviz/
│   └── maze_navigation.rviz
│
├── scripts/
│   └── flag_collector.py
│
├── CMakeLists.txt
├── package.xml
├── README.md
└── .gitignore
```

---

## Technologies Used

* ROS Noetic
* TurtleBot3 Burger
* Python
* RViz
* AMCL
* move_base
* TEB Local Planner
* DWA Local Planner
* Costmaps
* LiDAR
* Occupancy Grid Maps

---

## Tested On

* Ubuntu 20.04
* ROS Noetic
* TurtleBot3 Burger
* LDS-02 LiDAR

---

## Author

**Samandar Sabitov**

Robotics • ROS • Autonomous Navigation • Python