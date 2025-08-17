# R1D1: Complete Mobile Manipulation Robot System

This repository contains a comprehensive ROS 2 robotics project implementing the **R1D1** robot - a versatile mobile manipulation system combining navigation, perception, and precise object manipulation capabilities.

## 🤖 System Overview

R1D1 is a sophisticated service robot designed for autonomous manipulation tasks. The system integrates computer vision, motion planning, and mobile robotics to create a complete solution for object detection, navigation, and manipulation.

## 🏗️ System Architecture

The project consists of **4 main components** working together:

### 1. 🎯 ArUco Marker Detection (`aruco_marker/`)
**Computer vision system for object detection and localization**

- **Detects ArUco markers** (QR-code-like visual tags) from camera feeds
- **Calculates 3D pose** (position + orientation) of detected markers  
- **Publishes transform data** to help the robot understand object locations
- **Real-time visual feedback** showing detected markers with coordinate axes
- **Key Features**:
  - Works with RGB cameras (tested with Gazebo simulation camera)
  - Handles camera calibration parameters
  - Publishes pose data as ROS messages for other systems

### 2. 🦾 Motion Planning (`move_there/`)
**High-level arm control using MoveIt2**

- **MoveIt2 integration** for sophisticated motion planning
- **Collision avoidance** - prevents arm from hitting itself or obstacles
- **Precise positioning** - moves gripper to specific 3D coordinates
- **Path optimization** - finds smooth, efficient movement paths
- **Example**: Move arm to position (0.3, 0.2, 1.27) with specific orientation

### 3. 🏗️ Robot Description (`r1d1_description/`)
**Complete 3D model and simulation setup**

**Hardware Components**:
- **Mobile base** with differential drive (left/right wheels + caster)
- **7-DOF robotic arm** (7 degrees of freedom for flexible manipulation)
- **Parallel gripper** with two fingers for grasping
- **RGB-D camera** for vision (mounted on adjustable screen)
- **LiDAR sensor** for navigation and mapping
- **Vertical slider** for height adjustment
- **Display screen** for user interface

**Simulation Features**:
- **Gazebo integration** for realistic physics simulation
- **URDF/XACRO model** with accurate inertial properties
- **ROS 2 Control** for hardware abstraction
- **Sensor simulation** (camera, LiDAR)

### 4. ⚙️ Motion Planning Configuration (`r1d1_moveit2_config/`)
**MoveIt2 setup for advanced manipulation**

**Planning Groups**:
- **`arm`**: 7-joint manipulator for reaching and positioning
- **`gripper`**: 2-finger parallel gripper for grasping
- **`slider`**: Vertical positioning system

**Pre-defined Poses**:
- **"home"**: Safe starting position for the arm
- **"open"/"close"**: Gripper states for grasping operations

**Safety Features**:
- **Collision checking** between all robot parts
- **Joint limits** to prevent damage
- **Motion constraints** for safe operation

## 🚀 Quick Start

### Prerequisites
- ROS 2 Humble or Jazzy
- MoveIt2
- Gazebo
- OpenCV with ArUco support

### Building the Project
```bash
# Clone the repository
git clone <repository-url>
cd r1d1

# Build all packages
colcon build

# Source the workspace
source install/setup.bash
```

### Running the Simulation
```bash
# Launch the complete simulation
ros2 launch r1d1_description sim.launch.py

# In another terminal, start MoveIt2
ros2 launch r1d1_moveit2_config demo.launch.py

# Run ArUco marker detection
ros2 run aruco_marker detect_markers

# Execute motion planning example
ros2 run move_there move_at_position
```

## 🛠️ Technical Stack

- **ROS 2 Humble/Jazzy** - Robot middleware
- **MoveIt2** - Motion planning framework
- **Gazebo** - Physics simulation
- **OpenCV** - Computer vision
- **URDF/XACRO** - Robot modeling
- **Python & C++** - Programming languages

## 🎮 How It Works

The system operates through integrated perception and manipulation:

1. **Vision**: ArUco detector identifies objects and their poses
2. **Planning**: MoveIt2 computes safe motion paths
3. **Execution**: Robot moves to target locations and manipulates objects
4. **Navigation**: Mobile base positions robot optimally for tasks

## 🚀 Applications

This robot system is suitable for:

- **Warehouse Automation**: Navigate, find objects, pick and place
- **Service Robotics**: Fetch and deliver items in offices/homes  
- **Research Platform**: Test manipulation and navigation algorithms
- **Educational Tool**: Learn robotics with a complete system

## 🐳 Docker Support

This system was tested in Docker environment with ROS 2 Humble. The repository contains basic directories with URDF files and STL meshes that can be used to simulate this robot in Gazebo or for any other relevant robotics tasks.

## 📁 Repository Structure

```
r1d1/
├── aruco_marker/           # Computer vision for object detection
├── move_there/             # Motion planning and execution
├── r1d1_description/       # Robot model and simulation setup
├── r1d1_moveit2_config/    # MoveIt2 configuration
├── Dockerfile              # Docker configuration
└── README.md              # This file
```

## 🤝 Contributing

Contributions are welcome! Please feel free to submit issues, feature requests, or pull requests to improve the R1D1 system.
