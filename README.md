# RobotCraft 2024 — ROS 1 Hardware Integration & Driver Stack

[![ROS 1](https://img.shields.io/badge/ROS-Noetic%20%2F%20Melodic-22314E.svg)](http://wiki.ros.org/)
[![C++14 & Python 3](https://img.shields.io/badge/Lang-C%2B%2B14%20%7C%20Python%203-blue.svg)](#)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

ROS 1 (`catkin`) host-side hardware driver, URDF visualization package, and safety-interlocked open-loop trajectory controller developed for **RobotCraft 2024 (Group 2)** at Ingeniarius, Lda. (Coimbra/Porto, Portugal).

> **Scope & Attribution:**
> - `robotcraft2024_driver_g2` contains the Group 2 ROS 1 host driver bridge (`robot_driver.py`), C++ square-trajectory controller with IR collision halt (`square_test.cpp`), and launch/parameter configurations.
> - `robotcraft_robot_description` is the official RobotCraft 3D URDF/STL visualization model authored by **Andre Araujo (`welcome@ingeniarius.pt`, Ingeniarius, Lda.)**, preserved intact with original attribution.
> - Low-level Arduino Mega 2560 `rosserial` firmware runs on the robot microcontroller and is **not bundled** in this host-side repository.

---

## ROS 1 Node, Topic & TF Architecture

```mermaid
flowchart LR
    MCU["Arduino Mega 2560<br/>(External rosserial Firmware)"] -- "/dev/ttyACM0<br/>(115200 baud)" --> SERIAL["rosserial_python<br/>serial_node.py"]
    SERIAL -- "/pose (geometry_msgs/Pose)" --> DRV["robot_driver.py"]
    SERIAL -- "/front_distance, /left_distance,<br/>/right_distance (std_msgs/Float32)" --> DRV
    DRV -- "/odom (nav_msgs/Odometry)<br/>TF: odom -> base_link" --> RVIZ["RViz +<br/>robot_state_publisher"]
    DRV -- "/ir_{front,left,right}_sensor<br/>(sensor_msgs/Range)" --> SQ["square_test (C++)"]
    SQ -- "/cmd_vel (geometry_msgs/Twist)" --> SERIAL
```

---

## Repository Structure

```text
ROS_Integration/
├── robotcraft2024_driver_g2/
│   ├── config/driver_params.yaml           # Frame IDs, IR unit scaling, trajectory & safety params
│   ├── launch/
│   │   ├── robot_bringup.launch            # Full stack: rosserial + driver + RViz/URDF
│   │   ├── robot_firmware.launch           # rosserial_python serial bridge
│   │   ├── robot_driver.launch             # Host telemetry driver node
│   │   ├── display_robotcraft.launch       # URDF + robot_state_publisher + RViz
│   │   └── square_test.launch              # Safety-interlocked C++ square trajectory test
│   ├── scripts/robot_driver.py             # ROS 1 node wrapping driver_core helpers
│   ├── src/
│   │   ├── robotcraft2024_driver_g2/driver_core.py  # Pure-Python REP-117 range & quaternion logic
│   │   └── square_test.cpp                 # Parameterized C++14 state machine w/ collision halt
│   ├── tests/test_driver_and_configs.py    # Unit & static XML/URDF/CMake validation tests
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── setup.py
├── robotcraft_robot_description/           # RobotCraft URDF & STL meshes (Ingeniarius, Lda.)
├── .github/workflows/ci.yml
├── .gitignore
└── LICENSE
```

---

## Build & Run (ROS 1 Noetic / Ubuntu 20.04)

Clone directly into your catkin workspace `src/` folder:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/yusufkozann/ROS_Integration.git
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

### Launch Full Robot Bringup

```bash
roslaunch robotcraft2024_driver_g2 robot_bringup.launch port:=/dev/ttyACM0 baud:=115200
```

### Run the Open-Loop Square Test (with IR Collision Safety Interlock)

```bash
roslaunch robotcraft2024_driver_g2 square_test.launch
```

---

## Automated Validation (No ROS Master Required)

Pure-Python sensor/quaternion helpers, URDF/XML syntax, package name consistency, and CMake source mappings can be tested on any Linux/macOS/Windows machine:

```bash
pip install pytest PyYAML
pytest robotcraft2024_driver_g2/tests
```

---

## Engineering Fixes Applied

- Removed ~390 machine-specific `build/` and `devel/` catkin artifacts from version control and added a standard ROS `.gitignore`.
- Fixed package name mismatch (`ros_interface_ws` → `robotcraft2024_driver_g2`) across `package.xml`, `CMakeLists.txt`, and all launch files.
- Fixed `square_test.cpp` C++ compilation error (`sensor_msgs::Rangex` → `sensor_msgs::Range`), corrected `CMakeLists.txt` source path (`src/square_test.cpp`), unified range units to meters (fixing mm vs. m mismatch), added sensor-received guards, and enforced an actual zero-velocity halt on obstacle detection.
- Fixed `robot_driver.py` immediate exit (`rospy.spin` → `rospy.spin()`), added `#!/usr/bin/env python3`, populated `odom.child_frame_id`, added REP-117 range clamping and quaternion normalization, and extracted testable pure-Python helpers.

---

## License

`robotcraft2024_driver_g2` is licensed under the [MIT License](LICENSE). `robotcraft_robot_description` retains original authorship by Ingeniarius, Lda.
