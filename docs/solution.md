# Gate Navigation Project

## 1. Overview
This repository contains a ROS2-based autonomous navigation solution that enables an underwater vehicle (AUV) to detect, align with, and pass through a gate using visual and spatial feedback.  
It includes:
- Source code for the `gate_navigation` node  
- A video demonstrating three consecutive successful runs  
- A written explanation of the approach and reasoning behind the design choices

---

## 2. Problem Description
The goal was to design a control node that allows the robot to:
1. Detect a gate using bounding box data from a vision system.  
2. Move to an approach point in front of the gate.  
3. Align its yaw and depth with the gate’s center.  
4. Pass through the gate smoothly without collision.

---

## 3. Solution Design

### (a) System Overview
The node subscribes to `/main_camera/detection/bounding_boxes` (`vision_msgs/BoundingBoxArray`) and uses TF transforms from both `gate/base_link` and `auv/base_link`.  
A state machine controls the behavior:
- **SEARCH** – Rotate to find the gate.  
- **ALIGN_APPROACH** – Compute the approach point in front of the gate and move towards it.  
- **ALIGNED** – Center visually using camera feedback.  
- **PASS_GATE** – Move straight for a fixed duration to pass through.  

### (b) Control Strategy
- **Linear X (Forward)**: PD control to prevent overshoot.  
- **Yaw (Rotation)**: PI control based on angle difference between AUV and gate’s inward normal.  
- **Depth (Z)**: PI control to match the gate’s vertical position.  
- The inward normal of the gate is determined geometrically by computing the vector from the approach point to the gate center.

### (c) Mode Switching
At startup, the node calls the MAVROS service `/mavros/set_mode` to enter **GUIDED** mode, ensuring manual control is disabled and velocity commands are accepted.

### (d) Simplified Gate Passing
Instead of relying on frame-missing logic, once the gate is visually centered, the robot moves forward for a fixed duration (e.g., 5 seconds) before declaring "Passed through the gate!"

---

## 4. Key Parameters
| Parameter | Description | Default |
|------------|-------------|----------|
| `approach_offset` | Distance (m) from gate to approach point | 3.0 |
| `pass_duration` | Duration (s) of forward motion after centering | 5.0 |
| `kp_x`, `kd_x` | PD gains for forward control | 0.4, 0.2 |
| `kp_yaw`, `ki_yaw` | PI gains for yaw control | 0.8, 0.02 |
| `kp_z`, `ki_z` | PI gains for depth control | 0.2, 0.05 |

---

## 5. Demonstration
A demonstration video showing **three consecutive successful runs** is available here:  
📹 [`docs/videos/Simulation.webm`](docs/videos/Simulation.webm)

---

## 6. How to Run
```bash
# Build workspace
cd probation_ws
colcon build --symlink-install
source install/local_setup.bash

# Start ROS-TCP endpoint and Unity simulation
ros2 run ros_tcp_endpoint default_server_endpoint

# Run the gate navigation node
ros2 run gate_navigation gate_navigation
