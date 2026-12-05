# Autonomous ArUco Treasure Hunt (ROS 2 Jazzy)

## Team Members
   * **Amri Abdelouafi** — `7708121`
   * **Mohamed Ahmed Mohamed Tawakol** — `7952397`
------------------------------------------------------------------------
* **Course:** Experimental Robotics Laboratory (`erl1`)
* **Program:** M.Sc. in Robotics Engineering 
* **University:** University of Genoa (UniGe)
* **ROS Distribution:** ROS 2 Jazzy
* **Platforms:** Gazebo Simulation & Physical Husarion ROSbot 3

---

## Project Overview

An autonomous mobile robot navigation and visual-servoing system implemented in **ROS 2 Jazzy**, using `rclpy`, OpenCV, and `cv_bridge`.

The robot explores an environment containing four ArUco markers, detects markers from the `DICT_ARUCO_ORIGINAL` dictionary (IDs `1` through `4`), and approaches them using **Image-Based Visual Servoing (IBVS)**. After reaching a marker, the robot executes the corresponding navigation instruction using closed-loop odometry-based rotation. The mission continues until the robot reaches **Marker 4**, which represents the final treasure location.

### Key Features
* Real-time ArUco marker detection.
* Marker selection based on apparent pixel size.
* Image-based horizontal alignment.
* Distance control based on apparent marker size.
* Odometry-based closed-loop rotation.
* Annotated camera images published on `/marker_image`.
* Mission status messages published on `/treasure_hunt/status`.

---

## Demonstration Videos

### 1. Gazebo Simulation
https://github.com/user-attachments/assets/1ab3df09-9f87-42d4-8ce0-e34db408984e

### 2. Physical Husarion ROSbot 3
https://github.com/user-attachments/assets/ffdce26a-7b45-43e8-9ff0-a73852f31619

---

## System Architecture

The `TreasureHuntNode` (`treasure_hunt_node.py`) is organized into four main functional modules:

### 1. ArUco Perception & Camera Processing
The perception module receives camera images and intrinsic parameters through ROS 2 subscriptions:
* Subscribes to the camera image topic (`image_topic`) and camera intrinsic parameters (`camera_info_topic`).
* Converts ROS `Image` messages into OpenCV frames using `cv_bridge` and converts them into grayscale for marker detection.
* Detects markers using OpenCV's `DICT_ARUCO_ORIGINAL` dictionary and extracts the ID and four corner coordinates of each detected marker.

For every detected marker, the system calculates:
* The horizontal pixel coordinate of its center, $u$.
* The vertical pixel coordinate of its center, $v$.
* Its average apparent side length, $s$, in pixels:

$$s = \frac{1}{4}\sum_{i=1}^{4} l_i$$

where $l_i$ represents the pixel length of each marker edge.

The camera focal length $f_x$ is obtained from the `CameraInfo` message and used to scale the target marker size when enabled:

$$s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}$$

Detected markers are annotated with green outlines and their corresponding IDs, then published on `/marker_image`.

---

### 2. Image-Based Visual Servoing (IBVS)
The robot uses the detected marker position and apparent size to control its linear and angular velocities. It selects the largest visible, unvisited marker among IDs `1`, `2`, `3`, and `4`.

#### Control Errors
1. **Horizontal centering error:**
   $$e_u = u - u_c$$
   where $u$ is the detected marker center and $u_c$ is the image center.

2. **Marker size error:**
   $$e_s = s_d - s$$
   where $s_d$ is the desired apparent marker size and $s$ is the current apparent marker size.

#### Proportional Control Laws
* **Linear velocity:**
  $$v = k_v \cdot e_s$$
* **Angular velocity:**
  $$\omega = -k_\omega \cdot e_u$$

The controller applies velocity limits to prevent excessive robot motion and executes visual servoing in two stages:
1. **`ALIGN`:** The robot rotates to bring the marker toward the horizontal center of the camera image.
2. **`APPROACH`:** The robot moves forward while continuously correcting its heading until the marker reaches the target apparent size.

---

### 3. Closed-Loop Odometry Rotation
After reaching a marker, the robot uses odometry (`odom_topic`) to execute the required rotation by extracting the current yaw angle from its orientation quaternion:

$$\psi = \mathrm{atan2}\left(2(wz+xy),\ 1-2(y^2+z^2)\right)$$

The desired heading is calculated by adding the required rotation ($\Delta\psi$) to the current yaw:

$$\psi_{\mathrm{target}} = \psi + \Delta\psi$$

The angular error is normalized to the interval $[-\pi, \pi]$:

$$e_\psi = \mathrm{atan2}\left(\sin(\psi_{\mathrm{target}}-\psi),\ \cos(\psi_{\mathrm{target}}-\psi)\right)$$

The controller calculates the angular velocity proportionally (bounded by the configured maximum angular speed):

$$\omega = k_{\mathrm{yaw}} \cdot e_\psi$$

A timer executes the control loop at **20 Hz** until the heading error satisfies:

$$\vert{}e_\psi\vert{} \leq \psi_{\mathrm{tolerance}}$$

Once within tolerance, the robot stops and returns to the marker-search state.

---

### 4. Treasure Hunt State Machine
The mission is controlled by a Finite State Machine (FSM) with the following states:

| State | Description |
| :--- | :--- |
| `SEARCH` | Searches for a valid, unvisited ArUco marker. |
| `ALIGN` | Aligns the selected marker with the camera image center. |
| `APPROACH` | Moves toward the marker using its apparent pixel size. |
| `WAIT_ODOM` | Waits for odometry data before calculating a rotation target. |
| `TURN` | Executes a closed-loop rotation using odometry. |
| `DONE` | Stops the robot after reaching Marker 4. |

#### Marker Navigation Rules
When the robot reaches a marker, its ID determines the next action. Completed marker IDs are stored in the `used_ids` set to prevent revisiting them:

| Marker ID | Navigation Instruction | Rotation |
| :---: | :--- | :---: |
| **1** | Turn right | $-90^\circ$ |
| **2** | Rotate 180 degrees | $180^\circ$ |
| **3** | Turn left | $+90^\circ$ |
| **4** | Treasure found — stop | $0^\circ$ |

---

## Sim-to-Real Considerations

Adapting the controller from Gazebo simulation to the physical Husarion ROSbot 3 requires accounting for hardware and environmental differences:

1. **Camera Intrinsics and Target Scaling:** Different cameras have different focal lengths. Setting `scale_target_with_focal_length: true` reads $f_x$ from `CameraInfo` and scales $s_d$ using $s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}$ to maintain a consistent stopping distance.
2. **Motor Response and Velocity Limits:** Because of motor characteristics and wheel-ground friction, parameters such as linear approach speed, search speed, maximum angular velocity, and control gains should be tuned on the physical platform to avoid stalling or overshooting.
3. **Camera Image and Marker Detection:** Lighting conditions and image noise affect detection accuracy. Pixel tolerances (`pixel_tolerance: 18.0`, `marker_size_tolerance_px: 10.0`) determine alignment and stopping thresholds.
4. **ROS 2 Topics and Communication:** Default topic names must match those exposed by the physical ROSbot or simulation environment:

| Data | Default Topic |
| :--- | :--- |
| Camera Image | `/camera/image_raw` |
| Camera Information | `/camera/camera_info` |
| Odometry | `/odom` |
| Velocity Commands | `/cmd_vel` |
| Annotated Image | `/marker_image` |
| Mission Status | `/treasure_hunt/status` |

---

## Main Controller Parameters

The controller exposes configurable parameters that can be adjusted without modifying the source code:

| Parameter | Default Value | Purpose |
| :--- | :---: | :--- |
| `marker_size_m` | `0.20 m` | Physical ArUco marker size |
| `target_marker_side_px` | `166 px` | Desired apparent marker size |
| `sim_reference_fx_px` | `320 px` | Reference camera focal length |
| `scale_target_with_focal_length` | `true` | Enables focal-length target scaling |
| `linear_speed` | `0.10 m/s` | Maximum approach speed |
| `search_speed` | `0.08 m/s` | Forward search speed |
| `max_angular_speed` | `0.45 rad/s` | Maximum angular velocity |
| `angular_gain` | `0.0025` | Visual angular control gain |
| `linear_gain` | `0.0015` | Visual linear control gain |
| `pixel_tolerance` | `18 px` | Horizontal alignment tolerance |
| `marker_size_tolerance_px` | `10 px` | Marker size stopping tolerance |
| `yaw_tolerance_rad` | `0.04 rad` | Rotation completion tolerance |
| `turn_timeout_sec` | `12 s` | Maximum rotation duration |
| `forward_search_when_lost` | `true` | Allows slow forward movement during search |
| `annotate_all_detections` | `true` | Draws outlines and IDs on detected markers |

---

## How to Run

### 1. Clone the Repository
    ccd ~/ros2_ws/src
    git clone <YOUR_GITHUB_REPOSITORY_URL>
###2. Build the Package

    cd ~/ros2_ws
    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source install/setup.bash

### 3. Run in Gazebo Simulation

Terminal 1 — Launch the Gazebo assignment environment:

       export GZ_SIM_RESOURCE_PATH="$HOME/ros2_ws/src/erl1/models:$HOME/ros2_ws/src/erl1"
       ros2 launch erl1 spawn_assignment.launch.py

Terminal 2 — Run the ArUco Treasure Hunt controller:
        
    cd ~/ros2_ws
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    
    ros2 run erl1_aruco_treasure_hunt treasure_hunt --ros-args \
       -p image_topic:=/camera/image \
       -p camera_info_topic:=/camera/camera_info

Note: The Gazebo launch configuration bridges the camera image to /camera/image, overriding the controller's default /camera/image_raw.

### 4. Run on Physical Husarion ROSbot 3

Ensure your laptop is connected to the laboratory Wi-Fi network and configured to communicate with rosbot_3:

    export ROS_DOMAIN_ID=13
    unset ROS_LOCALHOST_ONLY
    cd ~/Desktop/erl1
    source install/setup.bash
    ros2 run erl1 treasure_hunt.py

### 5. Display the Detected Markers

Open a new terminal window (set export ROS_DOMAIN_ID=13 if using the physical ROSbot) and launch rqt_image_view:

       ros2 run rqt_image_view rqt_image_view /marker_image

### Repository Structure

    ros2_ws/
    └── src/
        ├── erl1/
        │   ├── launch/
        │   ├── models/
        │   └── ...
        └── aruco_treasure_hunt/
            └── erl1_aruco_treasure_hunt/
                ├── config/
                │   └── treasure_hunt.yaml
                ├── launch/
                │   └── treasure_hunt.launch.py
                ├── erl1_aruco_treasure_hunt/
                │   └── treasure_hunt_node.py
                ├── package.xml
                ├── setup.cfg
                └── setup.py

