# Autonomous ArUco Treasure Hunt (ROS 2 Jazzy)

## Team Members

* Amri Abdelouafi — 7708121
* Mohamed Ahmed Mohamed Tawakol — 7952397

* **Course:** Experimental Robotics Laboratory (erl1)
* **Program:** M.Sc. in Robotics Engineering
* **University:** University of Genoa (UniGe)
* **ROS Distribution:** ROS 2 Jazzy
* **Platforms:** Gazebo Simulation & Physical Husarion ROSbot 3

---

## Project Overview

An autonomous mobile robot navigation and visual-servoing system implemented in ROS 2 Jazzy, using `rclpy`, OpenCV, and `cv_bridge`.

The robot explores an environment containing four ArUco markers, detects markers from the `DICT_ARUCO_ORIGINAL` dictionary (IDs 1 through 4), and approaches them using Image-Based Visual Servoing (IBVS).

After reaching a marker, the robot executes the corresponding navigation instruction using closed-loop odometry-based rotation. The mission continues until the robot reaches Marker 4, which represents the final treasure location.

### The system provides:

* Real-time ArUco marker detection.
* Marker selection based on apparent pixel size.
* Image-based horizontal alignment.
* Distance control based on apparent marker size.
* Odometry-based closed-loop rotation.
* Annotated camera images published on `/marker_image`.
* Mission status messages published on `/treasure_hunt/status`.

---

## Demonstration Videos

### Gazebo Simulation

https://github.com/user-attachments/assets/1ab3df09-9f87-42d4-8ce0-e34db408984e

### Physical Husarion ROSbot 3

https://github.com/user-attachments/assets/ffdce26a-7b45-43e8-9ff0-a73852f31619

---

## System Architecture

The `TreasureHuntNode` (`treasure_hunt_node.py`) is organized into four main functional modules:

### 1. ArUco Perception & Camera Processing

The perception module receives camera images and camera intrinsic parameters through ROS 2 subscriptions.

* Subscribes to the camera image topic (`image_topic`).
* Subscribes to camera intrinsic parameters (`camera_info_topic`).
* Converts ROS Image messages into OpenCV frames using `cv_bridge`.
* Converts RGB/BGR images into grayscale for marker detection.
* Detects markers using OpenCV's `DICT_ARUCO_ORIGINAL` dictionary.
* Extracts the ID and four corner coordinates of each detected marker.

For every detected marker, the system calculates:

* The horizontal pixel coordinate of its center, $u$.
* The vertical pixel coordinate of its center, $v$.
* Its average apparent side length, $s$, in pixels.

The average side length is calculated from the four detected edges:

$$s = \frac{1}{4}\sum_{i=1}^{4} l_i$$

where $l_i$ represents the pixel length of each marker edge.

The camera focal length $f_x$ is obtained from the `CameraInfo` message. It is used to scale the target marker size when the corresponding parameter is enabled:

$$s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}$$

This allows the target apparent marker size to be adjusted according to the camera focal length.

Detected markers can be annotated with green outlines and their corresponding IDs. The resulting image is published on:

```text
/marker_image
