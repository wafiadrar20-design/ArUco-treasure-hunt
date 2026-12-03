# ROS 2 ArUco Treasure Hunt — Assignment 1

This repository is a ROS 2 Python package for the ArUco Treasure Hunt assignment. It implements marker detection, image-based visual servoing, odometry-closed-loop turns, a used-marker list, annotated camera output, and a status topic.

> **Important:** this is a complete implementation baseline, but it has not been run against your specific course Docker image or ROSbot in this environment. Before driving the physical robot, verify topic names and camera/turn directions in simulation at low speeds. The assignment slides do not specify the exact camera/odom topic names for every setup, so those are ROS parameters.

## Assignment behavior

- Uses `DICT_ARUCO_ORIGINAL` and assumes marker side length `0.20 m`.
- Drives forward slowly while searching for an unused marker with ID 1–4.
- Centers the marker in the image, then approaches until its apparent side reaches the configured target size.
- ID 1: turn right 90°; ID 2: turn 180°; ID 3: turn left 90°; after each turn, search forward for the next unused marker.
- ID 4: stop and report that the treasure was found.
- Uses odometry yaw feedback for turns; it does **not** use a fixed-duration turn.
- Publishes annotated images on `/marker_image` and status strings on `/treasure_hunt/status`.

## Package layout

```text
aruco_treasure_hunt/
├── README.md
└── erl1_aruco_treasure_hunt/
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    ├── config/treasure_hunt.yaml
    ├── launch/treasure_hunt.launch.py
    └── erl1_aruco_treasure_hunt/treasure_hunt_node.py
```

## 1. Copy the package into your ROS 2 workspace

Run these commands **inside the terminal/container that has ROS 2 and the course dependencies installed**. If your course container already has a workspace, use its existing `src` directory instead of creating a second workspace.

```bash
mkdir -p ~/ros2_ws/src
cp -r /path/to/aruco_treasure_hunt/erl1_aruco_treasure_hunt ~/ros2_ws/src/
cd ~/ros2_ws
```

Replace `/path/to/aruco_treasure_hunt` with the directory where you extracted this project. If you copied the project into the container using a mounted folder, use that mounted path.

## 2. Install dependencies and build

For a ROS 2 Jazzy Ubuntu container:

```bash
sudo apt update
sudo apt install -y ros-jazzy-cv-bridge python3-opencv python3-numpy
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If the course Docker image uses a different ROS 2 distribution, replace `jazzy` with that distribution. Do not install a second ROS distribution into an already configured course image.

## 3. Start the assignment simulation

In the terminal where the course's ROS/Gazebo environment is configured, start the course world as described in the assignment slides:

```bash
# Set this to the directory that contains the course's gazebo_models folder contents.
export GZ_SIM_RESOURCE_PATH="$HOME/gazebo_models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
ros2 launch erl1 assignment.launch.py
```

Keep the simulation running. In a second terminal **in the same container/environment**, source ROS and the workspace, then start this package:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch erl1_aruco_treasure_hunt treasure_hunt.launch.py
```

The course simulation launch is provided by the course repository/image; it is not included here because the uploaded assignment materials refer to `assignment.launch.py` and `assignment.sdf` but do not include those assets themselves.

## 4. Check topic names before running

Topic names differ across robot configurations. Check them in another terminal:

```bash
ros2 topic list
ros2 topic info /camera/image_raw
ros2 topic info /camera/camera_info
ros2 topic info /odom
ros2 topic info /cmd_vel
```

If your topic names differ, edit `config/treasure_hunt.yaml` or override parameters. For example:

```bash
ros2 run erl1_aruco_treasure_hunt treasure_hunt --ros-args \
  -p image_topic:=/your/camera/image \
  -p camera_info_topic:=/your/camera/camera_info \
  -p odom_topic:=/your/odom \
  -p cmd_vel_topic:=/your/cmd_vel
```

The expected message types are `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo`, `nav_msgs/msg/Odometry`, and `geometry_msgs/msg/Twist`.

## 5. Inspect the output

```bash
ros2 topic echo /treasure_hunt/status
ros2 topic hz /marker_image
```

Use `rqt_image_view` or another ROS image viewer to display `/marker_image`:

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/marker_image` in the viewer.

## 6. Camera target calibration

The assignment gives a simulation target marker side of approximately `166 px`. The real-robot target is scaled as:

`target_px_real = 166 * fx_real / fx_sim`

The node reads `fx_real` from `CameraInfo.K[0]`; `sim_reference_fx_px` must be set to the simulation camera's measured focal length in pixels. The default `320.0` is only a starting value—check the simulation `/camera_info`. If you want to use the same pixel target on all cameras, set `scale_target_with_focal_length: false`.

The slides mention both “about 50 cm” and a target size of 166 px / about 75 cm in different parts. Confirm the expected stopping distance with the instructor or by checking the provided simulation. Marker pixel size is the controller's stopping criterion.

## 7. Test safely

1. Run in simulation first and confirm the robot moves toward the marker.
2. If the robot turns away from a marker during alignment, stop it and reverse the sign of `angular_gain` in the controller or fix the camera-axis convention.
3. Confirm the odometry yaw sign matches `cmd_vel.angular.z`.
4. Keep the initial linear and angular speeds low.
5. Only run on the physical ROSbot after simulation and topic checks. Have an emergency stop available.

## State machine

`SEARCH → ALIGN → APPROACH → TURN → SEARCH`; marker 4 transitions to `DONE`. If odometry has not arrived at the moment a marker is reached, the node waits in `WAIT_ODOM` before beginning the turn.

## Limitations / items to verify in your Docker image

- The exact camera, camera-info, odometry, and velocity topic names.
- `sim_reference_fx_px` from simulation camera info.
- Whether the robot's camera image is oriented consistently with the assignment's visual-servoing sign convention.
- The course image must include OpenCV's ArUco module (`cv2.aruco`). If importing `cv2.aruco` fails, install an OpenCV contrib build compatible with the image rather than mixing incompatible system and pip OpenCV packages.
- This package controls motion directly. Do not run it simultaneously with another controller publishing conflicting velocity commands.

## Deliverables still needed for submission

The assignment asks for the ROS 2 package/repository, README, an architecture explanation, and demonstration videos in simulation and on the real ROSbot. The videos must be recorded from your actual working setup; they cannot be generated from the source files alone.
