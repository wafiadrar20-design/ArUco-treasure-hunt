Autonomous ArUco Treasure Hunt (ROS 2 Jazzy)

An autonomous navigation and visual-servoing system implemented using ROS 2 Jazzy, OpenCV, and Python.

⸻

1. Team Members

* Amri Abdelouafi — 7708121
* Mohamed Ahmed Mohamed Tawakol — 7952397

Course: Experimental Robotics Laboratory (erl1)
Program: M.Sc. in Robotics Engineering
University: University of Genoa (UniGe)

ROS Distribution: ROS 2 Jazzy
Platforms: Gazebo Simulation and Physical Husarion ROSbot 3

⸻

2. Project Overview

This project implements an autonomous mobile robot navigation and visual-servoing system using ROS 2 Jazzy, rclpy, OpenCV, and cv_bridge.

The robot autonomously explores an environment containing four ArUco markers. It detects markers from the DICT_ARUCO_ORIGINAL dictionary (IDs 1–4) and approaches them using Image-Based Visual Servoing (IBVS).

After reaching a marker, the robot executes its corresponding navigation instruction using closed-loop, odometry-based rotation.

The mission continues until the robot reaches Marker 4, which represents the final treasure location.

2.1. Main Features

The system provides:

* Real-time ArUco marker detection.
* Marker selection based on apparent pixel size.
* Image-based horizontal alignment.
* Distance control based on apparent marker size.
* Odometry-based closed-loop rotation.
* Annotated camera images published on /marker_image.
* Mission status messages published on /treasure_hunt/status.

⸻

3. Demonstration Videos

3.1. Gazebo Simulation

The following video demonstrates the autonomous treasure-hunting mission in the Gazebo simulation environment.

https://github.com/user-attachments/assets/1ab3df09-9f87-42d4-8ce0-e34db408984e

3.2. Physical Husarion ROSbot 3

The following video demonstrates the implementation running on the physical Husarion ROSbot 3.

https://github.com/user-attachments/assets/ffdce26a-7b45-43e8-9ff0-a73852f31619

⸻

4. System Architecture

The main controller, implemented in treasure_hunt_node.py through the TreasureHuntNode class, is organized into four functional modules:

1. ArUco Perception and Camera Processing.
2. Image-Based Visual Servoing (IBVS).
3. Closed-Loop Odometry Rotation.
4. Treasure Hunt State Machine.

4.1. ArUco Perception and Camera Processing

The perception module receives camera images and camera intrinsic parameters through ROS 2 subscriptions.

Its main operations include:

* Subscribing to the camera image topic (image_topic).
* Subscribing to camera intrinsic parameters (camera_info_topic).
* Converting ROS Image messages into OpenCV frames using cv_bridge.
* Converting RGB/BGR images into grayscale for marker detection.
* Detecting markers using OpenCV’s DICT_ARUCO_ORIGINAL dictionary.
* Extracting the marker ID and its four corner coordinates.

For every detected marker, the system calculates:

* The horizontal pixel coordinate of its center, (u).
* The vertical pixel coordinate of its center, (v).
* Its average apparent side length, (s), measured in pixels.

The average apparent side length is calculated from the four detected edges:

[
s = \frac{1}{4}\sum_{i=1}^{4} l_i
]

where (l_i) represents the pixel length of each marker edge.

Camera Focal Length and Target Scaling

The horizontal camera focal length, (f_x), is obtained from the ROS 2 CameraInfo message.

It is used to scale the target marker size when focal-length scaling is enabled:

[
s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}
]

where:

* (s_d) is the adjusted desired marker size.
* (s_{d,\mathrm{sim}}) is the reference target marker size.
* (f_x) is the actual camera focal length.
* (f_{\mathrm{sim}}) is the reference simulation focal length.

This allows the target apparent marker size to be adjusted according to the camera focal length.

Detected markers can be annotated with green outlines and their corresponding IDs.

The resulting annotated image is published on:

/marker_image

4.2. Image-Based Visual Servoing (IBVS)

The robot uses the detected marker position and apparent size to control its linear and angular velocities.

The system selects the largest visible, unvisited marker among IDs 1, 2, 3, and 4. A larger apparent marker generally indicates that the marker is closer to the camera.

4.2.1. Visual Error Calculation

Two errors are calculated.

A. Horizontal centering error

[
e_u = u - u_c
]

where:

* (u) is the detected marker center.
* (u_c) is the horizontal center of the camera image.

B. Marker size error

[
e_s = s_d - s
]

where:

* (s_d) is the desired apparent marker size.
* (s) is the current apparent marker size.

4.2.2. Proportional Control Laws

The controller calculates the robot velocities using proportional control.

Linear velocity:

[
v = k_v \cdot e_s
]

Angular velocity:

[
\omega = -k_\omega \cdot e_u
]

where:

* (k_v) is the linear control gain.
* (k_\omega) is the angular control gain.

Velocity limits are applied to prevent excessive robot motion.

4.2.3. Visual Servoing Stages

The visual-servoing process consists of two stages:

ALIGN

The robot rotates to bring the detected marker toward the horizontal center of the camera image.

APPROACH

The robot moves forward while continuously correcting its heading until the marker reaches the desired apparent size.

The robot stops when the marker is sufficiently close to the desired size.

4.3. Closed-Loop Odometry Rotation

After reaching a marker, the robot uses odometry to execute the corresponding rotation.

The node subscribes to the odometry topic (odom_topic) and extracts the robot’s current yaw angle from its orientation quaternion:

[
\psi =
\mathrm{atan2}
\left(
2(wz+xy),
1-2(y^2+z^2)
\right)
]

where (x,y,z,w) represent the components of the orientation quaternion.

4.3.1. Desired Heading Calculation

The desired heading is calculated by adding the required rotation to the current yaw:

[
\psi_{\mathrm{target}} = \psi + \Delta\psi
]

where (\Delta\psi) represents the required rotation angle.

4.3.2. Angular Error Calculation

The angular error is normalized to the interval ([-\pi,\pi]):

[
e_\psi =
\mathrm{atan2}
\left(
\sin(\psi_{\mathrm{target}}-\psi),
\cos(\psi_{\mathrm{target}}-\psi)
\right)
]

4.3.3. Angular Velocity Control

The controller calculates the angular velocity proportionally:

[
\omega = k_{\mathrm{yaw}} \cdot e_\psi
]

The angular velocity is limited by the configured maximum angular speed.

A timer executes the control loop at 20 Hz.

The robot continues rotating until the following condition is satisfied:

[
|e_\psi| \leq \psi_{\mathrm{tolerance}}
]

Once the heading error is within the allowed tolerance, the robot stops rotating and returns to the marker-search state.

4.4. Treasure Hunt State Machine

The mission is controlled by a Finite State Machine (FSM).

The implementation uses the following states:

State	Description
SEARCH	Searches for a valid, unvisited ArUco marker.
ALIGN	Aligns the selected marker with the camera image center.
APPROACH	Moves toward the marker using its apparent pixel size.
WAIT_ODOM	Waits for odometry data before calculating a rotation target.
TURN	Executes a closed-loop rotation using odometry.
DONE	Stops the robot after reaching Marker 4.

4.4.1. Marker Navigation Rules

When the robot reaches a marker, its ID determines the next navigation action.

Marker ID	Navigation Instruction	Rotation
1	Turn right	-90°
2	Rotate 180 degrees	180°
3	Turn left	+90°
4	Treasure found — stop	0°

The IDs of completed markers are stored in the used_ids set. This prevents the robot from selecting markers it has already reached.

The mission terminates when Marker 4 is reached.

⸻

5. Sim-to-Real Considerations

The project is designed to operate in both Gazebo simulation and on the physical Husarion ROSbot 3.

Moving from simulation to a physical robot requires attention to differences in camera calibration, sensor topics, motor response, and communication.

The following considerations are important when adapting the controller to the physical platform.

5.1. Camera Intrinsics and Target Scaling

Different cameras may have different focal lengths.

The controller reads the horizontal focal length (f_x) from the CameraInfo topic and can scale the desired marker pixel size accordingly.

This functionality is controlled by the following parameter:

scale_target_with_focal_length: true

The target size is calculated as:

[
s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}
]

This helps maintain a more consistent stopping distance when using cameras with different focal lengths, assuming the marker’s physical dimensions and camera geometry are correctly calibrated.

5.2. Motor Response and Velocity Limits

The physical ROSbot may respond differently from the simulated robot because of motor characteristics, wheel-ground friction, and mechanical constraints.

The controller therefore exposes configurable parameters for:

* Linear approach speed.
* Forward search speed.
* Maximum angular velocity.
* Linear and angular control gains.

These parameters should be tuned for the physical platform to avoid stalling, overshooting, or unstable movement.

5.3. Camera Image and Marker Detection

Camera resolution, lighting conditions, image noise, and marker visibility can affect detection accuracy.

The controller uses configurable pixel tolerances:

pixel_tolerance: 18.0
marker_size_tolerance_px: 10.0

These values determine when the marker is considered sufficiently centered and when the robot is considered close enough to it.

5.4. ROS 2 Topics and Communication

The controller uses configurable topic names for camera images, camera information, odometry, and velocity commands.

The topic names must match those provided by the simulation or physical ROSbot.

The default configuration used by the controller is:

Data	Default Topic
Camera Image	/camera/image_raw
Camera Information	/camera/camera_info
Odometry	/odom
Velocity Commands	/cmd_vel
Annotated Image	/marker_image
Mission Status	/treasure_hunt/status

For the physical robot, these names may need to be changed to match its actual ROS 2 topic configuration.

⸻

6. Main Controller Parameters

The controller exposes configurable parameters that can be adjusted without modifying the source code.

Parameter	Default Value	Purpose
marker_size_m	0.20 m	Physical ArUco marker size.
target_marker_side_px	166 px	Desired apparent marker size.
sim_reference_fx_px	320 px	Reference camera focal length.
scale_target_with_focal_length	true	Enables focal-length target scaling.
linear_speed	0.10 m/s	Maximum approach speed.
search_speed	0.08 m/s	Forward search speed.
max_angular_speed	0.45 rad/s	Maximum angular velocity.
angular_gain	0.0025	Visual angular control gain.
linear_gain	0.0015	Visual linear control gain.
pixel_tolerance	18 px	Horizontal alignment tolerance.
marker_size_tolerance_px	10 px	Marker size stopping tolerance.
yaw_tolerance_rad	0.04 rad	Rotation completion tolerance.
turn_timeout_sec	12 s	Maximum rotation duration.
forward_search_when_lost	true	Allows slow forward movement during search.
annotate_all_detections	true	Draws outlines and IDs on detected markers.

⸻

7. How to Run

7.1. Clone the Repository

Navigate to the ROS 2 workspace source directory:

cd ~/ros2_ws/src

Clone the repository:

git clone <YOUR_GITHUB_REPOSITORY_URL>

Make sure the ROS 2 packages are located inside the workspace source directory.

7.2. Build the Package

Navigate to the workspace root:

cd ~/ros2_ws

Source ROS 2 Jazzy:

source /opt/ros/jazzy/setup.bash

Build the workspace:

colcon build --symlink-install

Source the workspace:

source install/setup.bash

7.3. Run in Gazebo Simulation

Step 1. Launch the Gazebo assignment environment.

Make sure the Gazebo model path is configured:

export GZ_SIM_RESOURCE_PATH="$HOME/ros2_ws/src/erl1/models:$HOME/ros2_ws/src/erl1"

Launch the assignment world:

ros2 launch erl1 spawn_assignment.launch.py

Step 2. Open a second terminal.

Source the ROS 2 environment and workspace:

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

Step 3. Run the ArUco Treasure Hunt controller.

ros2 run erl1_aruco_treasure_hunt treasure_hunt --ros-args \
    -p image_topic:=/camera/image \
    -p camera_info_topic:=/camera/camera_info

Important note:

The launch configuration used in this project bridges the Gazebo camera image to:

/camera/image

Therefore, the image topic is overridden from the controller’s default:

/camera/image_raw

7.4. Launch on the Physical Husarion ROSbot 3

Before running the application, make sure that:

* Your laptop is connected to the laboratory Wi-Fi network.
* The physical ROSbot 3 is powered on and accessible.
* The ROS 2 environment is configured to communicate with rosbot_3.
* The ROS 2 domain configuration matches the robot.

Set the appropriate ROS domain:

export ROS_DOMAIN_ID=13
unset ROS_LOCALHOST_ONLY

Navigate to the project workspace:

cd ~/Desktop/erl1

Source the workspace:

source install/setup.bash

Once the environment is ready, start the treasure-hunting application:

ros2 run erl1 treasure_hunt.py

7.5. Display the Detected Markers

To monitor marker detection results, open another terminal window.

If you are working with the physical ROSbot, make sure that the ROS domain is also set to 13:

export ROS_DOMAIN_ID=13
unset ROS_LOCALHOST_ONLY

Launch the ROS 2 image viewer:

ros2 run rqt_image_view rqt_image_view /marker_image

This allows you to observe the camera output, detected markers, and their corresponding annotations in real time.

⸻

8. Repository Structure

The project is organized into the following ROS 2 workspace structure:

ros2_ws/
└── src/
    ├── erl1/
    │   ├── launch/
    │   ├── models/
    │   └── ...
    │
    └── aruco_treasure_hunt/
        └── erl1_aruco_treasure_hunt/
            ├── config/
            │   └── treasure_hunt.yaml
            │
            ├── launch/
            │   └── treasure_hunt.launch.py
            │
            ├── erl1_aruco_treasure_hunt/
            │   └── treasure_hunt_node.py
            │
            ├── package.xml
            ├── setup.cfg
            └── setup.py

⸻

9. Acknowledgements

This project was developed as part of the Experimental Robotics Laboratory (erl1) course within the M.Sc. in Robotics Engineering program at the University of Genoa (UniGe).

The implementation combines ROS 2-based autonomous navigation, ArUco marker detection, image-based visual servoing, and odometry-based motion control to demonstrate autonomous robotic navigation in both simulated and physical environments.
