Autonomous ArUco Treasure Hunt (ROS 2 Jazzy)
----------------------------------------------------------------------------------
Team Members
----------------------------------------------------------------------------------

  * Amri Abdelouafi — 7708121

  * Mohamed Ahmed Mohamed Tawakol — 7952397

-Course: Experimental Robotics Laboratory (erl1)
-Program: M.Sc. in Robotics Engineering
-University: University of Genoa (UniGe)

ROS Distribution: ROS 2 Jazzy
Platforms: Gazebo Simulation & Physical Husarion ROSbot 3

----------------------------------------------------------------------------------
Project Overview:
----------------------------------------------------------------------------------

  An autonomous mobile robot navigation and visual-servoing system implemented in ROS 2 Jazzy, using rclpy, OpenCV, and cv_bridge.

  The robot explores an environment containing four ArUco markers, detects markers from the DICT_ARUCO_ORIGINAL dictionary (IDs 1 through 4), and approaches them using Image-Based Visual Servoing (IBVS).

  After reaching a marker, the robot executes the corresponding navigation instruction using closed-loop odometry-based rotation. The mission continues until the robot reaches Marker 4, which represents the final treasure location.

----------------------------------------------------------------------------------
The system provides:
----------------------------------------------------------------------------------

-Real-time ArUco marker detection.
-Marker selection based on apparent pixel size.
-Image-based horizontal alignment.
-Distance control based on apparent marker size.
-Odometry-based closed-loop rotation.
-Annotated camera images published on /marker_image.
-Mission status messages published on /treasure_hunt/status.


Demonstration Videos

----------------------------------------------------------------------------------
Gazebo Simulation
----------------------------------------------------------------------------------



 https://github.com/user-attachments/assets/1ab3df09-9f87-42d4-8ce0-e34db408984e


----------------------------------------------------------------------------------
Physical Husarion ROSbot 3
----------------------------------------------------------------------------------

https://github.com/user-attachments/assets/ffdce26a-7b45-43e8-9ff0-a73852f31619

----------------------------------------------------------------------------------
System Architecture
----------------------------------------------------------------------------------

The TreasureHuntNode (treasure_hunt_node.py) is organized into four main functional modules:


----------------------------------------------------------------------------------
1. ArUco Perception & Camera Processing
----------------------------------------------------------------------------------

  The perception module receives camera images and camera intrinsic parameters through ROS 2 subscriptions.

Subscribes to the camera image topic (image_topic).
Subscribes to camera intrinsic parameters (camera_info_topic).
Converts ROS Image messages into OpenCV frames using cv_bridge.
Converts RGB/BGR images into grayscale for marker detection.
Detects markers using OpenCV's DICT_ARUCO_ORIGINAL dictionary.
Extracts the ID and four corner coordinates of each detected marker.

For every detected marker, the system calculates:

°The horizontal pixel coordinate of its center, $u$.
°The vertical pixel coordinate of its center, $v$.
°Its average apparent side length, $s$, in pixels.

The average side length is calculated from the four detected edges:

$$s = \frac{1}{4}\sum_{i=1}^{4} l_i$$

where $l_i$ represents the pixel length of each marker edge.

The camera focal length $f_x$ is obtained from the CameraInfo message. It is used to scale the target marker size when the corresponding parameter is enabled:

$$s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}$$

This allows the target apparent marker size to be adjusted according to the camera focal length.

Detected markers can be annotated with green outlines and their corresponding IDs. The resulting image is published on:

    /marker_image

----------------------------------------------------------------------------------
2. Image-Based Visual Servoing (IBVS)
----------------------------------------------------------------------------------

  The robot uses the detected marker position and apparent size to control its linear and angular velocities.

The system selects the largest visible, unvisited marker among IDs 1, 2, 3, and 4. A larger apparent marker is generally closer to the camera.

Two errors are calculated:

a-Horizontal centering error:

   $$e_u = u - u_c$$

where:

  $u$ is the detected marker center.
  $u_c$ is the image center.

b-Marker size error:

   $$e_s = s_d - s$$

where:

$s_d$ is the desired apparent marker size.
$s$ is the current apparent marker size.

The proportional control laws are:

Linear velocity:

   $$v = k_v \cdot e_s$$

Angular velocity:

   $$\omega = -k_\omega \cdot e_u$$

The controller applies velocity limits to prevent excessive robot motion.

The visual-servoing process consists of two stages:

ALIGN: The robot rotates to bring the marker toward the horizontal center of the camera image.
APPROACH: The robot moves forward while continuously correcting its heading until the marker reaches the target apparent size.

The robot stops when the marker is sufficiently close to the desired size.

----------------------------------------------------------------------------------
3 Closed-Loop Odometry Rotation
----------------------------------------------------------------------------------

After reaching a marker, the robot uses odometry to execute the required rotation.

The node subscribes to the odometry topic (odom_topic) and extracts the robot's current yaw angle from its orientation quaternion:

   $$\psi = \operatorname{atan2}\left(2(wz+xy),\ 1-2(y^2+z^2)\right)$$

The desired heading is calculated by adding the required rotation to the current yaw:

   $$\psi_{\mathrm{target}} = \psi + \Delta\psi$$


The angular error is normalized to the interval $[-\pi, \pi]$:
   
   $$e_\psi = \operatorname{atan2}\left(\sin(\psi_{\mathrm{target}}-\psi),\ \cos(\psi_{\mathrm{target}}-\psi)\right)$$

The controller calculates the angular velocity proportionally:

   
   $$\omega = k_{\mathrm{yaw}} \cdot e_\psi$$


The angular velocity is limited by the configured maximum angular speed.


A timer executes the control loop at 20 Hz. The robot continues rotating until:

  
   $$|e_\psi| \leq \psi_{\mathrm{tolerance}}$$


Once the heading error is within the allowed tolerance, the robot stops and returns to the marker-search state.


----------------------------------------------------------------------------------
4 Treasure Hunt State Machine
----------------------------------------------------------------------------------

The mission is controlled by a finite state machine (FSM).

The implementation uses the following states:

State	Description
SEARCH	Searches for a valid, unvisited ArUco marker.
ALIGN	Aligns the selected marker with the camera image center.
APPROACH	Moves toward the marker using its apparent pixel size.
WAIT_ODOM	Waits for odometry data before calculating a rotation target.
TURN	Executes a closed-loop rotation using odometry.
DONE	Stops the robot after reaching Marker 4.

Marker Navigation Rules

When the robot reaches a marker, its ID determines the next action:

Marker ID	Navigation Instruction	Rotation
       
    1-Turn right −90°
    2	Rotate 180 degrees	180°
    3	Turn left	+90°
    4	Treasure found — stop	0°

The IDs of completed markers are stored in the used_ids set. This prevents the robot from selecting markers it has already reached.

The mission terminates when Marker 4 is reached.

Sim-to-Real Considerations

The project is designed to operate in both Gazebo simulation and on the physical Husarion ROSbot 3.

Moving from simulation to a physical robot requires attention to differences in camera calibration, sensor topics, motor response, and communication.

The following points are important when adapting the controller to the physical platform.

----------------------------------------------------------------------------------
1 Camera Intrinsics and Target Scaling
----------------------------------------------------------------------------------

Different cameras may have different focal lengths.

The controller reads the horizontal focal length $f_x$ from the CameraInfo topic and can scale the desired marker pixel size accordingly.

This is controlled by:

    scale_target_with_focal_length: true

The target size is calculated as:

   $$s_d = s_{d,\mathrm{sim}} \cdot \frac{f_x}{f_{\mathrm{sim}}}$$

This helps maintain a more consistent stopping distance when using cameras with different focal lengths.

----------------------------------------------------------------------------------
2 Motor Response and Velocity Limits
----------------------------------------------------------------------------------

The physical ROSbot may respond differently from the simulated robot because of motor characteristics, wheel-ground friction, and mechanical constraints.

The controller therefore exposes configurable parameters for:

Linear approach speed.
Forward search speed.
Maximum angular velocity.
Linear and angular control gains.

These parameters should be tuned for the physical platform to avoid stalling, overshooting, or unstable movement.

----------------------------------------------------------------------------------
3 Camera Image and Marker Detection
----------------------------------------------------------------------------------

Camera resolution, lighting conditions, image noise, and marker visibility can affect detection accuracy.

The controller uses configurable pixel tolerances:

pixel_tolerance: 18.0
marker_size_tolerance_px: 10.0

These values determine when the marker is considered sufficiently centered and when the robot is considered close enough to it.

----------------------------------------------------------------------------------
4 ROS 2 Topics and Communication
----------------------------------------------------------------------------------

The controller uses configurable topic names for camera images, camera information, odometry, and velocity commands.

The topic names must match the topics provided by the simulation or physical ROSbot.

The default configuration used by the controller is:

    Data	Default Topic
    Camera Image	/camera/image_raw
    Camera Information	/camera/camera_info
    Odometry	/odom
    Velocity Commands	/cmd_vel
    Annotated Image	/marker_image
    Mission Status	/treasure_hunt/status

For the physical robot, these names may need to be changed to match its actual ROS 2 topic configuration.

Main Controller Parameters

The controller exposes parameters that can be adjusted without modifying the source code.

Parameter	Default Value	Purpose
marker_size_m	0.20 m	Physical ArUco marker size
target_marker_side_px	166 px	Desired apparent marker size
sim_reference_fx_px	320 px	Reference camera focal length
scale_target_with_focal_length	true	Enables focal-length target scaling
linear_speed	0.10 m/s	Maximum approach speed
search_speed	0.08 m/s	Forward search speed
max_angular_speed	0.45 rad/s	Maximum angular velocity
angular_gain	0.0025	Visual angular control gain
linear_gain	0.0015	Visual linear control gain
pixel_tolerance	18 px	Horizontal alignment tolerance
marker_size_tolerance_px	10 px	Marker size stopping tolerance
yaw_tolerance_rad	0.04 rad	Rotation completion tolerance
turn_timeout_sec	12 s	Maximum rotation duration
forward_search_when_lost	true	Allows slow forward movement during search
annotate_all_detections	true	Draws outlines and IDs on detected markers

----------------------------------------------------------------------------------
How to Run
----------------------------------------------------------------------------------

1. Clone the Repository

       bash
       cd ~/ros2_ws/src
       git clone <YOUR_GITHUB_REPOSITORY_URL>

Make sure the ROS 2 package is located inside the workspace source directory.

2. Build the Package

       bash
       cd ~/ros2_ws
       source /opt/ros/jazzy/setup.bash
       colcon build --symlink-install
       source install/setup.bash

3. Run in Gazebo Simulation

First, launch the Gazebo assignment environment.

Make sure the Gazebo model path is configured:

    export GZ_SIM_RESOURCE_PATH="$HOME/ros2_ws/src/erl1/models:$HOME/ros2_ws/src/erl1"

Launch the assignment world:

    ros2 launch erl1 spawn_assignment.launch.py

In a second terminal, source the workspace:

    cd ~/ros2_ws
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash

Run the ArUco Treasure Hunt controller:

    ros2 run erl1_aruco_treasure_hunt treasure_hunt --ros-args \
       -p image_topic:=/camera/image \
       -p camera_info_topic:=/camera/camera_info

Note: The launch configuration used in this project bridges the Gazebo camera image to 

    /camera/image. 

Therefore, the image topic is overridden from the controller's default 

    /camera/image_raw.

4. Launch the Application on the Physical Husarion ROSbot 3

   Before running the application, make sure your laptop is connected to the laboratory Wi-Fi network and that the ROS 2 environment is configured to communicate with rosbot_3.
   

Set the appropriate ROS domain and prepare the workspace by executing the following commands:

    export ROS_DOMAIN_ID=13
    unset ROS_LOCALHOST_ONLY
    cd ~/Desktop/erl1
    source install/setup.bash

Once the environment is ready, start the treasure-hunting application using:

    ros2 run erl1 treasure_hunt.py

5. Display the Detected Markers

    To monitor the marker detection results, open another terminal window. If you are working with the physical ROSbot, ensure that the ROS domain is set to 13.

Launch the ROS 2 image viewer with the following command to display the annotated camera feed:

    
    ros2 run rqt_image_view rqt_image_view /marker_image


This allows you to observe the camera output with the detected markers and their corresponding annotations in real time.

----------------------------------------------------------------------------------
 Repository Structure
----------------------------------------------------------------------------------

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
            ├── launch/
            │   └── treasure_hunt.launch.py
            ├── erl1_aruco_treasure_hunt/
            │   └── treasure_hunt_node.py
            ├── package.xml
            ├── setup.cfg
            └── setup.py

