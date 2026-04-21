# Technical Implementation Report: Autonomous Golf Ball Fetcher

## 1. Workspace and Package Structure
The project is implemented as an ament_cmake ROS 2 package titled golf_collector. The directory structure follows standard ROS 2 conventions:
- /launch: Contains Python-based launch files for orchestrating simulation and nodes.
- /urdf: Houses the XML-based robot description files.
- /worlds: Contains the procedurally generated SDF world files.
- /scripts: Contains Python executables for control logic and world generation.
- /package.xml & /CMakeLists.txt: Define dependencies and build instructions.

## 2. Robot Specification (robot.urdf)
The robot is a differential drive platform represented in URDF (Unified Robot Description Format).
- Kinematics: Two active continuous joints (left_wheel_joint, right_wheel_joint) and one passive caster ball.
- Drive Plugin: Implements the gz::sim::systems::DiffDrive system plugin. It accepts geometry_msgs/msg/Twist on the cmd_vel topic and outputs odometry to the /model/golf_bot/odometry topic.
- Perception Hardware:
    - Camera: 640x480 resolution, 1.047 rad FOV, publishing at 30Hz to /camera/image_raw.
    - LIDAR: 360 samples over a 6.28 rad (360-degree) sweep, publishing to /scan.
    - Contact Sensor: A "contact" type sensor defined on the bumper link, publishing collision data to /bumper_contact.

## 3. World Generation Engine (generate_world.py)
A procedural generation script is used to create diverse testing environments in SDF (Simulation Description Format) version 1.8.
- Model Instantiation: Spawns ball_0 through ball_14 using a sphere geometry with a radius of 0.08m.
- Randomized Distribution: Uses the Python random library to generate (x, y) coordinates within a -9.0 to 9.0 meter range, with a keep-out zone of 2.0 meters around the origin to prevent spawning on the robot.
- Plugin Integration: Automatically injects essential Gazebo systems: Physics, UserCommands, SceneBroadcaster, and Sensors.

## 4. Simulation Infrastructure (sim.launch.py)
The launch system uses the launch_ros API to manage the lifecycle of multiple components:
- Gazebo Sim: Starts the simulator with the generated SDF world.
- Robot State Publisher: Parses the URDF and publishes the /robot_description and TF transforms.
- Parameter Bridge (ros_gz_bridge): A critical low-level component that translates between Gazebo's Protobuf-based messages and ROS 2's IDL messages.
    - /cmd_vel: [gz.msgs.Twist -> geometry_msgs/msg/Twist]
    - /scan: [gz.msgs.LaserScan -> sensor_msgs/msg/LaserScan]
    - /camera/image_raw: [gz.msgs.Image -> sensor_msgs/msg/Image]
    - /bumper_contact: [gz.msgs.Contacts -> ros_gz_interfaces/msg/Contacts]
    - /model/golf_bot/odometry: [gz.msgs.Odometry -> nav_msgs/msg/Odometry]

## 5. Control and Collection Logic (golf_hunter.py)
The GolfHunter class is a subclass of rclpy.node.Node implementing the high-level autonomy.

### A. Perception Pipeline
- Vision: The image_callback uses CvBridge to convert the sensor_msgs/msg/Image into an OpenCV BGR matrix. It performs:
    1. HSV Conversion: Moving the color space to Hue-Saturation-Value.
    2. Range Masking: Isolating pixels within the orange spectrum (H: 5-30).
    3. Contour Extraction: Identifying the largest continuous blob and calculating its Centroid (Moments) and Area.
- LIDAR: The scan_callback processes the LaserScan message. It isolates the indices [160:200] (center front) and checks for any ranges below 0.4m to set the obstacle_ahead boolean flag.

### B. Collision-Driven Identification
The bumper_callback processes ros_gz_interfaces/msg/Contacts. If a contact is detected, the script iterates through the collision entities. It identifies strings containing "ball" and parses the model name by splitting the character string (e.g., ball_10::link::collision). This provides a deterministic identification of the target model regardless of camera precision.

### C. State Machine and Navigation
The node operates in a non-blocking loop via the image_callback:
1. Target Pursuit: If a ball is visible (target_visible == True) and somewhat centered (ball_center_error < 100px), the node enters a pursuit mode, bypassing the LIDAR's obstacle avoidance to ensure the robot can reach the ball.
2. Obstacle Avoidance: If no ball is targeted and an obstacle is within 0.4m, the robot enters an Evading State, executing a reverse-and-turn maneuver.
3. Waypoint Navigation: If no targets or obstacles are present, the robot uses a Proportional controller to track a sequence of (x, y) waypoints in a lawnmower pattern.

### D. Asynchronous Collection (teleport_worker)
Collection is handled in a separate Python thread (threading.Thread) to prevent the main ROS executor from blocking.
1. Identification: If the bumper provided a name, it is used. Otherwise, the worker performs a proximity search by calling gz model -m {ball_name} -p via subprocess.getoutput and parsing the Pose [x y z] output using regular expressions (re.search).
2. Removal Service: On identification, the worker calls the Gazebo service /world/golf_world/remove of type gz.msgs.Entity.
3. Verification: The worker checks the return string for "true" before incrementing the score and updating the internal list of active_balls.

## 6. Build and Operation
The package is built using colcon build --symlink-install. The symlink installation is critical for Python-based ROS 2 nodes as it allows modifications in the scripts/ directory to take effect without requiring a re-build of the workspace. Operation requires sourcing the install/setup.bash to correctly populate the AMENT_PREFIX_PATH and PYTHONPATH.
