# Advanced Drone Simulation with ROS 2 & Gazebo: A Beginner's Roadmap

This guide will take you from a complete beginner to building complex, autonomous drone behaviors using your `ardupilot_gz` workspace. Since you are new to ROS and drones, we will start with the fundamentals and slowly build up to advanced computer vision and navigation.

---

## Phase 1: The Core Fundamentals (Do NOT Skip!)

Before writing drone code, you **must** understand how ROS 2 and ArduPilot talk to each other.

### Step 1: Learn ROS 2 Basics
You need to understand what Nodes, Topics, Messages, and Parameters are.
1. Go through the official [ROS 2 Humble Beginner Tutorials](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools.html).
2. Play with `turtlesim` until you understand how to use `ros2 topic list` and `ros2 topic echo`.

### Step 2: Understand the Simulation Architecture
Your drone simulation has three main pieces working together:
1.  **Gazebo (Harmonic):** This is the physics engine and 3D world. It simulates gravity, wind, and collisions.
2.  **ArduPilot (SITL):** Software In The Loop. This is the exact same "brain" (autopilot firmware) that flies real-life drones, but running on your PC. It reads simulated sensor data from Gazebo and outputs motor commands back to Gazebo.
3.  **ROS 2:** Your custom code runs here. ROS 2 talks to ArduPilot, sending it high-level commands ("Go to X, Y, Z coordinates") or reading telemetry data ("What is my current battery?").

### Step 3: Launching the Drone Manually
1.  Open a terminal and run the launch command we saved earlier:
    ```bash
    cd ~/ros2_drone_ws
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    export GZ_VERSION=harmonic
    export LIBGL_ALWAYS_SOFTWARE=1
    ros2 launch ardupilot_gz_bringup iris_runway.launch.py rviz:=true use_gz_tf:=true
    ```
2.  Open **another** terminal and see what ROS 2 topics are available:
    ```bash
    source /opt/ros/humble/setup.bash
    source ~/ros2_drone_ws/install/setup.bash
    ros2 topic list
    ```
    *Look for topics related to the drone's position (odometry).*

---

## Phase 2: Programmatic Control (Writing Your First Drone Script)

Now, let's write code to make the drone fly itself without a human pilot.

### Step 1: Set Up Your ROS 2 Package
I see you already have empty packages named `drone_control_cpp` and `drone_control_py` in your `src/` folder. We will use Python since it is much easier for beginners.

1.  Navigate to your Python package:
    ```bash
    cd ~/ros2_drone_ws/src/drone_control_py/drone_control_py
    ```
2.  Create a new Python file named `takeoff_node.py`.

### Step 2: The "Takeoff to 5 Meters" Script
Your very first script should just make the drone arm its motors and take off to a specific altitude.

To do this, you need to learn about **MAVROS** or the **DDS Bridge** (which connects ROS 2 to ArduPilot).
1.  **Read about the Services:** You will need to call ROS 2 Services to Change Mode (to "GUIDED") and Arm the drone.
2.  **Publish a Setpoint:** Write a loop in Python that publishes a `PoseStamped` message (a 3D coordinate) telling the drone to go to Z = 5.0 meters.

*Goal: Run `ros2 run drone_control_py takeoff_node` and watch the drone take off in Gazebo without touching the keyboard.*

### Step 3: Flying a Square Pattern (Waypoint Navigation)
Once taking off works perfectly, expand your script.
1.  After reaching 5m, publish a new coordinate: `(X: 5, Y: 0, Z: 5)`.
2.  Wait for the drone to arrive.
3.  Publish the next corner: `(X: 5, Y: 5, Z: 5)`.
4.  And so on, until it returns home and lands.

---

## Phase 3: Giving the Drone "Eyes" (Computer Vision)

Flying to blind GPS coordinates is boring. Let's make the drone react to what it sees!

### Step 1: Adding a Camera to Your Drone
You need to modify the Gazebo 3D model (the SDF file) to attach a downward-facing camera.
1.  Locate the `iris.sdf` or `iris.xacro` file in your workspace.
2.  Add a `sensor` tag of type `camera`.
3.  Launch Gazebo and verify that the camera is publishing images to a ROS 2 topic (e.g., `/camera/image_raw`). You can view this live stream in RViz!

### Step 2: Precision Landing on a Marker
We want the drone to land exactly on a specific target pad.
1.  Spawn an object representing a landing pad (like an ArUco marker or a brightly colored circle) on the ground in Gazebo.
2.  Write a new Python node that subscribes to `/camera/image_raw`.
3.  Use **OpenCV** (a computer vision library) inside your node to detect the target pad in the image.
4.  Calculate the error: Is the pad to the left or right of the center of the camera frame?
5.  Send velocity commands to the drone (using `Twist` messages) to move left/right/forward/backward until the target is perfectly centered.
6.  Slowly command the drone to lower its altitude while keeping the target centered until it touches the ground.

---

## Phase 4: The "Complex Stuff" (Obstacle Avoidance & SLAM)

This is a master's level robotics topic. Proceed here once Phase 3 is flawless.

### Step 1: The Maze Challenge
Your workspace already has a world designed for this!
1.  Launch the maze world:
    ```bash
    ros2 launch ardupilot_gz_bringup iris_maze.launch.py rviz:=true use_gz_tf:=true
    ```
2.  This drone is equipped with a 2D LiDAR scanner. The LiDAR spins and measures the distance to walls around the drone, publishing data to the `/scan` topic.

### Step 2: Reactive Obstacle Avoidance
1.  Write a script that commands the drone to fly straight forward at 2 meters altitude.
2.  In the same script, subscribe to the `/scan` topic.
3.  If the LiDAR detects a wall less than 1.5 meters ahead, command the drone to stop immediately, rotate 90 degrees left, and resume flying forward.
4.  *Goal: Your drone should be able to blindly bounce its way through the maze without touching the walls.*

### Step 3: SLAM (Mapping the Maze)
Instead of just bouncing blindly, let's make the drone intelligent.
1.  Use the ROS 2 **Nav2** stack and the `slam_toolbox` package.
2.  Feed the LiDAR data into the SLAM algorithm. As the drone flies around, it will generate a 2D occupancy grid map (a floorplan) of the maze in real-time.
3.  Once the map is generated, use Nav2 to compute the shortest safe path from the start of the maze to the end, and have the drone navigate it automatically.

---

### Your Next Action Item
Save this file, read through the Phase 1 instructions again, and commit to mastering the `ros2 run` and `ros2 topic` commands before writing your first Python script. Good luck!
