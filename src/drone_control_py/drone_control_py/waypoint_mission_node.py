"""
Autonomous Waypoint Mission Planner Node
=========================================
This node flies a drone through a sequence of GPS waypoints automatically.

HOW IT WORKS:
    1. Reads waypoints from a YAML config file
    2. Changes the drone to GUIDED mode (so we can control it)
    3. Arms the motors (safety switch)
    4. Takes off to the configured altitude
    5. Flies to each waypoint in sequence
    6. Lands when all waypoints are reached

KEY CONCEPTS:
    - State Machine:  The drone can only be in ONE state at a time (IDLE, ARMING, etc.)
                      A timer checks the current state every second and decides what to do.
    - Publisher:      We PUBLISH position commands to tell the drone WHERE to fly.
    - Subscriber:     We SUBSCRIBE to topics to READ the drone's current position.
    - Service Client: We CALL services for one-time actions (arm, takeoff, mode change).

VISUALIZATION:
    - Publishes waypoint markers visible in RViz
    - Publishes the drone's flight path as a trail in RViz
"""

import math
import yaml
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

# ── ArduPilot custom messages ──────────────────────────────────────────
from ardupilot_msgs.srv import ModeSwitch, ArmMotors, Takeoff
from ardupilot_msgs.msg import GlobalPosition, Status

# ── Standard ROS 2 messages ───────────────────────────────────────────
from geographic_msgs.msg import GeoPoseStamped
from geometry_msgs.msg import PoseStamped, Point

# ── Visualization messages (for RViz) ─────────────────────────────────
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA


# ======================================================================
# State Machine States
# ======================================================================
class MissionState:
    IDLE = "IDLE"                         # Starting up, waiting
    WAITING_FOR_READY = "WAIT_READY"      # Waiting for ArduPilot EKF to initialize
    SET_MODE = "SET_MODE"                 # Switching to GUIDED mode
    ARMING = "ARMING"                     # Arming the motors
    TAKING_OFF = "TAKING_OFF"             # Taking off to target altitude
    WAITING_FOR_ALTITUDE = "WAIT_ALT"     # Waiting to reach takeoff altitude
    FLYING_TO_WAYPOINT = "FLYING_TO_WP"   # Flying toward current waypoint
    LANDING = "LANDING"                   # Landing the drone
    DONE = "DONE"                         # Mission complete!


# ======================================================================
# GPS Distance Calculator (Haversine Formula)
# ======================================================================
def haversine_distance(lat1, lon1, lat2, lon2):
    """
    Calculate the distance between two GPS points in meters.

    WHY THIS WORKS:
    The Earth is a sphere (approximately). The Haversine formula calculates
    the shortest path between two points on a sphere's surface.

    This is how we know if the drone has "arrived" at a waypoint.
    """
    R = 6371000  # Earth's radius in meters

    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = (math.sin(delta_phi / 2) ** 2 +
         math.cos(phi1) * math.cos(phi2) *
         math.sin(delta_lambda / 2) ** 2)
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    return R * c


def gps_to_local_xy(lat, lon, ref_lat, ref_lon):
    """
    Convert GPS coordinates to local X, Y (meters) relative to a reference point.
    This is used to place waypoint markers in RViz, which uses local coordinates.

    Think of it like converting from a world map (GPS) to a local grid paper where
    the drone's takeoff point is the origin (0, 0).
    """
    R = 6371000
    x = R * math.radians(lon - ref_lon) * math.cos(math.radians(ref_lat))
    y = R * math.radians(lat - ref_lat)
    return x, y


# ======================================================================
# Main Mission Node
# ======================================================================
class WaypointMissionNode(Node):
    """
    The brain of our mission. This ROS 2 node:
    - Reads waypoints from a config file
    - Controls the drone through services (arm, takeoff, mode)
    - Tracks the drone's position through subscriptions
    - Sends position commands through a publisher
    - Publishes visualization markers for RViz
    - Uses a timer-based state machine to orchestrate everything
    """

    def __init__(self):
        super().__init__('waypoint_mission_node')

        # ── Simulation Time ────────────────────────────────────────
        self.set_parameters([
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)
        ])

        self.get_logger().info("=" * 60)
        self.get_logger().info("  WAYPOINT MISSION PLANNER — Starting Up")
        self.get_logger().info("=" * 60)

        # ── Load Waypoints from YAML ───────────────────────────────
        self.load_waypoints()

        # ── State Machine Variables ────────────────────────────────
        self.state = MissionState.IDLE
        self.current_wp_index = 0

        # Track whether async service calls are in progress
        # This prevents sending duplicate requests while waiting
        self.service_call_in_progress = False

        # ── Drone Status Tracking ──────────────────────────────────
        # ArduPilot needs time to initialize its EKF (navigation filter)
        # before it allows arming. We monitor /ap/status to know when ready.
        self.drone_armed = False
        self.drone_mode = 0
        self.drone_flying = False
        self.status_received = False
        self.arm_retry_count = 0

        # ── Drone Position Tracking ────────────────────────────────
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_alt = 0.0
        self.position_received = False

        # Reference point for local coordinate conversion (set from first GPS)
        self.ref_lat = None
        self.ref_lon = None

        # Local position (for altitude check)
        self.current_local_z = 0.0

        # ══════════════════════════════════════════════════════════
        # CREATE SERVICE CLIENTS
        # ══════════════════════════════════════════════════════════
        self.mode_client = self.create_client(ModeSwitch, '/ap/mode_switch')
        self.arm_client = self.create_client(ArmMotors, '/ap/arm_motors')
        self.takeoff_client = self.create_client(Takeoff, '/ap/experimental/takeoff')

        # ══════════════════════════════════════════════════════════
        # CREATE SUBSCRIBERS
        # ══════════════════════════════════════════════════════════
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Status QoS — must match ArduPilot's transient local + reliable
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscribe to drone status (armed, mode, flying)
        self.status_sub = self.create_subscription(
            Status, '/ap/status',
            self.status_callback, status_qos
        )

        self.geopose_sub = self.create_subscription(
            GeoPoseStamped, '/ap/geopose/filtered',
            self.geopose_callback, sensor_qos
        )

        self.pose_sub = self.create_subscription(
            PoseStamped, '/ap/pose/filtered',
            self.local_pose_callback, sensor_qos
        )

        # ══════════════════════════════════════════════════════════
        # CREATE PUBLISHERS
        # ══════════════════════════════════════════════════════════

        # Position commands to make the drone fly
        self.position_pub = self.create_publisher(
            GlobalPosition, '/ap/cmd_gps_pose', sensor_qos
        )

        # ── Visualization Publishers (for RViz) ───────────────────
        # MarkerArray — shows waypoints as colored spheres in RViz
        self.marker_pub = self.create_publisher(
            MarkerArray, '/waypoint_markers', 10
        )

        # Path — shows the drone's flight trail in RViz
        self.path_pub = self.create_publisher(
            Path, '/drone_path', 10
        )

        # Store the path history
        self.flight_path = Path()
        self.flight_path.header.frame_id = 'map'

        # ══════════════════════════════════════════════════════════
        # WAIT FOR SERVICES
        # ══════════════════════════════════════════════════════════
        self.get_logger().info("Waiting for ArduPilot services...")

        for client, name in [
            (self.mode_client, '/ap/mode_switch'),
            (self.arm_client, '/ap/arm_motors'),
            (self.takeoff_client, '/ap/experimental/takeoff'),
        ]:
            while not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'  Waiting for {name}...')

        self.get_logger().info("✅ All services available!")

        # ══════════════════════════════════════════════════════════
        # CREATE TIMERS
        # ══════════════════════════════════════════════════════════

        # State machine timer — runs every 1 second
        self.timer = self.create_timer(1.0, self.state_machine_tick)

        # Visualization timer — updates markers every 2 seconds
        self.viz_timer = self.create_timer(2.0, self.publish_visualization)

        self.get_logger().info("🚀 Mission node ready. State machine starting...")
        self.get_logger().info("⏳ Waiting for ArduPilot to be ready (EKF init)...")
        self.state = MissionState.WAITING_FOR_READY

    # ==================================================================
    # WAYPOINT LOADING
    # ==================================================================
    def load_waypoints(self):
        """Load waypoints from the YAML config file."""
        try:
            from ament_index_python.packages import get_package_share_directory
            config_dir = get_package_share_directory('drone_control_py')
            config_path = os.path.join(config_dir, 'config', 'waypoints.yaml')
        except Exception:
            config_path = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                'config', 'waypoints.yaml'
            )

        self.get_logger().info(f"📂 Loading waypoints from: {config_path}")

        with open(config_path, 'r') as f:
            config = yaml.safe_load(f)

        mission = config['mission']
        self.takeoff_altitude = mission['takeoff_altitude']
        self.wp_threshold = mission['waypoint_reach_threshold']
        self.waypoints = mission['waypoints']

        self.get_logger().info(f"📋 Loaded {len(self.waypoints)} waypoints:")
        for i, wp in enumerate(self.waypoints):
            self.get_logger().info(
                f"   WP{i+1}: {wp['name']} "
                f"(lat={wp['latitude']}, lon={wp['longitude']}, alt={wp['altitude']}m)"
            )

    # ==================================================================
    # SUBSCRIBER CALLBACKS
    # ==================================================================
    def status_callback(self, msg):
        """
        Called when we receive drone status.
        This tells us if the drone is armed, what mode it's in, and if it's flying.
        """
        self.drone_armed = msg.armed
        self.drone_mode = msg.mode
        self.drone_flying = msg.flying
        self.status_received = True

    def geopose_callback(self, msg):
        """Called when we receive GPS position data."""
        self.current_lat = msg.pose.position.latitude
        self.current_lon = msg.pose.position.longitude
        self.current_alt = msg.pose.position.altitude

        # Set reference point from first GPS reading (for local coordinate conversion)
        if self.ref_lat is None:
            self.ref_lat = self.current_lat
            self.ref_lon = self.current_lon
            self.get_logger().info(
                f"📍 Reference position set: lat={self.ref_lat}, lon={self.ref_lon}"
            )

        self.position_received = True

    def local_pose_callback(self, msg):
        """Called when we receive local position data."""
        self.current_local_z = msg.pose.position.z

        # Add current position to flight path trail (for RViz visualization)
        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = 'map'
        pose.pose = msg.pose
        self.flight_path.poses.append(pose)

        # Keep only the last 500 points to avoid memory issues
        if len(self.flight_path.poses) > 500:
            self.flight_path.poses = self.flight_path.poses[-500:]

    # ==================================================================
    # THE STATE MACHINE
    # ==================================================================
    # IMPORTANT DESIGN DECISION:
    #
    # In our first version, we used spin_until_future_complete() inside the
    # timer callback. This DEADLOCKED because:
    #   - rclpy.spin() is already running (processing our timer)
    #   - spin_until_future_complete() tries to spin AGAIN
    #   - Two spins can't run at the same time → deadlock / timeout!
    #
    # FIX: We now use ASYNC callbacks. When we call a service:
    #   1. Send the request (non-blocking)
    #   2. Set service_call_in_progress = True
    #   3. The timer sees this flag and WAITS (doesn't send again)
    #   4. When the response arrives, a callback handles it and advances the state
    #
    # This is the proper ROS 2 pattern for service calls inside callbacks.

    def state_machine_tick(self):
        """Main state machine loop. Called every second by the timer."""

        # If we're waiting for a service response, don't do anything
        if self.service_call_in_progress:
            return

        if self.state == MissionState.WAITING_FOR_READY:
            # Wait for the status topic to confirm ArduPilot is alive
            # and GPS/EKF have had time to initialize
            if self.status_received and self.position_received:
                self.get_logger().info("✅ ArduPilot is ready! Starting mission...")
                self.state = MissionState.SET_MODE
            else:
                waiting_for = []
                if not self.status_received:
                    waiting_for.append("status")
                if not self.position_received:
                    waiting_for.append("GPS")
                self.get_logger().info(
                    f"⏳ Waiting for ArduPilot: {', '.join(waiting_for)}..."
                )

        elif self.state == MissionState.SET_MODE:
            self.get_logger().info("📡 State: SET_MODE → Setting GUIDED mode...")
            self.call_set_mode_async(4)  # 4 = GUIDED

        elif self.state == MissionState.ARMING:
            self.arm_retry_count += 1
            self.get_logger().info(
                f"🔑 State: ARMING → Arming motors (attempt {self.arm_retry_count})..."
            )
            self.call_arm_async(True)

        elif self.state == MissionState.TAKING_OFF:
            self.get_logger().info(
                f"🛫 State: TAKING_OFF → Takeoff to {self.takeoff_altitude}m..."
            )
            self.call_takeoff_async(self.takeoff_altitude)

        elif self.state == MissionState.WAITING_FOR_ALTITUDE:
            target = self.takeoff_altitude * 0.90  # 90% is close enough
            self.get_logger().info(
                f"⏳ State: WAIT_ALT → Height: {self.current_local_z:.1f}m "
                f"/ Target: {target:.1f}m"
            )
            if self.current_local_z >= target:
                self.get_logger().info("✅ Reached takeoff altitude!")
                self.current_wp_index = 0
                self.state = MissionState.FLYING_TO_WAYPOINT

        elif self.state == MissionState.FLYING_TO_WAYPOINT:
            if self.current_wp_index >= len(self.waypoints):
                self.get_logger().info("🏁 All waypoints reached! Landing...")
                self.state = MissionState.LANDING
                return

            wp = self.waypoints[self.current_wp_index]

            # Send position command
            self.publish_position_target(
                wp['latitude'], wp['longitude'], wp['altitude']
            )

            # Check arrival
            if self.position_received:
                distance = haversine_distance(
                    self.current_lat, self.current_lon,
                    wp['latitude'], wp['longitude']
                )
                self.get_logger().info(
                    f"✈️  State: FLYING_TO_WP → {wp['name']} | "
                    f"Distance: {distance:.1f}m | "
                    f"Threshold: {self.wp_threshold}m"
                )

                if distance < self.wp_threshold:
                    self.get_logger().info(
                        f"🎯 ARRIVED at {wp['name']}! "
                        f"({self.current_wp_index + 1}/{len(self.waypoints)})"
                    )
                    self.current_wp_index += 1

        elif self.state == MissionState.LANDING:
            self.get_logger().info("🛬 State: LANDING → Switching to LAND mode...")
            self.call_set_mode_async(9)  # 9 = LAND

        elif self.state == MissionState.DONE:
            self.get_logger().info("🏆 MISSION COMPLETE! Drone is landing.")
            self.timer.cancel()

    # ==================================================================
    # ASYNC SERVICE CALLS (Non-blocking!)
    # ==================================================================
    # These use the ASYNC pattern:
    #   1. Send request → returns immediately (non-blocking)
    #   2. Set a flag so the state machine waits
    #   3. When response arrives, a callback handles it

    def call_set_mode_async(self, mode_num):
        """
        Async call to change flight mode.
        Common modes: 4=GUIDED, 6=RTL, 9=LAND
        """
        self.service_call_in_progress = True
        req = ModeSwitch.Request()
        req.mode = mode_num
        future = self.mode_client.call_async(req)
        future.add_done_callback(self.on_mode_switch_done)

    def on_mode_switch_done(self, future):
        """Callback when mode switch completes."""
        self.service_call_in_progress = False
        try:
            result = future.result()
            if result is not None and result.status:
                self.get_logger().info(f"   ✅ Mode switch success! Mode: {result.curr_mode}")
                if self.state == MissionState.SET_MODE:
                    self.state = MissionState.ARMING
                elif self.state == MissionState.LANDING:
                    self.state = MissionState.DONE
            else:
                self.get_logger().error("   ❌ Mode switch failed! Will retry...")
        except Exception as e:
            self.get_logger().error(f"   ❌ Mode switch error: {e}")

    def call_arm_async(self, arm):
        """Async call to arm/disarm motors."""
        self.service_call_in_progress = True
        req = ArmMotors.Request()
        req.arm = arm
        future = self.arm_client.call_async(req)
        future.add_done_callback(self.on_arm_done)

    def on_arm_done(self, future):
        """Callback when arming completes."""
        self.service_call_in_progress = False
        try:
            result = future.result()
            if result is not None and result.result:
                self.get_logger().info("   ✅ Arming succeeded!")
                self.state = MissionState.TAKING_OFF
            else:
                self.get_logger().error("   ❌ Arming failed! Will retry...")
        except Exception as e:
            self.get_logger().error(f"   ❌ Arming error: {e}")

    def call_takeoff_async(self, altitude):
        """Async call to take off."""
        self.service_call_in_progress = True
        req = Takeoff.Request()
        req.alt = altitude
        future = self.takeoff_client.call_async(req)
        future.add_done_callback(self.on_takeoff_done)

    def on_takeoff_done(self, future):
        """Callback when takeoff completes."""
        self.service_call_in_progress = False
        try:
            result = future.result()
            if result is not None and result.status:
                self.get_logger().info(f"   ✅ Takeoff command accepted!")
                self.state = MissionState.WAITING_FOR_ALTITUDE
            else:
                self.get_logger().error("   ❌ Takeoff failed! Will retry...")
        except Exception as e:
            self.get_logger().error(f"   ❌ Takeoff error: {e}")

    # ==================================================================
    # POSITION COMMAND PUBLISHER
    # ==================================================================
    def publish_position_target(self, lat, lon, alt):
        """
        Publish a GPS position command to make the drone fly there.
        Uses GlobalPosition message with coordinate frame and type mask.
        """
        msg = GlobalPosition()
        msg.header.stamp = self.get_clock().now().to_msg()
        # CRITICAL: ArduPilot checks frame_id == "map" before processing!
        # Without this, the position command is silently ignored.
        msg.header.frame_id = "map"
        msg.coordinate_frame = GlobalPosition.FRAME_GLOBAL_REL_ALT
        msg.type_mask = (
            GlobalPosition.IGNORE_VX |
            GlobalPosition.IGNORE_VY |
            GlobalPosition.IGNORE_VZ |
            GlobalPosition.IGNORE_AFX |
            GlobalPosition.IGNORE_AFY |
            GlobalPosition.IGNORE_AFZ |
            GlobalPosition.IGNORE_YAW |
            GlobalPosition.IGNORE_YAW_RATE
        )
        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = float(alt)
        self.position_pub.publish(msg)

    # ==================================================================
    # RVIZ VISUALIZATION
    # ==================================================================
    # This section publishes visual markers so you can SEE the mission
    # in RViz. These are NOT commands — just visual helpers!

    def publish_visualization(self):
        """
        Publish waypoint markers and flight path for RViz.
        Called every 2 seconds by the visualization timer.
        """
        if self.ref_lat is None:
            return  # No GPS yet, can't convert coordinates

        # ── Publish Waypoint Markers ───────────────────────────────
        marker_array = MarkerArray()

        for i, wp in enumerate(self.waypoints):
            # Convert GPS to local coordinates (RViz uses meters, not GPS)
            x, y = gps_to_local_xy(
                wp['latitude'], wp['longitude'],
                self.ref_lat, self.ref_lon
            )

            # === Sphere Marker (the waypoint itself) ===
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'waypoints'        # Namespace groups markers
            marker.id = i                  # Unique ID for each marker
            marker.type = Marker.SPHERE    # Shape: sphere
            marker.action = Marker.ADD

            # Position in local coordinates
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = float(wp['altitude'])
            marker.pose.orientation.w = 1.0

            # Size (2m x 2m x 2m sphere)
            marker.scale.x = 2.0
            marker.scale.y = 2.0
            marker.scale.z = 2.0

            # Color: green if reached, yellow if current target, red if upcoming
            if i < self.current_wp_index:
                # Already visited — green
                marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.8)
            elif i == self.current_wp_index and self.state == MissionState.FLYING_TO_WAYPOINT:
                # Current target — bright yellow
                marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
            else:
                # Not yet visited — red
                marker.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.6)

            marker_array.markers.append(marker)

            # === Text Label (waypoint name) ===
            text_marker = Marker()
            text_marker.header.frame_id = 'map'
            text_marker.header.stamp = self.get_clock().now().to_msg()
            text_marker.ns = 'waypoint_labels'
            text_marker.id = i + 100  # Different ID range
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD

            text_marker.pose.position.x = x
            text_marker.pose.position.y = y
            text_marker.pose.position.z = float(wp['altitude']) + 3.0  # Above sphere
            text_marker.pose.orientation.w = 1.0

            text_marker.scale.z = 1.5  # Text height
            text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)  # White
            text_marker.text = f"WP{i+1}: {wp['name']}"

            marker_array.markers.append(text_marker)

        # === Connection lines between waypoints ===
        if len(self.waypoints) > 1:
            line_marker = Marker()
            line_marker.header.frame_id = 'map'
            line_marker.header.stamp = self.get_clock().now().to_msg()
            line_marker.ns = 'waypoint_path'
            line_marker.id = 999
            line_marker.type = Marker.LINE_STRIP
            line_marker.action = Marker.ADD
            line_marker.scale.x = 0.3  # Line width

            # Cyan color for planned path
            line_marker.color = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.7)

            for wp in self.waypoints:
                x, y = gps_to_local_xy(
                    wp['latitude'], wp['longitude'],
                    self.ref_lat, self.ref_lon
                )
                p = Point()
                p.x = x
                p.y = y
                p.z = float(wp['altitude'])
                line_marker.points.append(p)

            marker_array.markers.append(line_marker)

        self.marker_pub.publish(marker_array)

        # ── Publish Flight Path Trail ──────────────────────────────
        self.flight_path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.flight_path)


# ======================================================================
# MAIN — Entry Point
# ======================================================================
def main(args=None):
    """
    Run with: ros2 run drone_control_py waypoint_mission
    """
    rclpy.init(args=args)
    node = WaypointMissionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("🛑 Mission interrupted by user (Ctrl+C)")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
