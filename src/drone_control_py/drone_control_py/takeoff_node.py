import rclpy
from rclpy.node import Node
from ardupilot_msgs.srv import ModeSwitch, ArmMotors, Takeoff

class SimpleTakeoffNode(Node):
    def __init__(self):
        super().__init__('simple_takeoff_node')
        
        # Tell the node to use the Gazebo simulation clock, not the computer's wall clock
        # Required for ArduPilot SITL to accept commands
        self.set_parameters([rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        
        self.get_logger().info("Initializing Simple Takeoff Node...")
        
        # Create Service Clients for Change Mode, Arming, and Takeoff
        self.mode_client = self.create_client(ModeSwitch, '/ap/mode_switch')
        self.arm_client = self.create_client(ArmMotors, '/ap/arm_motors')
        self.takeoff_client = self.create_client(Takeoff, '/ap/experimental/takeoff')

        # Wait for the services to be available
        while not self.mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /ap/mode_switch service...')
        
        while not self.arm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /ap/arm_motors service...')
            
        while not self.takeoff_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /ap/experimental/takeoff service...')

        self.get_logger().info("Services found! Ready to take off.")
        
        # 1. Change Mode to GUIDED (Mode 4 for Copter)
        self.set_mode(4) 
        
        # 2. Arm the Motors
        self.arm_motors(True)

        # 3. Takeoff to Target Altitude (e.g., 20.0 meters)
        self.takeoff(20.0)

    def set_mode(self, mode_num):
        req = ModeSwitch.Request()
        req.mode = mode_num
        self.get_logger().info(f"Setting mode to {mode_num} (GUIDED)...")

        future = self.mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is not None:
            self.get_logger().info(f"Mode set result: {future.result()}")
        else:
            self.get_logger().error("Mode switch service call failed / timed out")

    def arm_motors(self, arm_state):
        req = ArmMotors.Request()
        req.arm = arm_state
        future = self.arm_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is not None and future.result().result:
            self.get_logger().info("Arming succeeded")
        else:
            self.get_logger().error("Arming failed")

    def takeoff(self, alt):
        req = Takeoff.Request()
        req.alt = alt
        future = self.takeoff_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result() is not None:
            self.get_logger().info(f"Takeoff result: {future.result()}")
        else:
            self.get_logger().error("Takeoff call timed out")


def main(args=None):
    rclpy.init(args=args)
    takeoff_node = SimpleTakeoffNode()
    
    try:
        rclpy.spin(takeoff_node)
    except KeyboardInterrupt:
        pass
    finally:
        takeoff_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
