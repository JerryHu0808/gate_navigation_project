#!/usr/bin/env python3
from math import sin, cos
import rclpy
from rclpy.node import Node
from vision_msgs.msg import BoundingBoxArray
from geometry_msgs.msg import Twist
import tf2_ros
from tf_transformations import euler_from_quaternion
from mavros_msgs.srv import SetMode


class GateNavigation(Node):
    def __init__(self):
        super().__init__('gate_navigation')

        # Service client: switch mode
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.guided_set = False
        self.create_timer(1.0, self.set_guided_mode)

        # Subscribe to bounding boxes
        self.subscription = self.create_subscription(
            BoundingBoxArray,
            '/main_camera/detection/bounding_boxes',
            self.bounding_box_callback,
            10
        )

        # Publish velocity commands
        self.cmd_vel_pub = self.create_publisher(
            Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 10
        )

        # TF Buffer + Listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # State machine
        self.state = "SEARCH"   # SEARCH, ALIGN_APPROACH, ALIGNED, PASS_GATE
        self.passed_gate = False
        self.gate_close = False
        self.missing_frames = 0

        # Parameters
        self.center_threshold = 0.05 # Centering tolerance (normalized)
        self.size_threshold = 0.5 # Threshold for determining gate proximity
        # self.missing_threshold = 1000
        self.search_timeout = 2.0
        # self.last_seen_time = self.get_clock().now()
        self.approach_offset = -2.0  # Distance to point in front of gate

        # PASS_GATE behavior: forward movement duration (seconds)
        self.pass_duration = 5.0
        self.pass_start_time = None

        # Control frequency
        self.timer = self.create_timer(0.1, self.control_loop)

        # Bounding box marker
        self.seeing_gate = False
        self.last_box = None

        # PI control parameters
        self.kp_x = 0.3 # Only used in ALIGN phase
        self.ki_x = 0.02 # Only used in ALIGN phase
        self.kp_y = 0.05
        self.ki_y = 0.01
        self.kp_z = 0.2
        self.ki_z = 0.05
        self.int_limit = 5.0   # Integral limit

        # Integral terms
        self.integral_x = 0.0
        self.integral_y = 0.0
        self.integral_z = 0.0

    def set_guided_mode(self):
        if self.guided_set:
            return  # Execute only once

        if not self.set_mode_client.service_is_ready():
            self.get_logger().warn("Waiting for /mavros/set_mode service...")
            return

        req = SetMode.Request()
        req.custom_mode = "GUIDED"
        self.future = self.set_mode_client.call_async(req)
        self.future.add_done_callback(self.guided_mode_response)
        self.guided_set = True
    
    def guided_mode_response(self, future):
        try:
            response = future.result()
            if response and response.mode_sent:
                self.get_logger().info("Successfully set mode to GUIDED")
            else:
                self.get_logger().error("Failed to set mode to GUIDED (mode not accepted)")
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")

    def bounding_box_callback(self, msg: BoundingBoxArray):
        gate_found = False
        if msg.bounding_boxes:
            for box in msg.bounding_boxes:
                if box.label_name == "gate" and box.conf > 0.5:
                    gate_found = True
                    self.last_box = box
                    self.last_seen_time = self.get_clock().now()
                    break
        self.seeing_gate = gate_found

    def control_loop(self):
        twist = Twist()
        now = self.get_clock().now()

        # -------- STATE MACHINE --------
        if self.state == "SEARCH":
            if self.seeing_gate:
                self.get_logger().info("Gate detected → ALIGN_APPROACH")
                self.state = "ALIGN_APPROACH"
            else:
                twist.angular.z = 0.3
                self.get_logger().info("Searching for gate...")

        elif self.state == "ALIGN_APPROACH":
            # if not self.seeing_gate:
            #     self.state = "SEARCH"
            #     return
            try:
                # TF between gate and AUV
                gate_trans = self.tf_buffer.lookup_transform(
                    "map", "gate/base_link", rclpy.time.Time()
                )
                gx, gy, gz = (gate_trans.transform.translation.x,
                              gate_trans.transform.translation.y,
                              gate_trans.transform.translation.z)
                qg = gate_trans.transform.rotation
                _, _, yaw = euler_from_quaternion([qg.x, qg.y, qg.z, qg.w])

                auv_trans = self.tf_buffer.lookup_transform(
                    "map", "auv/base_link", rclpy.time.Time()
                )
                ax, ay, az = (auv_trans.transform.translation.x,
                              auv_trans.transform.translation.y,
                              auv_trans.transform.translation.z)
                qg_auv = auv_trans.transform.rotation
                _, _, yaw_auv = euler_from_quaternion([qg_auv.x, qg_auv.y, qg_auv.z, qg_auv.w])

                # Calculate two candidate points: front and back of gate
                forward_x = gx + abs(self.approach_offset) * cos(yaw)
                forward_y = gy + abs(self.approach_offset) * sin(yaw)
                backward_x = gx - abs(self.approach_offset) * cos(yaw)
                backward_y = gy - abs(self.approach_offset) * sin(yaw)

                # Choose the point closer to the robot
                dist_forward = (forward_x - ax) ** 2 + (forward_y - ay) ** 2
                dist_backward = (backward_x - ax) ** 2 + (backward_y - ay) ** 2
                if dist_forward < dist_backward:
                    target_x, target_y = forward_x, forward_y
                else:
                    target_x, target_y = backward_x, backward_y
                target_z = gz

                dx = target_x - ax
                dy = target_y - ay
                dz = target_z - az

                # Calculate relative position
                # Rotate to AUV reference frame
                rel_x = dx * cos(-yaw_auv) - dy * sin(-yaw_auv)
                rel_y = dx * sin(-yaw_auv) + dy * cos(-yaw_auv)
                rel_z = dz

                # PI Controller
                # Depth control (z)
                if abs(rel_z) > 0.2:
                    self.integral_z += rel_z
                    self.integral_z = max(min(self.integral_z, self.int_limit), -self.int_limit)
                    twist.linear.z = self.kp_z * rel_z + self.ki_z * self.integral_z
                    self.get_logger().info(f"Adjusting depth to approach point...rel_z={rel_z:.2f}")
                
                # PD Controller (forward movement in x direction)
                now = self.get_clock().now()
                current_time = now.nanoseconds * 1e-9
                dt = current_time - getattr(self, "last_time_x", current_time)
                prev_error = getattr(self, "prev_rel_x", 0.0)

                if rel_x > 0.1 and dt > 0.0:
                    Kp_x = 0.4
                    Kd_x = 0.2
                    derivative = (rel_x - prev_error) / dt
                    twist.linear.x = Kp_x * rel_x + Kd_x * derivative
                    twist.linear.x = max(min(twist.linear.x, 0.3), -0.3)  # Speed limit
                    self.get_logger().info(f"Moving closer to approach point... rel_x={rel_x:.2f}")

                self.prev_rel_x = rel_x
                self.last_time_x = current_time
                
                yaw_error = yaw - yaw_auv
                # Normalize error to [-pi, pi]
                while yaw_error > 3.14159:
                    yaw_error -= 2 * 3.14159
                while yaw_error < -3.14159:
                    yaw_error += 2 * 3.14159

                if abs(yaw_error) > 0.1:
                    twist.angular.z = 0.5 * yaw_error
                    self.get_logger().info(f"Rotating to face gate... yaw_error={yaw_error:.2f} rad")
                
                # All errors are sufficiently small
                if abs(rel_z) <= 0.2 and abs(yaw_error) < 0.1 and rel_x <= 0.1:
                    self.get_logger().info("Aligned")
                    self.state = "ALIGNED"

            except Exception as e:
                self.get_logger().warn(f"TF lookup failed: {e}")

        elif self.state == "ALIGNED":
            self.integral_x = 0.0
            if self.last_box:
                dx = self.last_box.x - 0.5
                self.integral_x += dx
                self.integral_x = max(min(self.integral_x, self.int_limit), -self.int_limit)
                if abs(dx) > 0.05:
                    twist.angular.z = -(self.kp_x * dx + self.ki_x * self.integral_x)
                    self.get_logger().info(f"Aligning with gate center, dx={dx:.2f}")
                else:
                    self.get_logger().info("Gate centered → PASS_GATE")
                    self.state = "PASS_GATE"
                    self.pass_start_time = self.get_clock().now()

        elif self.state == "PASS_GATE":
            # Move forward for specified time
            if self.pass_start_time is None:
                self.pass_start_time = self.get_clock().now()
            elapsed = (now - self.pass_start_time).nanoseconds * 1e-9
            if elapsed < self.pass_duration:
                twist.linear.x = 0.6
                self.get_logger().info(f"Passing gate... {elapsed:.2f}/{self.pass_duration:.1f}s")
            else:
                twist = Twist()  # Stop
                self.passed_gate = True
                self.get_logger().info("Passed through the gate!")

        # -------- END STATE MACHINE --------
        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = GateNavigation()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()