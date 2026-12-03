"""ROS 2 bridge for HW5 coverage, including pose, planned path, and JSONL logs."""

import math
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32MultiArray
from tf2_msgs.msg import TFMessage

from robot_control.hw4.control import PERIOD, STOP, valid_estimate
from robot_control.hw5.control import CoverageCore, DEFAULTS
from robot_control.hw5.course import read_survey
from robot_control.report_log import ReportLog
from robot_control.version import __version__

MAP_FRAME = 'hw5_map'


class CoverageNode(Node):
    def __init__(self):
        super().__init__('hw5_coverage')
        data, course = read_survey(self.declare_parameter('course', '').value)
        drive = self.declare_parameter('drive', False).value
        settings = {key: self.declare_parameter(key, value).value for key, value in DEFAULTS.items()}
        self.started = time.monotonic()
        self.log = ReportLog(settings['log_directory'], self.get_logger(), prefix='hw5_coverage')
        self.record('config', software_version=__version__, schema_version=1, drive=drive,
                    survey=data, settings=settings, lanes_m=course.lanes)
        self.core = CoverageCore(course, drive, settings, self.started, self.record)
        self.commands = self.create_publisher(Float32MultiArray, 'motor_commands', 1) if drive else None
        self.pose = self.create_publisher(PoseWithCovarianceStamped, 'hw5/pose', 10)
        self.path = self.create_publisher(Path, 'hw5/path',
                                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_path(course.path)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        self.create_timer(PERIOD, self.tick)
        self.get_logger().info(f'HW5 v{__version__} | {len(self.core.lanes)} lanes | drive={drive}')

    def record(self, event, **fields):
        if event == 'fault':
            fields['pose'] = [v if math.isfinite(v) else None for v in fields['pose']]
        self.log.write(dict(event=event, elapsed_s=time.monotonic() - self.started, **fields))
        if event == 'fault':
            self.get_logger().error(fields['reason'])
        elif event == 'complete':
            self.get_logger().info(fields['reason'])

    def publish_path(self, points):
        message = Path()
        message.header.frame_id = MAP_FRAME
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.orientation.w = x, y, 1.
            message.poses.append(pose)
        self.path.publish(message)

    def publish_pose(self):
        if not valid_estimate(self.core.localizer):
            return
        x, y, heading = self.core.pose
        covariance = self.core.localizer.P
        message = PoseWithCovarianceStamped()
        message.header.frame_id = MAP_FRAME
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        quaternion = message.pose.pose.orientation
        quaternion.z, quaternion.w = math.sin(heading / 2), math.cos(heading / 2)
        for i, row in enumerate((0, 1, 5)):
            for j, col in enumerate((0, 1, 5)):
                message.pose.covariance[row * 6 + col] = float(covariance[i, j])
        for axis in (2, 3, 4):
            message.pose.covariance[axis * 6 + axis] = 1e6
        self.pose.publish(message)

    def on_tf(self, message):
        now = time.monotonic()
        stamp = self.get_clock().now().nanoseconds * 1e-9
        try:
            for transform in message.transforms:
                self.core.observe_tf(transform, now, stamp)
        except Exception as error:
            self.fail(now, 'Observation', error)

    def tick(self):
        now = time.monotonic()
        try:
            ready = self.commands is not None and self.commands.get_subscription_count() > 0
            wheels = self.core.step(now, ready, self.count_publishers('motor_commands'))
            if self.commands is not None:
                self.commands.publish(Float32MultiArray(data=list(wheels)))
            self.publish_pose()
        except Exception as error:
            self.fail(now, 'Control timer', error)

    def publish_stop(self):
        if self.commands is not None and rclpy.ok():
            self.commands.publish(Float32MultiArray(data=list(STOP)))

    def fail(self, now, callback, error):
        self.publish_stop()
        self.core.fault(now, f'{callback} failed: {error}')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = CoverageNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.publish_stop()
            node.core.mark_incomplete(time.monotonic())
            node.log.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
