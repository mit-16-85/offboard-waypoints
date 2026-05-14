#! /usr/bin/env python3
"""A script to republish motion capture data from a ROS topic to a different topic."""

import rclpy
from rclpy.node import Node
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped, PoseWithCovarianceStamped, TwistWithCovarianceStamped
import threading
from threading import Thread
from nav_msgs.msg import Odometry

class OdomRepublisher(Node):
    def __init__(self, pub_hz=100.0):
        super().__init__('odom_publisher')

        namespace = self.get_namespace()

        self._odom_sub = self.create_subscription(Odometry, 'dlio/odom_node/odom', self._livox_odom_cb, 10)

        self._last_pose_msg = None
        self._last_twist_msg = None 

        # Publish pose and twist with covariance at the specified rate in a separate thread
        self._pub_hz = pub_hz
        self._pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'mavros/vision_pose/pose_cov', 10)
        self._twist_pub = self.create_publisher(TwistWithCovarianceStamped, 'mavros/vision_speed/speed_twist_cov', 10)
        self._pub_thread = Thread(target=self._publish_loop, args=())
        self._pub_thread.daemon = True
        self._pub_thread.start()

    def _mocap_pose_cb(self, msg):
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = msg.header.stamp
        pose_msg.header.frame_id = msg.header.frame_id 
        pose_msg.pose.pose = msg.pose 
        self._last_pose_msg = pose_msg
    
    def _mocap_twist_cb(self, msg):
        twist_msg = TwistWithCovarianceStamped()
        twist_msg.header.stamp = msg.header.stamp
        twist_msg.header.frame_id = msg.header.frame_id 
        twist_msg.twist.twist = msg.twist 
        self._last_twist_msg = twist_msg

    def _livox_odom_cb(self, msg):
        # Populate pose_cov msg
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = msg.header.stamp
        pose_msg.header.frame_id = msg.header.frame_id 
        pose_msg.pose = msg.pose 
        self._last_pose_msg = pose_msg

        # Populate twist_cov msg
        twist_msg = TwistWithCovarianceStamped()
        twist_msg.header.stamp = msg.header.stamp 
        twist_msg.header.frame_id = msg.header.frame_id 
        twist_msg.twist = msg.twist 
        self._last_twist_msg = twist_msg  

    def _publish_loop(self):
        rate = self.create_rate(self._pub_hz)
        while rclpy.ok():
            if self._last_pose_msg:
                self._pose_pub.publish(self._last_pose_msg)
            if self._last_twist_msg: 
                self._twist_pub.publish(self._last_twist_msg)
            rate.sleep()

def main():
    rclpy.init()
    node = OdomRepublisher(pub_hz=100.0)
    rclpy.spin(node)

if __name__ == "__main__":
    main()
