# cd /home/mit-1685/ws/src/offboard-waypoints
# python there_and_back_position.py 0 0 0 1 1 0 --ros-args --remap __ns:=/TA
# python there_and_back_position.py 1 0 1 3 0 1 --ros-args --remap __ns:=/TA

import os 
import sys 
import rclpy 
from rclpy.node import Node 
from geometry_msgs.msg import PoseStamped 
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy 
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from rclpy.time import Time
import argparse

import numpy as np

# Publish command destination
# geometry_msgs/msg/PoseStamped
MAVROS_SETPOINT_TOPIC = 'mavros/setpoint_position/local'

# Subscribe current pose
# geometry_msgs/msg/PoseStamped
MAVROS_POSE_TOPIC = 'mavros/local_position/pose'

# QoS Policies
QOS_BEST_EFFORT = QoSProfile(depth=1)
QOS_BEST_EFFORT.durability = DurabilityPolicy.VOLATILE
QOS_BEST_EFFORT.reliability = ReliabilityPolicy.BEST_EFFORT

QOS_RELIABLE = QoSProfile(depth=1)
QOS_RELIABLE.durability = DurabilityPolicy.VOLATILE
QOS_RELIABLE.reliability = ReliabilityPolicy.RELIABLE

def QR(x):
    return np.round(x,2)

class ThereAndBackAgain(Node):
    def __init__(self,xi,yi,zi,xf,yf,zf):
        super().__init__('there_and_back_again')

        # initialize
        self.begin = np.array([xi,yi,zi])
        self.end = np.array([xf,yf,zf])
    
        # create pub/sub 
        self.setpoint_pub = self.create_publisher(PoseStamped, MAVROS_SETPOINT_TOPIC, QOS_RELIABLE)
        self.state_sub = self.create_subscription(PoseStamped, MAVROS_POSE_TOPIC, self.state_cb, QOS_BEST_EFFORT)

        # mode = 0 -> waiting to confirm init position
        # mode = 1 -> traveling to end
        # mode = -1 -> travel to begin
        self.mode = 0

        # last variables
        self.last_state = None
        self.last_pos = None

        # create timer
        self.timer = self.create_timer(0.1, self.timer_cb)

    def state_cb(self, msg: PoseStamped):
        self.last_state = msg
        pos = msg.pose.position
        x = pos.x
        y = pos.y
        z = pos.z
        self.last_pos = np.array([x,y,z])

    def display(self, s):
        self.get_logger().info(s)
        #print(s)
    
    def mode_set(self,mode):
        self.display(f'Changing mode :: mode = {self.mode} -> mode = {mode}')
        self.mode = mode

    def make_pose_goal_msg(self,x,y,z):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = 0.
        msg.pose.orientation.y = 0.
        msg.pose.orientation.z = 0.
        msg.pose.orientation.w = 1.
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def mode_verify(self):
        pos = self.last_pos
        if pos is None:
            self.display('Waiting for first position...')
            return
        
        goal = self.begin
        if self.reached_goal(goal):
            self.display('Verified begin position')
            self.mode_set(1)
        else:
            self.display(f'Cannot switch modes until at begin {QR(tuple(pos))} -> {QR(tuple(goal))}')

    def mode_exe(self,goal,mode_from,mode_to):
        assert self.mode == mode_from
        if self.reached_goal(goal):
            self.mode_set(mode_to)
        else:
            msg = self.make_pose_goal_msg(*goal)
            self.setpoint_pub.publish(msg)

    def mode_toend(self):
        goal = self.end
        self.mode_exe(goal,1,-1)

    def mode_tobegin(self):
        goal = self.begin
        self.mode_exe(goal,-1,1)

    def timer_cb(self):
        if self.mode == 0:
            self.mode_verify()
            return
        elif self.mode == 1:
            self.mode_toend()            
            return
        elif self.mode == -1:
            self.mode_tobegin()
            return
        else:
            assert False
                
    def reached_goal(self, goal, tol=0.2):
        dist = np.linalg.norm(self.last_pos - goal)
        self.display(f'Distance to Goal :: {QR(dist)} \t From {QR(self.last_pos)} \t To {QR(goal)}')
        return dist <= tol
        
def main(args=None):
    non_ros_args = rclpy.utilities.remove_ros_args(sys.argv)

    parser = argparse.ArgumentParser()
    parser.add_argument('xi', type=float)
    parser.add_argument('yi', type=float)
    parser.add_argument('zi', type=float)
    parser.add_argument('xf', type=float)
    parser.add_argument('yf', type=float)
    parser.add_argument('zf', type=float)

    args = parser.parse_args(non_ros_args[1:])

    rclpy.init(args=sys.argv)
    node = ThereAndBackAgain(args.xi, args.yi, args.zi, args.xf, args.yf, args.zf)
    rclpy.spin(node)

    node.destroy_node(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main(sys.argv)