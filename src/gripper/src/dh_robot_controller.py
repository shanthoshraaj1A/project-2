#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
import numpy as np
import time
import math
import subprocess


class LibraryRobot(Node):
    def __init__(self):
        super().__init__('library_robot')
        
        # Mobile base publisher
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Arm publishers and subscribers
        self.arm_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.joint_sub = self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)
        
        # DH Parameters for arm
        self.dh_params = np.array([
            [0.0, 0.077, 0.0, np.pi/2],
            [-math.asin(0.024/0.128), 0.0, 0.13, 0.0],
            [math.asin(0.024/0.128), 0.0, 0.124, 0.0],
            [0.0, 0.0, 0.126, 0.0],
        ])
        
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current_joints = np.zeros(4)
        self.state_received = False
        
        time.sleep(1)
        
    def joint_callback(self, msg):

        self.state_received = True
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self.current_joints[i] = self.normalize_angle(msg.position[idx])
    
    def wait_for_state(self):

        while not self.state_received:
            rclpy.spin_once(self, timeout_sec=0.1)

    
    def move_forward(self, duration, speed):
     
        twist = Twist()
        twist.linear.x = speed
        twist.angular.z = 0.0
        
        publish_rate = 10
        num_publishes = int(duration * publish_rate)
        sleep_time = 1.0 / publish_rate
        
        for i in range(num_publishes):
            self.cmd_vel_pub.publish(twist)
            time.sleep(sleep_time)
        
        self.stop_robot()
        time.sleep(0.5)
        
    def turn(self, angle, angular_speed=0.5):

        twist = Twist()
        twist.linear.x = 0.0
        
        angle_rad = math.radians(abs(angle))
        
        if angle > 0:
            twist.angular.z = angular_speed
        else:
            twist.angular.z = -angular_speed
        
        duration = angle_rad / angular_speed
        
        publish_rate = 10
        num_publishes = int(duration * publish_rate)
        sleep_time = 1.0 / publish_rate
        
        for i in range(num_publishes):
            self.cmd_vel_pub.publish(twist)
            time.sleep(sleep_time)
        
        self.stop_robot()
        time.sleep(0.5)
        
    def stop_robot(self):
      
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)
    
    def navigate_to_bookshelf(self):

        self.move_forward(duration=2.0, speed=0.3)
        self.turn(angle=90, angular_speed=0.5)
        self.move_forward(duration=4.0, speed=0.3)
        self.turn(angle=-90, angular_speed=0.5)
        self.move_forward(duration=4.5, speed=0.3)
        self.turn(angle=-92, angular_speed=0.5)
        self.move_forward(duration=0.8, speed=0.2)
    
    # ========== ARM CONTROL METHODS ==========
    
    def dh_matrix(self, theta, d, a, alpha):

        ct = np.cos(theta)
        st = np.sin(theta)
        ca = np.cos(alpha)
        sa = np.sin(alpha)
        
        return np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0,   sa,     ca,    d],
            [0,   0,      0,     1]
        ])
    
    def forward_kinematics(self, joints):

        T = np.eye(4)
        for i in range(4):
            theta = joints[i] + self.dh_params[i, 0]
            d = self.dh_params[i, 1]
            a = self.dh_params[i, 2]
            alpha = self.dh_params[i, 3]
            T = T @ self.dh_matrix(theta, d, a, alpha)
        
        return T[0:3, 3], T
    
    def jacobian(self, joints):
       
        J = np.zeros((3, 4))
        
        T = np.eye(4)
        T_list = [T.copy()]
        
        for i in range(4):
            theta = joints[i] + self.dh_params[i, 0]
            d = self.dh_params[i, 1]
            a = self.dh_params[i, 2]
            alpha = self.dh_params[i, 3]
            T = T @ self.dh_matrix(theta, d, a, alpha)
            T_list.append(T.copy())
        
        p_end = T_list[-1][0:3, 3]
        
        for i in range(4):
            z_axis = T_list[i][0:3, 2]
            p_joint = T_list[i][0:3, 3]
            J[:, i] = np.cross(z_axis, p_end - p_joint)
        
        return J, T_list
    
    def normalize_angle(self, angle):
        #stop angles from going past 360 degrees
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    def inverse_kinematics(self, target_xyz, max_iter=100):

        joints = self.current_joints.copy()
        target = np.array(target_xyz)
        
        for iteration in range(max_iter):
            current_pos, _ = self.forward_kinematics(joints)
            error = target - current_pos
            error_magnitude = np.linalg.norm(error)
            
            if error_magnitude < 0.001:
                return joints
            
            J, _ = self.jacobian(joints)
            J_pinv = np.linalg.pinv(J)
            delta_joints = 0.3 * J_pinv @ error
            
            new_joints = joints + delta_joints
            new_joints = np.array([self.normalize_angle(j) for j in new_joints])
            
            joints = new_joints
        
        return joints
    
    def move_joints(self, joint_angles, duration=5.0):
        
        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        
        point = JointTrajectoryPoint()
        point.positions = joint_angles.tolist()
        point.velocities = [0.0] * 4
        point.time_from_start = Duration(sec=int(duration))
        
        msg.points = [point]
        self.arm_pub.publish(msg)
        
        return True
    
    def set_joint4_angle(self, angle_degrees, duration=3.0):
        
        angle_radians = np.deg2rad(angle_degrees)
        angle_radians = self.normalize_angle(angle_radians)
        
        new_joints = self.current_joints.copy()
        new_joints[3] = angle_radians
        
        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        
        point = JointTrajectoryPoint()
        point.positions = new_joints.tolist()
        point.velocities = [0.0] * 4
        point.time_from_start = Duration(sec=int(duration))
        
        msg.points = [point]
        self.arm_pub.publish(msg)
        
        self.current_joints = new_joints
        return True
    
    def move_to(self, x, y, z, duration=5.0):
        
        joints = self.inverse_kinematics([x, y, z])
        success = self.move_joints(joints, duration)
        if success:
            self.current_joints = joints
        return success
    
    def pick_object(self):
       
       #may have to change the files below to the path on your computer
       
        self.wait_for_state()
        time.sleep(2)
        
        subprocess.run(['python3', '/home/emma/library_robot2/src/gripper/src/gripper_open.py'])
        
        self.move_to(x=0.4, y=0.0, z=0.1, duration=10.0)
        time.sleep(11)
        
        self.set_joint4_angle(-15, duration=3.0)
        time.sleep(4)
        
        subprocess.run(['python3', '/home/emma/library_robot2/src/gripper/src/gripper_close.py'])
        time.sleep(2)
    
 
    
    def execute_mission(self):
   
      #Navigate to bookshelf
        self.navigate_to_bookshelf()
        time.sleep(2)
        
        # Pick object
        self.pick_object()


def main():
    rclpy.init()
    robot = LibraryRobot()
    
    try:
        robot.execute_mission()
        time.sleep(2)
        
    except KeyboardInterrupt:
        pass
    finally:
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()