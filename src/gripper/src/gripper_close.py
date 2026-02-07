#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand

class GripperCloser(Node):
    def __init__(self):
        super().__init__('gripper_action_controller')
        self._action_client = ActionClient(
            self,
            GripperCommand,
            '/gripper_controller/gripper_cmd'
        )

    def close_gripper(self):
        
        if not self._action_client.wait_for_server(timeout_sec=3.0):
            return False
        
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = -0.2  # Closed position
        goal_msg.command.max_effort = 50.0
        
        self._action_client.send_goal_async(goal_msg)
        return True

def main():
    rclpy.init()
    closer = GripperCloser()
    closer.close_gripper()
    rclpy.spin_once(closer, timeout_sec=2.0)
    closer.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()