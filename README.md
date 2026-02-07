# ReadMe
## Instuctions to run code 

First navagate to the the directory where the project is stored. 

**Then run the following commands:**

colcon build 

source install/local_setup.bash 

**To start Gazebo:**

ros2 launch <package name> gazebo.launch.py 

**Open new terminal:**

source install/local_setup.bash 

**To make the robot move:**

ros2 launch gripper dh_robot_controller.py

**You may have to make the following changes**

In the file dh_robot_controller.py located at {package name}/src/gripper/src

change lines 248 and 257 to where those files are stored on your computer.

For example:
/home/{commputer name}/{package name}/src/gripper/src/gripper_open.py
