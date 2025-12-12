#!/usr/bin/env python3
"""
Gripper Joint State Publisher

This script publishes joint states for gripper joints to maintain them in a fixed
position for proper robot visualization in RViz.

Important Notes:
- Publishes ONLY gripper joints (not arm joints) to avoid conflicts with bag file TF
- Works with both real time and sim time (handles /use_sim_time parameter)
- Waits for time to be available before publishing (important for bag file playback)
- Handles time discontinuities (ROSTimeMovedBackwardsException)

ROS Topics:
    Published:
        /joint_states (sensor_msgs/JointState): Gripper joint positions
"""

import rospy
from sensor_msgs.msg import JointState
from typing import List


def main() -> None:
    """
    Main function - initializes node and publishes gripper joint states.

    Publishes joint states for gripper joints at 10 Hz. All joints are set to
    position 0.0 (closed gripper configuration). Handles both real-time and
    simulation time scenarios.
    """
    # Initialize ROS node
    rospy.init_node('gripper_joint_publisher', anonymous=False)

    # Create publisher for joint states
    pub = rospy.Publisher('/joint_states', JointState, queue_size=10)

    # Create joint state message with ONLY gripper joints (not arm joints)
    # Note: Arm joints are published by the bag file, we only publish gripper joints
    joint_state = JointState()
    joint_state.name: List[str] = [
        'finger_joint',                # Main finger joint
        'left_inner_knuckle_joint',    # Left inner knuckle
        'left_inner_finger_joint',     # Left inner finger
        'right_outer_knuckle_joint',   # Right outer knuckle
        'right_inner_knuckle_joint',   # Right inner knuckle
        'right_inner_finger_joint'     # Right inner finger
    ]

    # Set all gripper joints to 0.0 (closed/neutral position)
    joint_state.position: List[float] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    joint_state.velocity = []  # Not specified for static joints
    joint_state.effort = []    # Not specified for static joints

    rospy.loginfo("Gripper joint publisher started - publishing gripper joints only")
    rospy.loginfo("Publishing %d joints: %s", len(joint_state.name), ', '.join(joint_state.name))

    # Use rospy.Rate which handles both sim time and real time
    rate = rospy.Rate(10)  # 10 Hz is sufficient for static joints

    # Wait for time to be available (important for sim time with bag files)
    # When using /use_sim_time, time is published by the bag file
    while not rospy.is_shutdown() and rospy.Time.now() == rospy.Time(0):
        rospy.loginfo_throttle(5, "Waiting for time to be published (sim time)...")
        rospy.sleep(0.1)

    rospy.loginfo("Time available, starting to publish gripper joint states")

    # Main publishing loop
    while not rospy.is_shutdown():
        try:
            # Update timestamp and publish
            joint_state.header.stamp = rospy.Time.now()
            pub.publish(joint_state)
            rate.sleep()

        except rospy.ROSTimeMovedBackwardsException:
            # Handle time discontinuities (can happen when looping bag files)
            rospy.logwarn("Time moved backwards (bag file loop?), continuing...")
            continue


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        # Normal shutdown (Ctrl+C)
        pass
    except Exception as e:
        rospy.logerr("Unexpected error in gripper_joint_publisher: %s", str(e))
        raise

