#!/usr/bin/env python3
"""
Static Joint State Publisher

This script publishes fixed joint positions for the MIRA robot arm to maintain
it in a stable home position for visualization in RViz.

Important Notes:
- Publishes all 7 robot arm joints at zero position (home configuration)
- Works with both real time and sim time (handles /use_sim_time parameter)
- Waits for time to be available before publishing (important for bag file playback)
- Handles time discontinuities (ROSTimeMovedBackwardsException)

ROS Topics:
    Published:
        /joint_states (sensor_msgs/JointState): Robot arm joint positions
"""

import rospy
from sensor_msgs.msg import JointState
from typing import List


def main() -> None:
    """
    Main function - initializes node and publishes robot arm joint states.

    Publishes joint states for all 7 MIRA robot arm joints at 10 Hz.
    All joints are set to position 0.0 (home configuration). Handles both
    real-time and simulation time scenarios.
    """
    # Initialize ROS node
    rospy.init_node('static_joint_publisher', anonymous=False)

    # Create publisher for joint states
    pub = rospy.Publisher('/joint_states', JointState, queue_size=10)

    # Create joint state message with all 7 robot arm joints at home position
    joint_state = JointState()
    joint_state.name: List[str] = [
        'joint1',  # Base rotation
        'joint2',  # Shoulder
        'joint3',  # Elbow
        'joint4',  # Wrist 1
        'joint5',  # Wrist 2
        'joint6',  # Wrist 3
        'joint7'   # End effector
    ]

    # Set all joints to 0.0 (home/neutral position)
    joint_state.position: List[float] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    joint_state.velocity = []  # Not specified for static joints
    joint_state.effort = []    # Not specified for static joints

    rospy.loginfo("Static joint publisher started - publishing home position (all zeros)")
    rospy.loginfo("Publishing %d joints: %s", len(joint_state.name), ', '.join(joint_state.name))

    # Use rospy.Rate which handles both sim time and real time
    rate = rospy.Rate(10)  # 10 Hz is sufficient for static joints

    # Wait for time to be available (important for sim time with bag files)
    # When using /use_sim_time, time is published by the bag file
    while not rospy.is_shutdown() and rospy.Time.now() == rospy.Time(0):
        rospy.loginfo_throttle(5, "Waiting for time to be published (sim time)...")
        rospy.sleep(0.1)

    rospy.loginfo("Time available, starting to publish joint states")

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
        rospy.logerr("Unexpected error in static_joint_publisher: %s", str(e))
        raise

