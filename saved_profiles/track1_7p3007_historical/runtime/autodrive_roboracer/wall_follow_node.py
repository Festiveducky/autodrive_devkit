"""Compatibility entry point for the measured-speed mapping driver.

Use mapping.launch.py for the complete bridge, odometry, SLAM, and controller stack.
This executable alone waits for those dependencies and starts disabled.
The previous open-loop ROS wrapper is retained explicitly as legacy_gap_node.
"""

from autodrive_roboracer.mapping_controller_node import main


if __name__ == '__main__':
    main()
