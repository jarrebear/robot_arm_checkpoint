cmake_minimum_required(VERSION 3.0.2)
project(antropomorphic_project)

find_package(catkin REQUIRED COMPONENTS
  rospy
)

catkin_package(
)

catkin_install_python(
  PROGRAMS
    scripts/ellipsoidal_motion.py
    scripts/move_joints.py
    scripts/rviz_marker.py
    scripts/generate_matrixes.py
	scripts/fk_antropomorphic_arm.py
	scripts/ik_antropomorphic_arm.py
	scripts/antropomorphic_end_effector_mover.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)