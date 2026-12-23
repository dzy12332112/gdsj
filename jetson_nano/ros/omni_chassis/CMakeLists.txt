cmake_minimum_required(VERSION 3.0.2)
project(omni_chassis)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/chassis_node.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

